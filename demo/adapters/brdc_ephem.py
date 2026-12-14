# demo/adapters/brdc_ephem.py
"""
Standard RINEX v3.xx Broadcast Ephemeris (BRDC / NAV) Parser & Keplerian Orbit/Clock Evaluator.
Supports GPS (G), Galileo (E), BeiDou (C - MEO/IGSO & GEO), QZSS (J), and GLONASS (R - RK4).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import numpy as np

from .gnss_time import (
    BDT_TO_GPST_OFFSET_S,
    C0,
    GM_BEIDOU,
    GM_GALILEO,
    GM_GLONASS,
    GM_WGS84,
    OMEGA_E_BEIDOU,
    OMEGA_E_GLONASS,
    OMEGA_E_WGS84,
    WEEK_SECONDS,
    ymdhms_to_gpst,
)

_RE_GLO = 6378136.0
_J2_GLO = 1.0826257e-3


def _rnx_float(s: str) -> float:
    s_clean = s.strip().replace("D", "E").replace("d", "e")
    return float(s_clean) if s_clean else 0.0


def _split_4_fields(line: str) -> Tuple[float, float, float, float]:
    padded = line.ljust(80)
    return (
        _rnx_float(padded[4:23]),
        _rnx_float(padded[23:42]),
        _rnx_float(padded[42:61]),
        _rnx_float(padded[61:80]),
    )


@dataclass
class KeplerEphemeris:
    sys: str
    prn: int
    toc_gpst: float
    toe_gpst: float
    af0: float
    af1: float
    af2: float
    iode: float
    crs: float
    delta_n: float
    m0: float
    cuc: float
    ecc: float
    cus: float
    sqrt_a: float
    toe_tow: float
    cic: float
    omega0: float
    cis: float
    i0: float
    crc: float
    omega: float
    omega_dot: float
    idot: float
    codes_l2: float
    week: int
    sv_health: float
    tgd1: float
    tgd2: float


@dataclass
class GlonassEphemeris:
    prn: int
    toe_gpst: float
    tau_n: float
    gamma_n: float
    pos_km: np.ndarray
    vel_kms: np.ndarray
    acc_kms2: np.ndarray
    health: float
    freq_num: int


@dataclass
class SatOrbitClockState:
    t_tx_gpst: float
    pos_ecef: np.ndarray
    vel_ecef: np.ndarray
    clk_poly_s: float
    clk_poly_drift_sps: float
    dt_rel_s: float
    tgd1_s: float
    tgd2_s: float
    glo_fcn: int = 0


class BroadcastEphemerisStore:
    def __init__(self) -> None:
        self.kepler: Dict[Tuple[str, int], List[KeplerEphemeris]] = {}
        self.glonass: Dict[int, List[GlonassEphemeris]] = {}
        self.leap_seconds: float = 18.0

    @classmethod
    def from_rinex_nav(cls, nav_path: str) -> "BroadcastEphemerisStore":
        store = cls()
        store.load_rinex_nav(nav_path)
        return store

    def load_rinex_nav(self, nav_path: str) -> int:
        with open(nav_path, "r", encoding="utf-8", errors="ignore") as f:
            lines = f.readlines()

        idx = 0
        n_lines = len(lines)
        while idx < n_lines:
            ln = lines[idx]
            if "LEAP SECONDS" in ln:
                try:
                    self.leap_seconds = float(ln[:6].strip())
                except ValueError:
                    pass
            if "END OF HEADER" in ln:
                idx += 1
                break
            idx += 1

        loaded = 0
        while idx < n_lines:
            ln = lines[idx]
            if not ln.strip():
                idx += 1
                continue
            sys_c = ln[0]
            if sys_c not in ("G", "E", "C", "J", "R", "S", "I"):
                idx += 1
                continue

            try:
                prn = int(ln[1:3])
                yr = int(ln[4:8])
                mo = int(ln[9:11])
                dy = int(ln[12:14])
                hr = int(ln[15:17])
                mn = int(ln[18:20])
                sc = float(ln[21:23])
                padded = ln.ljust(80)
                af0 = _rnx_float(padded[23:42])
                af1 = _rnx_float(padded[42:61])
                af2 = _rnx_float(padded[61:80])
            except (ValueError, IndexError):
                idx += 1
                continue

            if sys_c in ("R", "S"):
                if idx + 3 >= n_lines:
                    break
                if sys_c == "R":
                    x, vx, ax, health = _split_4_fields(lines[idx + 1])
                    y, vy, ay, fcn = _split_4_fields(lines[idx + 2])
                    z, vz, az, _ = _split_4_fields(lines[idx + 3])
                    _, _, toc_utc_as_gps = ymdhms_to_gpst(yr, mo, dy, hr, mn, sc)
                    toe_gpst = toc_utc_as_gps + self.leap_seconds
                    eph = GlonassEphemeris(
                        prn=prn,
                        toe_gpst=toe_gpst,
                        tau_n=af0,
                        gamma_n=af1,
                        pos_km=np.array([x, y, z], dtype=np.float64),
                        vel_kms=np.array([vx, vy, vz], dtype=np.float64),
                        acc_kms2=np.array([ax, ay, az], dtype=np.float64),
                        health=health,
                        freq_num=int(round(fcn)),
                    )
                    self.glonass.setdefault(prn, []).append(eph)
                    loaded += 1
                idx += 4
                continue

            if idx + 7 >= n_lines:
                break
            b1 = _split_4_fields(lines[idx + 1])
            b2 = _split_4_fields(lines[idx + 2])
            b3 = _split_4_fields(lines[idx + 3])
            b4 = _split_4_fields(lines[idx + 4])
            b5 = _split_4_fields(lines[idx + 5])
            b6 = _split_4_fields(lines[idx + 6])
            b7 = _split_4_fields(lines[idx + 7])
            idx += 8

            if sys_c == "I":
                continue

            week_toc, _, toc_raw = ymdhms_to_gpst(yr, mo, dy, hr, mn, sc)
            toc_gpst = toc_raw + (BDT_TO_GPST_OFFSET_S if sys_c == "C" else 0.0)

            toe_tow = b3[0]
            eph_week = int(round(b5[2])) if b5[2] > 0 else week_toc
            if sys_c == "C":
                if eph_week < 1500:
                    eph_week += 1356
                toe_gpst = eph_week * WEEK_SECONDS + toe_tow + BDT_TO_GPST_OFFSET_S
            else:
                toe_gpst = eph_week * WEEK_SECONDS + toe_tow
            if toe_gpst - toc_gpst > 302400.0:
                toe_gpst -= WEEK_SECONDS
            elif toe_gpst - toc_gpst < -302400.0:
                toe_gpst += WEEK_SECONDS

            tgd1 = b6[2]
            tgd2 = b6[3] if sys_c in ("E", "C") else 0.0

            eph = KeplerEphemeris(
                sys=sys_c,
                prn=prn,
                toc_gpst=toc_gpst,
                toe_gpst=toe_gpst,
                af0=af0,
                af1=af1,
                af2=af2,
                iode=b1[0],
                crs=b1[1],
                delta_n=b1[2],
                m0=b1[3],
                cuc=b2[0],
                ecc=b2[1],
                cus=b2[2],
                sqrt_a=b2[3],
                toe_tow=toe_tow,
                cic=b3[1],
                omega0=b3[2],
                cis=b3[3],
                i0=b4[0],
                crc=b4[1],
                omega=b4[2],
                omega_dot=b4[3],
                idot=b5[0],
                codes_l2=b5[1],
                week=eph_week,
                sv_health=b6[1],
                tgd1=tgd1,
                tgd2=tgd2,
            )
            self.kepler.setdefault((sys_c, prn), []).append(eph)
            loaded += 1

        for k in self.kepler:
            self.kepler[k].sort(key=lambda e: e.toe_gpst)
        for k in self.glonass:
            self.glonass[k].sort(key=lambda e: e.toe_gpst)
        return loaded

    def _select_kepler(self, sys_c: str, prn: int, t_gpst: float, max_age_s: float = 7200.0) -> Optional[KeplerEphemeris]:
        lst = self.kepler.get((sys_c, prn))
        if not lst:
            return None
        best = None
        best_dt = max_age_s + 1.0
        for e in lst:
            if e.sv_health != 0.0:
                continue
            dt = abs(t_gpst - e.toe_gpst)
            if dt < best_dt:
                best_dt = dt
                best = e
        return best

    def _select_glonass(self, prn: int, t_gpst: float, max_age_s: float = 1800.0) -> Optional[GlonassEphemeris]:
        lst = self.glonass.get(prn)
        if not lst:
            return None
        best = None
        best_dt = max_age_s + 1.0
        for e in lst:
            if e.health != 0.0:
                continue
            dt = abs(t_gpst - e.toe_gpst)
            if dt < best_dt:
                best_dt = dt
                best = e
        return best

    @staticmethod
    def _eval_kepler_pos_vel(eph: KeplerEphemeris, t_gpst: float) -> Tuple[np.ndarray, np.ndarray, float, float, float]:
        if eph.sys == "E":
            gm, om_e = GM_GALILEO, OMEGA_E_WGS84
        elif eph.sys == "C":
            gm, om_e = GM_BEIDOU, OMEGA_E_BEIDOU
        else:
            gm, om_e = GM_WGS84, OMEGA_E_WGS84

        tk = t_gpst - eph.toe_gpst
        if tk > 302400.0:
            tk -= WEEK_SECONDS
        elif tk < -302400.0:
            tk += WEEK_SECONDS

        a = eph.sqrt_a * eph.sqrt_a
        n0 = math.sqrt(gm / (a * a * a))
        n = n0 + eph.delta_n
        mk = eph.m0 + n * tk

        ek = mk
        for _ in range(12):
            f_val = ek - eph.ecc * math.sin(ek) - mk
            fp_val = 1.0 - eph.ecc * math.cos(ek)
            dek = -f_val / fp_val
            ek += dek
            if abs(dek) < 1e-14:
                break

        sin_e = math.sin(ek)
        cos_e = math.cos(ek)
        one_minus_ec = 1.0 - eph.ecc * cos_e
        ek_dot = n / one_minus_ec

        sin_v = math.sqrt(1.0 - eph.ecc * eph.ecc) * sin_e / one_minus_ec
        cos_v = (cos_e - eph.ecc) / one_minus_ec
        vk = math.atan2(sin_v, cos_v)
        vk_dot = math.sqrt(1.0 - eph.ecc * eph.ecc) * ek_dot / one_minus_ec

        phi = vk + eph.omega
        sin_2phi = math.sin(2.0 * phi)
        cos_2phi = math.cos(2.0 * phi)

        du = eph.cus * sin_2phi + eph.cuc * cos_2phi
        dr = eph.crs * sin_2phi + eph.crc * cos_2phi
        di = eph.cis * sin_2phi + eph.cic * cos_2phi

        uk = phi + du
        rk = a * one_minus_ec + dr
        ik = eph.i0 + di + eph.idot * tk

        uk_dot = vk_dot * (1.0 + 2.0 * (eph.cus * cos_2phi - eph.cuc * sin_2phi))
        rk_dot = a * eph.ecc * sin_e * ek_dot + 2.0 * vk_dot * (eph.crs * cos_2phi - eph.crc * sin_2phi)
        ik_dot = eph.idot + 2.0 * vk_dot * (eph.cis * cos_2phi - eph.cic * sin_2phi)

        sin_u, cos_u = math.sin(uk), math.cos(uk)
        sin_i, cos_i = math.sin(ik), math.cos(ik)

        x_orb = rk * cos_u
        y_orb = rk * sin_u
        x_orb_dot = rk_dot * cos_u - rk * sin_u * uk_dot
        y_orb_dot = rk_dot * sin_u + rk * cos_u * uk_dot

        is_bds_geo = (eph.sys == "C" and (eph.prn <= 5 or eph.prn >= 59))
        if is_bds_geo:
            omk = eph.omega0 + eph.omega_dot * tk - om_e * eph.toe_tow
            omk_dot = eph.omega_dot
            sin_om, cos_om = math.sin(omk), math.cos(omk)

            xg = x_orb * cos_om - y_orb * cos_i * sin_om
            yg = x_orb * sin_om + y_orb * cos_i * cos_om
            zg = y_orb * sin_i

            xg_dot = (x_orb_dot - y_orb * cos_i * omk_dot) * cos_om - (x_orb * omk_dot + y_orb_dot * cos_i - y_orb * sin_i * ik_dot) * sin_om
            yg_dot = (x_orb_dot - y_orb * cos_i * omk_dot) * sin_om + (x_orb * omk_dot + y_orb_dot * cos_i - y_orb * sin_i * ik_dot) * cos_om
            zg_dot = y_orb_dot * sin_i + y_orb * cos_i * ik_dot

            phi5 = math.radians(-5.0)
            c5, s5 = math.cos(phi5), math.sin(phi5)
            yr5 = c5 * yg + s5 * zg
            zr5 = -s5 * yg + c5 * zg
            yr5_dot = c5 * yg_dot + s5 * zg_dot
            zr5_dot = -s5 * yg_dot + c5 * zg_dot

            th = om_e * tk
            ct, st = math.cos(th), math.sin(th)
            x = ct * xg + st * yr5
            y = -st * xg + ct * yr5
            z = zr5
            vx = ct * xg_dot + st * yr5_dot + om_e * (-st * xg + ct * yr5)
            vy = -st * xg_dot + ct * yr5_dot + om_e * (-ct * xg - st * yr5)
            vz = zr5_dot
        else:
            omk = eph.omega0 + (eph.omega_dot - om_e) * tk - om_e * eph.toe_tow
            omk_dot = eph.omega_dot - om_e
            sin_om, cos_om = math.sin(omk), math.cos(omk)

            x = x_orb * cos_om - y_orb * cos_i * sin_om
            y = x_orb * sin_om + y_orb * cos_i * cos_om
            z = y_orb * sin_i

            vx = (x_orb_dot - y_orb * cos_i * omk_dot) * cos_om - (x_orb * omk_dot + y_orb_dot * cos_i - y_orb * sin_i * ik_dot) * sin_om
            vy = (x_orb_dot - y_orb * cos_i * omk_dot) * sin_om + (x_orb * omk_dot + y_orb_dot * cos_i - y_orb * sin_i * ik_dot) * cos_om
            vz = y_orb_dot * sin_i + y_orb * cos_i * ik_dot

        pos = np.array([x, y, z], dtype=np.float64)
        vel = np.array([vx, vy, vz], dtype=np.float64)

        dt_clk = t_gpst - eph.toc_gpst
        if dt_clk > 302400.0:
            dt_clk -= WEEK_SECONDS
        elif dt_clk < -302400.0:
            dt_clk += WEEK_SECONDS
        clk_poly = eph.af0 + eph.af1 * dt_clk + eph.af2 * dt_clk * dt_clk
        clk_drift = eph.af1 + 2.0 * eph.af2 * dt_clk
        dt_rel = -2.0 * float(np.dot(pos, vel)) / (C0 * C0)
        return pos, vel, clk_poly, clk_drift, dt_rel

    @staticmethod
    def _eval_glonass_pos_vel(eph: GlonassEphemeris, t_gpst: float) -> Tuple[np.ndarray, np.ndarray, float, float, float]:
        pos = eph.pos_km * 1000.0
        vel = eph.vel_kms * 1000.0
        acc_ls = eph.acc_kms2 * 1000.0
        dt_total = t_gpst - eph.toe_gpst

        def rhs(y: np.ndarray) -> np.ndarray:
            r = y[:3]
            v = y[3:]
            rm = float(np.linalg.norm(r))
            r2 = rm * rm
            r3 = r2 * rm
            c_j2 = 1.5 * _J2_GLO * GM_GLONASS * (_RE_GLO ** 2) / (r2 * r3)
            z2_r2 = (r[2] * r[2]) / r2
            om2 = OMEGA_E_GLONASS * OMEGA_E_GLONASS
            ax = -GM_GLONASS * r[0] / r3 - c_j2 * r[0] * (1.0 - 5.0 * z2_r2) + om2 * r[0] + 2.0 * OMEGA_E_GLONASS * v[1] + acc_ls[0]
            ay = -GM_GLONASS * r[1] / r3 - c_j2 * r[1] * (1.0 - 5.0 * z2_r2) + om2 * r[1] - 2.0 * OMEGA_E_GLONASS * v[0] + acc_ls[1]
            az = -GM_GLONASS * r[2] / r3 - c_j2 * r[2] * (3.0 - 5.0 * z2_r2) + acc_ls[2]
            return np.array([v[0], v[1], v[2], ax, ay, az], dtype=np.float64)

        y = np.concatenate([pos, vel])
        t_rem = dt_total
        while abs(t_rem) > 1e-9:
            h = math.copysign(min(30.0, abs(t_rem)), t_rem)
            k1 = rhs(y)
            k2 = rhs(y + 0.5 * h * k1)
            k3 = rhs(y + 0.5 * h * k2)
            k4 = rhs(y + h * k3)
            y = y + (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
            t_rem -= h

        p_out, v_out = y[:3], y[3:]
        dt_rel = -2.0 * float(np.dot(p_out, v_out)) / (C0 * C0)
        clk_total = -eph.tau_n + eph.gamma_n * dt_total
        clk_poly = clk_total - dt_rel
        return p_out, v_out, clk_poly, eph.gamma_n, dt_rel

    def eval_sat_at_transmission(
        self,
        sys_c: str,
        prn: int,
        t_rx_gpst: float,
        pseudorange_m: float,
        apply_single_freq_tgd: bool = False,
    ) -> Optional[SatOrbitClockState]:
        t_tx = t_rx_gpst - (pseudorange_m / C0)

        if sys_c == "R":
            eph = self._select_glonass(prn, t_tx)
            if eph is None:
                return None
            pos, vel, clk_poly, clk_drift, dt_rel = self._eval_glonass_pos_vel(eph, t_tx)
            t_tx = t_rx_gpst - (pseudorange_m / C0) - (clk_poly + dt_rel)
            pos, vel, clk_poly, clk_drift, dt_rel = self._eval_glonass_pos_vel(eph, t_tx)
            return SatOrbitClockState(
                t_tx_gpst=t_tx,
                pos_ecef=pos,
                vel_ecef=vel,
                clk_poly_s=clk_poly,
                clk_poly_drift_sps=clk_drift,
                dt_rel_s=dt_rel,
                tgd1_s=0.0,
                tgd2_s=0.0,
                glo_fcn=eph.freq_num,
            )

        eph = self._select_kepler(sys_c, prn, t_tx)
        if eph is None:
            return None

        pos, vel, clk_poly, clk_drift, dt_rel = self._eval_kepler_pos_vel(eph, t_tx)
        t_tx = t_rx_gpst - (pseudorange_m / C0) - (clk_poly + dt_rel)
        pos, vel, clk_poly, clk_drift, dt_rel = self._eval_kepler_pos_vel(eph, t_tx)

        if apply_single_freq_tgd and sys_c in ("G", "J", "E", "C"):
            clk_poly -= eph.tgd1

        return SatOrbitClockState(
            t_tx_gpst=t_tx,
            pos_ecef=pos,
            vel_ecef=vel,
            clk_poly_s=clk_poly,
            clk_poly_drift_sps=clk_drift,
            dt_rel_s=dt_rel,
            tgd1_s=eph.tgd1,
            tgd2_s=eph.tgd2,
            glo_fcn=0,
        )
