# demo/adapters/gnss_log_adapter.py
"""
External GNSS Log Adapters (kept strictly outside the bare-metal C/C++ core):
  1. Standard CSV Epoch Replay Format (sample_urban_drive.csv)
  2. Android GnssLogger Raw CSV Adapter (for smartphone GNSS raw logs)
  3. RINEX v3 Observation File Reader (for receiver/survey benchmarks)
"""

from __future__ import annotations

import csv
import math
import os
import sys
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import numpy as np

_DEMO_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _DEMO_DIR not in sys.path:
    sys.path.insert(0, _DEMO_DIR)

from python.cs_nav_loader import (
    CsNavSatObs,
    OBS_BASE_DD,
    OBS_DOPPLER1,
    OBS_L1,
    OBS_L2,
    OBS_P1,
    OBS_P2,
    OBS_SLIP_HINT,
    SYS_BEIDOU,
    SYS_GALILEO,
    SYS_GLONASS,
    SYS_GPS,
    SYS_QZSS,
)

C0 = 299792458.0
GM_E = 3.986005e14
OMEGA_E = 7.2921151467e-5
RE_WGS84 = 6378137.0
WGS84_F = 1.0 / 298.257223563
J2_E = 1.08262668e-3
F1_GPS = 1575.42e6
F2_GPS = 1227.60e6


@dataclass
class ReplayEpoch:
    gps_time_s: float
    truth_pos_ecef: np.ndarray
    truth_vel_ecef: np.ndarray
    base_pos_ecef: Optional[np.ndarray]
    sats: List[CsNavSatObs]


def _llh_to_ecef(lat_rad: float, lon_rad: float, h_m: float) -> np.ndarray:
    e2 = WGS84_F * (2.0 - WGS84_F)
    s, c = math.sin(lat_rad), math.cos(lat_rad)
    n_val = RE_WGS84 / math.sqrt(1.0 - e2 * s * s)
    return np.array([
        (n_val + h_m) * c * math.cos(lon_rad),
        (n_val + h_m) * c * math.sin(lon_rad),
        (n_val * (1.0 - e2) + h_m) * s,
    ], dtype=np.float64)


def _tropo_ref(h_m: float, elev: float, zwd: float) -> float:
    h_c = max(h_m, 0.0)
    p_val = 1013.25 * ((1.0 - 2.2557e-5 * h_c) ** 5.2568)
    zh = 0.0022768 * p_val
    se = max(math.sin(elev), 0.05)
    mh = 1.001 / math.sqrt(0.002001 + se * se)
    mw = 1.0 / (se + 0.00143 / (math.tan(elev) + 0.0445))
    return mh * zh + mw * zwd


def generate_urban_drive_csv(csv_path: str, n_epochs: int = 120, seed: int = 20261209) -> None:
    """Generates a realistic 120-epoch dual-frequency urban driving CSV log with ground truth."""
    rng = np.random.default_rng(seed)

    lat0 = math.radians(36.4800)
    lon0 = math.radians(127.2890)
    h0 = 85.0
    origin = _llh_to_ecef(lat0, lon0, h0)
    base_pos = _llh_to_ecef(lat0 + math.radians(0.025), lon0 + math.radians(0.025), 90.0)

    sl, cl = math.sin(lat0), math.cos(lat0)
    so, co = math.sin(lon0), math.cos(lon0)
    e_vec = np.array([-so, co, 0.0])
    n_vec = np.array([-sl * co, -sl * so, cl])
    u_vec = np.array([cl * co, cl * so, sl])

    az0 = [15.0, 62.0, 110.0, 158.0, 205.0, 250.0, 295.0, 340.0]
    el0 = [24.0, 48.0, 36.0, 72.0, 28.0, 56.0, 42.0, 64.0]
    int_amb_l1 = [10421, -8312, 24109, 5512, -19301, 7742, -3102, 15880]
    int_amb_l2 = [8120, -6475, 18785, 4295, -15040, 6030, -2416, 12370]

    a_orb = 26560000.0
    ecc = 0.015
    inc = math.radians(55.0)
    lam1 = C0 / F1_GPS
    lam2 = C0 / F2_GPS

    east_m, north_m = 0.0, 0.0
    clk_m = 12500.0
    clk_dot = -2.5
    true_zwd = 0.14

    headers = [
        "gps_time_s", "truth_x", "truth_y", "truth_z", "truth_vx", "truth_vy", "truth_vz",
        "base_x", "base_y", "base_z", "sys", "prn", "valid_mask", "f1_hz", "f2_hz",
        "sat_x", "sat_y", "sat_z", "sat_vx", "sat_vy", "sat_vz",
        "sat_clk_bias", "sat_clk_drift",
        "p1_m", "p2_m", "l1_cycles", "l2_cycles", "doppler1_hz", "cn0_dbhz",
        "base_p1_m", "base_p2_m", "base_l1_cycles", "base_l2_cycles",
    ]

    os.makedirs(os.path.dirname(os.path.abspath(csv_path)), exist_ok=True)
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(headers)

        for ep in range(n_epochs):
            if ep >= 90:
                frac = 0.0
            elif ep >= 85:
                frac = (90 - ep) / 5.0
            else:
                frac = 1.0
            ve, vn = 12.0 * frac, 9.0 * frac
            if ep > 0:
                east_m += ve
                north_m += vn
                clk_m += clk_dot

            r_pos = origin + east_m * e_vec + north_m * n_vec
            r_vel = ve * e_vec + vn * n_vec
            r_u = float(np.linalg.norm(r_pos))
            t_gps = 200000.0 + float(ep)

            for i in range(8):
                az = math.radians(az0[i] + 0.03 * ep)
                el = math.radians(el0[i] + 0.01 * ep * (1.0 if i % 2 == 0 else -1.0))
                e_anom = 0.6 * (i + 1) + 1.45e-4 * ep
                r_s = a_orb * (1.0 - ecc * math.cos(e_anom))

                los = (
                    math.cos(el) * math.sin(az) * e_vec
                    + math.cos(el) * math.cos(az) * n_vec
                    + math.sin(el) * u_vec
                )
                b_q = float(np.dot(r_pos, los))
                rho_u = -b_q + math.sqrt(b_q * b_q - (r_u * r_u - r_s * r_s))
                rs_rot = r_pos + rho_u * los

                tau_u = rho_u / C0
                th_u = OMEGA_E * tau_u
                ct, st = math.cos(th_u), math.sin(th_u)
                rs_tx = np.array([
                    ct * rs_rot[0] - st * rs_rot[1],
                    st * rs_rot[0] + ct * rs_rot[1],
                    rs_rot[2],
                ])

                v_mag_i = math.sqrt(GM_E * (2.0 / r_s - 1.0 / a_orb))
                vr = math.sqrt(GM_E / a_orb) * (ecc * math.sin(e_anom)) / (1.0 - ecc * math.cos(e_anom))
                vt = math.sqrt(v_mag_i * v_mag_i - vr * vr)
                r_hat = rs_tx / r_s
                ref_ax = np.array([math.sin(inc) * math.cos(0.4 * i), math.sin(inc) * math.sin(0.4 * i), math.cos(inc)])
                t_hat = np.cross(ref_ax, r_hat)
                t_hat /= np.linalg.norm(t_hat)
                v_i = vr * r_hat + vt * t_hat
                vs_tx = np.array([v_i[0] + OMEGA_E * rs_tx[1], v_i[1] - OMEGA_E * rs_tx[0], v_i[2]])

                sat_clk_b = 1.0e-4 + 1.5e-5 * i
                sat_clk_d = -1.5e-11 * (i + 1)

                dt_rel = -2.0 * float(np.dot(rs_tx, vs_tx)) / (C0 * C0)
                dt_rel_dot = -2.0 * (v_mag_i * v_mag_i - GM_E / r_s) / (C0 * C0)
                h_vec = np.cross(rs_tx, v_i)
                h_norm = float(np.linalg.norm(h_vec))
                sin2i_sin2u = (2.0 * rs_tx[2] * (-h_vec[1] * rs_tx[0] + h_vec[0] * rs_tx[1])) / (r_s * r_s * h_norm)
                dt_j2 = -1.5 * J2_E * ((RE_WGS84 / a_orb) ** 2) * (math.sqrt(GM_E * a_orb) / (C0 * C0)) * sin2i_sin2u
                shapiro = (2.0 * GM_E / (C0 * C0)) * math.log((r_s + r_u + rho_u) / (r_s + r_u - rho_u))
                tropo = _tropo_ref(h0, el, true_zwd)

                iono1 = 6.5
                iono2 = iono1 * (F1_GPS * F1_GPS) / (F2_GPS * F2_GPS)
                common_u = rho_u + clk_m - C0 * (sat_clk_b + dt_rel + dt_j2) + shapiro + tropo
                mp = 35.0 if (ep == 40 and i == 0) else 0.0
                slip_cyc = 15 if (ep >= 60 and i == 1) else 0

                p1 = common_u + iono1 + mp + float(rng.normal(0.0, 0.25))
                p2 = common_u + iono2 + mp + float(rng.normal(0.0, 0.25))
                l1 = (common_u - iono1 + float(rng.normal(0.0, 0.002))) / lam1 + (int_amb_l1[i] + slip_cyc)
                l2 = (common_u - iono2 + float(rng.normal(0.0, 0.002))) / lam2 + int_amb_l2[i]

                vs_rot = np.array([ct * vs_tx[0] + st * vs_tx[1], -st * vs_tx[0] + ct * vs_tx[1], vs_tx[2]])
                rr_true = float(np.dot(los, vs_rot - r_vel)) + clk_dot - C0 * (sat_clk_d + dt_rel_dot)
                dopp1 = -(rr_true + float(rng.normal(0.0, 0.03))) / lam1

                tau_b = float(np.linalg.norm(rs_tx - base_pos)) / C0
                rho_b = 0.0
                for _ in range(2):
                    thb = OMEGA_E * tau_b
                    cb, sb = math.cos(thb), math.sin(thb)
                    rb = np.array([cb * rs_tx[0] + sb * rs_tx[1], -sb * rs_tx[0] + cb * rs_tx[1], rs_tx[2]]) - base_pos
                    rho_b = float(np.linalg.norm(rb))
                    tau_b = rho_b / C0
                common_b = rho_b - 4200.5 - C0 * (sat_clk_b + dt_rel + dt_j2) + shapiro + tropo
                bp1 = common_b + iono1 + float(rng.normal(0.0, 0.25))
                bp2 = common_b + iono2 + float(rng.normal(0.0, 0.25))
                bl1 = (common_b - iono1 + float(rng.normal(0.0, 0.002))) / lam1
                bl2 = (common_b - iono2 + float(rng.normal(0.0, 0.002))) / lam2

                vmask = OBS_P1 | OBS_P2 | OBS_L1 | OBS_L2 | OBS_DOPPLER1 | OBS_BASE_DD
                writer.writerow([
                    f"{t_gps:.3f}",
                    f"{r_pos[0]:.6f}", f"{r_pos[1]:.6f}", f"{r_pos[2]:.6f}",
                    f"{r_vel[0]:.6f}", f"{r_vel[1]:.6f}", f"{r_vel[2]:.6f}",
                    f"{base_pos[0]:.6f}", f"{base_pos[1]:.6f}", f"{base_pos[2]:.6f}",
                    SYS_GPS, i + 1, vmask, f"{F1_GPS:.1f}", f"{F2_GPS:.1f}",
                    f"{rs_tx[0]:.6f}", f"{rs_tx[1]:.6f}", f"{rs_tx[2]:.6f}",
                    f"{vs_tx[0]:.6f}", f"{vs_tx[1]:.6f}", f"{vs_tx[2]:.6f}",
                    f"{sat_clk_b:.12e}", f"{sat_clk_d:.12e}",
                    f"{p1:.6f}", f"{p2:.6f}", f"{l1:.6f}", f"{l2:.6f}", f"{dopp1:.6f}", "44.0",
                    f"{bp1:.6f}", f"{bp2:.6f}", f"{bl1:.6f}", f"{bl2:.6f}",
                ])


def load_csv_epochs(csv_path: str) -> List[ReplayEpoch]:
    """Loads standard replay CSV log into epoch batches ready for CoreScalarNav.step_epoch()."""
    grouped: Dict[float, ReplayEpoch] = {}
    order: List[float] = []

    with open(csv_path, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            t_s = float(row["gps_time_s"])
            if t_s not in grouped:
                order.append(t_s)
                grouped[t_s] = ReplayEpoch(
                    gps_time_s=t_s,
                    truth_pos_ecef=np.array([float(row["truth_x"]), float(row["truth_y"]), float(row["truth_z"])]),
                    truth_vel_ecef=np.array([float(row["truth_vx"]), float(row["truth_vy"]), float(row["truth_vz"])]),
                    base_pos_ecef=np.array([float(row["base_x"]), float(row["base_y"]), float(row["base_z"])]),
                    sats=[],
                )
            obs = CsNavSatObs()
            obs.sys = int(row["sys"])
            obs.prn = int(row["prn"])
            obs.valid_mask = int(row["valid_mask"])
            obs.f1_hz = float(row["f1_hz"])
            obs.f2_hz = float(row["f2_hz"])
            obs.sat_pos_ecef[0] = float(row["sat_x"])
            obs.sat_pos_ecef[1] = float(row["sat_y"])
            obs.sat_pos_ecef[2] = float(row["sat_z"])
            obs.sat_vel_ecef[0] = float(row["sat_vx"])
            obs.sat_vel_ecef[1] = float(row["sat_vy"])
            obs.sat_vel_ecef[2] = float(row["sat_vz"])
            obs.sat_clk_bias = float(row["sat_clk_bias"])
            obs.sat_clk_drift = float(row["sat_clk_drift"])
            obs.p1_m = float(row["p1_m"])
            obs.p2_m = float(row["p2_m"])
            obs.l1_cycles = float(row["l1_cycles"])
            obs.l2_cycles = float(row["l2_cycles"])
            obs.doppler1_hz = float(row["doppler1_hz"])
            obs.cn0_dbhz = float(row["cn0_dbhz"])
            obs.base_p1_m = float(row["base_p1_m"])
            obs.base_p2_m = float(row["base_p2_m"])
            obs.base_l1_cycles = float(row["base_l1_cycles"])
            obs.base_l2_cycles = float(row["base_l2_cycles"])
            grouped[t_s].sats.append(obs)

    return [grouped[t] for t in order]


_ANDROID_CONST_MAP = {
    1: SYS_GPS,
    3: SYS_GLONASS,
    4: SYS_QZSS,
    5: SYS_BEIDOU,
    6: SYS_GALILEO,
}


def parse_android_gnss_logger_raw(raw_csv_path: str) -> Dict[int, List[dict]]:
    """
    Parses Google Android GnssLogger 'Raw' CSV lines (e.g., Smartphone Decimeter Challenge)
    into per-epoch L1/L5 combined measurement records ready to be paired with broadcast/SP3 orbits.
    """
    epochs: Dict[int, Dict[Tuple[int, int], dict]] = {}
    with open(raw_csv_path, "r", encoding="utf-8") as f:
        for line in f:
            if not line.startswith("Raw,"):
                continue
            parts = line.strip().split(",")
            if len(parts) < 30:
                continue
            time_nanos = int(parts[2])
            full_bias_nanos = int(parts[5])
            bias_nanos = float(parts[6]) if parts[6] else 0.0
            svid = int(parts[11])
            t_rx_offset_ns = float(parts[12])
            state = int(parts[13])
            t_tx_ns = int(parts[14])
            cn0 = float(parts[16])
            pr_rate = float(parts[17])
            adr_state = int(parts[19])
            adr_m = float(parts[20])
            freq_hz = float(parts[22]) if parts[22] else F1_GPS
            const_type = int(parts[28])

            if const_type not in _ANDROID_CONST_MAP or (state & 0x01) == 0:
                continue

            week_ns = 604800 * 10**9
            t_rx_gps_ns = time_nanos - (full_bias_nanos + bias_nanos) + t_rx_offset_ns
            t_rx_tow_ns = t_rx_gps_ns % week_ns
            pr_m = (t_rx_tow_ns - t_tx_ns) * 1e-9 * C0
            if not (1.5e7 < pr_m < 3.5e7):
                continue

            ep_key = int(round(t_rx_tow_ns * 1e-9))
            sys_id = _ANDROID_CONST_MAP[const_type]
            sat_key = (sys_id, svid)
            rec = epochs.setdefault(ep_key, {}).setdefault(sat_key, {
                "t_rx_tow_s": t_rx_tow_ns * 1e-9,
                "sys": sys_id, "prn": svid, "valid_mask": 0,
                "f1_hz": 0.0, "f2_hz": 0.0, "p1_m": 0.0, "p2_m": 0.0,
                "l1_cycles": 0.0, "l2_cycles": 0.0, "doppler1_hz": 0.0, "cn0_dbhz": cn0,
            })

            is_primary = freq_hz > 1.4e9
            lam = C0 / freq_hz
            adr_valid = (adr_state & 0x01) != 0
            adr_slip = (adr_state & (0x02 | 0x04)) != 0
            if adr_slip:
                rec["valid_mask"] |= OBS_SLIP_HINT

            if is_primary:
                rec["f1_hz"] = freq_hz
                rec["p1_m"] = pr_m
                rec["valid_mask"] |= OBS_P1 | OBS_DOPPLER1
                rec["doppler1_hz"] = -pr_rate / lam
                if adr_valid:
                    rec["l1_cycles"] = adr_m / lam
                    rec["valid_mask"] |= OBS_L1
            else:
                rec["f2_hz"] = freq_hz
                rec["p2_m"] = pr_m
                rec["valid_mask"] |= OBS_P2
                if adr_valid:
                    rec["l2_cycles"] = adr_m / lam
                    rec["valid_mask"] |= OBS_L2

    return {k: list(v.values()) for k, v in sorted(epochs.items())}


def parse_rinex3_obs_epochs(rinex_path: str) -> List[Tuple[str, List[dict]]]:
    """
    Lightweight RINEX v3 Observation file reader (GPS 'G' / Galileo 'E' dual-frequency).
    Extracts epoch timestamp strings and C1/C2/L1/L2/D1 raw observables for external ephemeris pairing.
    """
    obs_types: Dict[str, List[str]] = {}
    epochs: List[Tuple[str, List[dict]]] = []
    in_header = True
    cur_time = ""
    cur_sats: List[dict] = []

    with open(rinex_path, "r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            if in_header:
                if "SYS / # / OBS TYPES" in line:
                    sys_char = line[0].strip()
                    if sys_char:
                        obs_types[sys_char] = line[7:60].split()
                elif "END OF HEADER" in line:
                    in_header = False
                continue

            if line.startswith(">"):
                if cur_time and cur_sats:
                    epochs.append((cur_time, cur_sats))
                cur_time = line[2:29].strip()
                cur_sats = []
            elif len(line) >= 19:
                sys_char = line[0]
                if sys_char not in obs_types:
                    continue
                prn = int(line[1:3])
                codes = obs_types[sys_char]
                vals: Dict[str, float] = {}
                for idx, code in enumerate(codes):
                    seg = line[3 + idx * 16 : 3 + idx * 16 + 14].strip()
                    if seg:
                        try:
                            vals[code] = float(seg)
                        except ValueError:
                            pass
                cur_sats.append({"sys_char": sys_char, "prn": prn, "obs": vals})

    if cur_time and cur_sats:
        epochs.append((cur_time, cur_sats))
    return epochs
