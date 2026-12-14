# demo/adapters/sp3_clk_interp.py
"""
IGS Precise Orbit (SP3-c/d) & Precise Clock (RINEX CLK) High-Order Interpolator.
Uses 9th-order (10-point) Lagrange interpolation with analytic velocity derivative.
"""

from __future__ import annotations

import bisect
from typing import Dict, List, Optional, Tuple

import numpy as np

from .brdc_ephem import SatOrbitClockState
from .gnss_time import C0, ymdhms_to_gpst


def _lagrange_eval_and_deriv(ts: np.ndarray, ys: np.ndarray, t: float) -> Tuple[np.ndarray, np.ndarray]:
    k = len(ts)
    dt = ts - t
    val = np.zeros_like(ys[0], dtype=np.float64)
    dval = np.zeros_like(ys[0], dtype=np.float64)

    for i in range(k):
        denom = 1.0
        for j in range(k):
            if j != i:
                denom *= (ts[i] - ts[j])
        others = [-dt[j] for j in range(k) if j != i]
        m = len(others)
        pref = [1.0] * (m + 1)
        suff = [1.0] * (m + 1)
        for p in range(m):
            pref[p + 1] = pref[p] * others[p]
        for p in range(m - 1, -1, -1):
            suff[p] = suff[p + 1] * others[p]

        num = pref[m]
        dnum = 0.0
        for p in range(m):
            dnum += pref[p] * suff[p + 1]

        val += (num / denom) * ys[i]
        dval += (dnum / denom) * ys[i]

    return val, dval


class PreciseOrbitClockStore:
    def __init__(self, interp_order: int = 9) -> None:
        self.interp_order = interp_order
        self._sp3_t: Dict[Tuple[str, int], List[float]] = {}
        self._sp3_p: Dict[Tuple[str, int], List[np.ndarray]] = {}
        self._sp3_c: Dict[Tuple[str, int], List[float]] = {}
        self._clk_t: Dict[Tuple[str, int], List[float]] = {}
        self._clk_v: Dict[Tuple[str, int], List[float]] = {}

    @classmethod
    def from_files(cls, sp3_paths: List[str], clk_paths: Optional[List[str]] = None) -> "PreciseOrbitClockStore":
        store = cls()
        for sp in sp3_paths:
            store.load_sp3(sp)
        if clk_paths:
            for cp in clk_paths:
                store.load_clk(cp)
        return store

    def load_sp3(self, sp3_path: str) -> int:
        cur_t: Optional[float] = None
        count = 0
        with open(sp3_path, "r", encoding="utf-8", errors="ignore") as f:
            for ln in f:
                if ln.startswith("*  "):
                    parts = ln[1:].split()
                    if len(parts) >= 6:
                        _, _, cur_t = ymdhms_to_gpst(
                            int(parts[0]), int(parts[1]), int(parts[2]),
                            int(parts[3]), int(parts[4]), float(parts[5]),
                        )
                elif ln.startswith("P") and cur_t is not None and len(ln) >= 60:
                    sys_c = ln[1]
                    try:
                        prn = int(ln[2:4])
                        x_km = float(ln[4:18])
                        y_km = float(ln[18:32])
                        z_km = float(ln[32:46])
                        clk_us = float(ln[46:60])
                    except ValueError:
                        continue
                    if abs(x_km) > 999990.0 or (x_km == 0.0 and y_km == 0.0 and z_km == 0.0):
                        continue
                    key = (sys_c, prn)
                    self._sp3_t.setdefault(key, []).append(cur_t)
                    self._sp3_p.setdefault(key, []).append(
                        np.array([x_km * 1000.0, y_km * 1000.0, z_km * 1000.0], dtype=np.float64)
                    )
                    self._sp3_c.setdefault(key, []).append(
                        (clk_us * 1e-6) if abs(clk_us) < 999990.0 else float("nan")
                    )
                    count += 1
        for key in list(self._sp3_t.keys()):
            order = np.argsort(self._sp3_t[key])
            self._sp3_t[key] = [self._sp3_t[key][i] for i in order]
            self._sp3_p[key] = [self._sp3_p[key][i] for i in order]
            self._sp3_c[key] = [self._sp3_c[key][i] for i in order]
        return count

    def load_clk(self, clk_path: str) -> int:
        in_header = True
        count = 0
        with open(clk_path, "r", encoding="utf-8", errors="ignore") as f:
            for ln in f:
                if in_header:
                    if "END OF HEADER" in ln:
                        in_header = False
                    continue
                if ln.startswith("AS "):
                    parts = ln.split()
                    if len(parts) >= 10:
                        sat_id = parts[1]
                        sys_c = sat_id[0]
                        try:
                            prn = int(sat_id[1:3])
                            _, _, t_gpst = ymdhms_to_gpst(
                                int(parts[2]), int(parts[3]), int(parts[4]),
                                int(parts[5]), int(parts[6]), float(parts[7]),
                            )
                            clk_s = float(parts[9])
                        except ValueError:
                            continue
                        key = (sys_c, prn)
                        self._clk_t.setdefault(key, []).append(t_gpst)
                        self._clk_v.setdefault(key, []).append(clk_s)
                        count += 1
        for key in list(self._clk_t.keys()):
            order = np.argsort(self._clk_t[key])
            self._clk_t[key] = [self._clk_t[key][i] for i in order]
            self._clk_v[key] = [self._clk_v[key][i] for i in order]
        return count

    def _interp_clock(self, key: Tuple[str, int], t_gpst: float) -> Optional[Tuple[float, float]]:
        if key in self._clk_t and len(self._clk_t[key]) >= 2:
            ts, vs = self._clk_t[key], self._clk_v[key]
        elif key in self._sp3_t and len(self._sp3_t[key]) >= 2:
            ts, vs = self._sp3_t[key], self._sp3_c[key]
        else:
            return None

        idx = bisect.bisect_left(ts, t_gpst)
        if idx == 0:
            i0, i1 = 0, 1
        elif idx >= len(ts):
            i0, i1 = len(ts) - 2, len(ts) - 1
        else:
            i0, i1 = idx - 1, idx

        if abs(t_gpst - ts[i0]) > 1800.0 and abs(t_gpst - ts[i1]) > 1800.0:
            return None
        v0, v1 = vs[i0], vs[i1]
        if not (np.isfinite(v0) and np.isfinite(v1)):
            return None
        dt_span = ts[i1] - ts[i0]
        if abs(dt_span) < 1e-9:
            return float(v0), 0.0
        drift = (v1 - v0) / dt_span
        val = v0 + drift * (t_gpst - ts[i0])
        return float(val), float(drift)

    def _interp_pos_vel(self, key: Tuple[str, int], t_gpst: float) -> Optional[Tuple[np.ndarray, np.ndarray]]:
        ts = self._sp3_t.get(key)
        if not ts or len(ts) < 4:
            return None
        k_pts = min(self.interp_order + 1, len(ts))
        idx = bisect.bisect_left(ts, t_gpst)
        start = max(0, min(idx - k_pts // 2, len(ts) - k_pts))
        end = start + k_pts
        if t_gpst < ts[start] - 900.0 or t_gpst > ts[end - 1] + 900.0:
            return None
        t_win = np.array(ts[start:end], dtype=np.float64)
        p_win = np.array(self._sp3_p[key][start:end], dtype=np.float64)
        return _lagrange_eval_and_deriv(t_win, p_win, t_gpst)

    def eval_sat_at_transmission(
        self,
        sys_c: str,
        prn: int,
        t_rx_gpst: float,
        pseudorange_m: float,
        apply_single_freq_tgd: bool = False,
    ) -> Optional[SatOrbitClockState]:
        del apply_single_freq_tgd
        key = (sys_c, prn)
        t_tx = t_rx_gpst - (pseudorange_m / C0)

        pv = self._interp_pos_vel(key, t_tx)
        ck = self._interp_clock(key, t_tx)
        if pv is None or ck is None:
            return None
        pos, vel = pv
        clk_s, clk_d = ck
        dt_rel = -2.0 * float(np.dot(pos, vel)) / (C0 * C0)

        t_tx = t_rx_gpst - (pseudorange_m / C0) - (clk_s + dt_rel)
        pv = self._interp_pos_vel(key, t_tx)
        ck = self._interp_clock(key, t_tx)
        if pv is None or ck is None:
            return None
        pos, vel = pv
        clk_s, clk_d = ck
        dt_rel = -2.0 * float(np.dot(pos, vel)) / (C0 * C0)

        return SatOrbitClockState(
            t_tx_gpst=t_tx,
            pos_ecef=pos,
            vel_ecef=vel,
            clk_poly_s=clk_s,
            clk_poly_drift_sps=clk_d,
            dt_rel_s=dt_rel,
            tgd1_s=0.0,
            tgd2_s=0.0,
            glo_fcn=0,
        )
