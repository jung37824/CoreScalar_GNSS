# demo/adapters/android_gsdc_adapter.py
"""
Smartphone Public Dataset Adapters (kept strictly outside libcs_nav_core.so):
  1. Google Smartphone Decimeter Challenge (GSDC 2022/2023) 'device_gnss.csv' + 'ground_truth.csv'
  2. Standard Android GnssLogger 'Raw,...' TXT/CSV logs paired with Broadcast (BRDC) or SP3 orbits.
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

from .gnss_time import (
    C0,
    ENUM_TO_RINEX_SYS,
    OMEGA_E_WGS84,
    ecef_to_enu_matrix,
    ecef_to_llh,
    llh_to_ecef,
    unix_millis_to_gpst,
)
from .rinex3_adapter import OrbitSource

_ANDROID_CONST_TO_ENUM = {
    1: SYS_GPS,
    3: SYS_GLONASS,
    4: SYS_QZSS,
    5: SYS_BEIDOU,
    6: SYS_GALILEO,
}

_GSDC_SIGNAL_FREQ_HZ = {
    "GPS_L1": 1575.42e6,
    "GPS_L5": 1176.45e6,
    "GAL_E1": 1575.42e6,
    "GAL_E5A": 1176.45e6,
    "GAL_E5B": 1207.14e6,
    "QZS_J1": 1575.42e6,
    "QZS_J5": 1176.45e6,
    "BDS_B1I": 1561.098e6,
    "BDS_B1C": 1575.42e6,
    "BDS_B2A": 1176.45e6,
    "GLO_G1": 1602.0e6,
}

_GSDC_PRIMARY_SIGNALS = {"GPS_L1", "GAL_E1", "QZS_J1", "BDS_B1I", "BDS_B1C", "GLO_G1"}
_GSDC_SECONDARY_SIGNALS = {"GPS_L5", "GAL_E5A", "QZS_J5", "BDS_B2A"}


@dataclass
class SmartphoneEpoch:
    gps_time_s: float
    unix_millis: float
    sats: List[CsNavSatObs]
    wls_baseline_ecef: Optional[np.ndarray] = None
    truth_pos_ecef: Optional[np.ndarray] = None


def load_gsdc_ground_truth(gt_csv_path: str) -> Dict[int, np.ndarray]:
    gt_map: Dict[int, np.ndarray] = {}
    with open(gt_csv_path, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            try:
                t_ms = int(round(float(row["UnixTimeMillis"])))
                lat = math.radians(float(row["LatitudeDegrees"]))
                lon = math.radians(float(row["LongitudeDegrees"]))
                alt = float(row.get("AltitudeMeters") or 0.0)
            except (KeyError, ValueError):
                continue
            gt_map[t_ms] = llh_to_ecef(lat, lon, alt)
    return gt_map


def load_gsdc_device_gnss(
    device_gnss_csv: str,
    gt_csv_path: Optional[str] = None,
    sv_clk_includes_rel: bool = True,
    allowed_sys: Tuple[int, ...] = (SYS_GPS, SYS_GALILEO, SYS_QZSS, SYS_BEIDOU),
) -> List[SmartphoneEpoch]:
    gt_map = load_gsdc_ground_truth(gt_csv_path) if gt_csv_path else {}
    grouped_rows: Dict[int, List[dict]] = {}
    order_ms: List[int] = []

    with open(device_gnss_csv, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            try:
                t_ms = int(round(float(row["utcTimeMillis"])))
            except (KeyError, ValueError):
                continue
            if t_ms not in grouped_rows:
                order_ms.append(t_ms)
                grouped_rows[t_ms] = []
            grouped_rows[t_ms].append(row)

    epochs: List[SmartphoneEpoch] = []
    for t_ms in order_ms:
        rows = grouped_rows[t_ms]
        t_gpst = unix_millis_to_gpst(float(t_ms))

        wls_pos = None
        for r in rows:
            wx = r.get("WlsPositionXEcefMeters", "")
            wy = r.get("WlsPositionYEcefMeters", "")
            wz = r.get("WlsPositionZEcefMeters", "")
            if wx and wy and wz:
                try:
                    wls_pos = np.array([float(wx), float(wy), float(wz)], dtype=np.float64)
                    break
                except ValueError:
                    pass

        sat_recs: Dict[Tuple[int, int], CsNavSatObs] = {}
        for r in rows:
            try:
                const_id = int(float(r["ConstellationType"]))
                prn = int(float(r["Svid"]))
                sig = r.get("SignalType", "").strip()
                pr_m = float(r["RawPseudorangeMeters"])
                sx = float(r["SvPositionXEcefMeters"])
                sy = float(r["SvPositionYEcefMeters"])
                sz = float(r["SvPositionZEcefMeters"])
                svx = float(r["SvVelocityXEcefMetersPerSecond"])
                svy = float(r["SvVelocityYEcefMetersPerSecond"])
                svz = float(r["SvVelocityZEcefMetersPerSecond"])
                clk_b_m = float(r["SvClockBiasMeters"])
                clk_d_mps = float(r.get("SvClockDriftMetersPerSecond") or 0.0)
            except (KeyError, ValueError):
                continue

            if const_id not in _ANDROID_CONST_TO_ENUM:
                continue
            sys_enum = _ANDROID_CONST_TO_ENUM[const_id]
            if sys_enum not in allowed_sys or not (1.5e7 < pr_m < 4.5e7):
                continue

            freq_hz = _GSDC_SIGNAL_FREQ_HZ.get(sig, 0.0)
            if freq_hz <= 0.0:
                cf_str = r.get("CarrierFrequencyHz", "")
                if cf_str:
                    freq_hz = float(cf_str)
            if freq_hz <= 0.0:
                continue

            is_primary = (sig in _GSDC_PRIMARY_SIGNALS) or (sig == "" and freq_hz > 1.4e9)
            is_secondary = (sig in _GSDC_SECONDARY_SIGNALS) or (sig == "" and freq_hz <= 1.4e9)
            if not (is_primary or is_secondary):
                continue

            key = (sys_enum, prn)
            if key not in sat_recs:
                obs = CsNavSatObs()
                obs.sys = sys_enum
                obs.prn = prn
                obs.sat_pos_ecef[0], obs.sat_pos_ecef[1], obs.sat_pos_ecef[2] = sx, sy, sz
                obs.sat_vel_ecef[0], obs.sat_vel_ecef[1], obs.sat_vel_ecef[2] = svx, svy, svz

                r_dot_v = sx * svx + sy * svy + sz * svz
                dt_rel_s = -2.0 * r_dot_v / (C0 * C0)
                clk_b_s = clk_b_m / C0
                if sv_clk_includes_rel:
                    clk_b_s -= dt_rel_s

                vix = svx - OMEGA_E_WGS84 * sy
                viy = svy + OMEGA_E_WGS84 * sx
                viz = svz
                r_s = math.sqrt(sx * sx + sy * sy + sz * sz)
                dt_rel_dot = -2.0 * ((vix * vix + viy * viy + viz * viz) - 3.986005e14 / r_s) / (C0 * C0)
                clk_d_sps = clk_d_mps / C0
                if sv_clk_includes_rel:
                    clk_d_sps -= dt_rel_dot

                obs.sat_clk_bias = clk_b_s
                obs.sat_clk_drift = clk_d_sps
                obs.cn0_dbhz = float(r.get("Cn0DbHz") or 35.0)
                sat_recs[key] = obs

            obs = sat_recs[key]
            lam = C0 / freq_hz
            adr_state = int(float(r.get("AccumulatedDeltaRangeState") or 0))
            adr_m_str = r.get("AccumulatedDeltaRangeMeters", "")
            adr_valid = ((adr_state & 0x01) != 0) and bool(adr_m_str)
            adr_slip = (adr_state & (0x02 | 0x04)) != 0
            if adr_slip:
                obs.valid_mask |= OBS_SLIP_HINT

            if is_primary:
                obs.f1_hz = freq_hz
                obs.p1_m = pr_m
                obs.valid_mask |= OBS_P1
                prr_str = r.get("PseudorangeRateMetersPerSecond", "")
                if prr_str:
                    obs.doppler1_hz = -float(prr_str) / lam
                    obs.valid_mask |= OBS_DOPPLER1
                if adr_valid:
                    obs.l1_cycles = float(adr_m_str) / lam
                    obs.valid_mask |= OBS_L1
            elif is_secondary:
                obs.f2_hz = freq_hz
                obs.p2_m = pr_m
                obs.valid_mask |= OBS_P2
                if adr_valid:
                    obs.l2_cycles = float(adr_m_str) / lam
                    obs.valid_mask |= OBS_L2

        sats = [o for o in sat_recs.values() if (o.valid_mask & OBS_P1) != 0][:32]
        gt_pos = gt_map.get(t_ms)
        if gt_pos is None and gt_map:
            for dms in range(-500, 501, 100):
                if (t_ms + dms) in gt_map:
                    gt_pos = gt_map[t_ms + dms]
                    break

        epochs.append(
            SmartphoneEpoch(
                gps_time_s=t_gpst,
                unix_millis=float(t_ms),
                sats=sats,
                wls_baseline_ecef=wls_pos,
                truth_pos_ecef=gt_pos,
            )
        )
    return epochs


def load_android_raw_with_orbits(
    raw_log_path: str,
    orbit_source: OrbitSource,
    gt_csv_path: Optional[str] = None,
) -> List[SmartphoneEpoch]:
    from .gnss_log_adapter import parse_android_gnss_logger_raw

    raw_epochs = parse_android_gnss_logger_raw(raw_log_path)
    gt_map = load_gsdc_ground_truth(gt_csv_path) if gt_csv_path else {}

    ref_week_s = 0.0
    if hasattr(orbit_source, "kepler") and orbit_source.kepler:
        first_eph = next(iter(orbit_source.kepler.values()))[0]
        ref_week_s = math.floor(first_eph.toe_gpst / 604800.0) * 604800.0
    elif hasattr(orbit_source, "_sp3_t") and orbit_source._sp3_t:
        first_t = next(iter(orbit_source._sp3_t.values()))[0]
        ref_week_s = math.floor(first_t / 604800.0) * 604800.0

    epochs: List[SmartphoneEpoch] = []
    for tow_s, recs in raw_epochs.items():
        t_exact_tow = float(recs[0].get("t_rx_tow_s", tow_s)) if recs else float(tow_s)
        t_gpst = ref_week_s + t_exact_tow
        sat_list: List[CsNavSatObs] = []
        for rec in recs:
            if (rec["valid_mask"] & OBS_P1) == 0:
                continue
            sys_c = ENUM_TO_RINEX_SYS.get(rec["sys"])
            if not sys_c:
                continue
            has_dual = (rec["valid_mask"] & OBS_P2) != 0 and rec["f2_hz"] > 0.0
            st = orbit_source.eval_sat_at_transmission(
                sys_c=sys_c,
                prn=rec["prn"],
                t_rx_gpst=t_gpst,
                pseudorange_m=rec["p1_m"],
                apply_single_freq_tgd=(not has_dual),
            )
            if st is None:
                continue
            obs = CsNavSatObs()
            obs.sys = rec["sys"]
            obs.prn = rec["prn"]
            obs.valid_mask = rec["valid_mask"]
            obs.f1_hz = rec["f1_hz"]
            obs.f2_hz = rec["f2_hz"]
            for k in range(3):
                obs.sat_pos_ecef[k] = float(st.pos_ecef[k])
                obs.sat_vel_ecef[k] = float(st.vel_ecef[k])
            obs.sat_clk_bias = float(st.clk_poly_s)
            obs.sat_clk_drift = float(st.clk_poly_drift_sps)
            obs.p1_m = rec["p1_m"]
            obs.p2_m = rec["p2_m"]
            obs.l1_cycles = rec["l1_cycles"]
            obs.l2_cycles = rec["l2_cycles"]
            obs.doppler1_hz = rec["doppler1_hz"]
            obs.cn0_dbhz = rec["cn0_dbhz"]
            sat_list.append(obs)
            if len(sat_list) >= 32:
                break

        epochs.append(
            SmartphoneEpoch(
                gps_time_s=t_gpst,
                unix_millis=0.0,
                sats=sat_list,
                truth_pos_ecef=gt_map.get(int(tow_s)),
            )
        )
    return epochs


def compute_horizontal_3d_metrics(
    est_ecef_list: List[np.ndarray],
    truth_ecef_list: List[np.ndarray],
) -> Dict[str, float]:
    horiz_errs = []
    err_3d = []
    for est, tru in zip(est_ecef_list, truth_ecef_list):
        lat, lon, _ = ecef_to_llh(tru)
        r_enu = ecef_to_enu_matrix(lat, lon)
        d_enu = r_enu @ (est - tru)
        horiz_errs.append(math.hypot(float(d_enu[0]), float(d_enu[1])))
        err_3d.append(float(np.linalg.norm(d_enu)))

    h_arr = np.array(horiz_errs, dtype=np.float64)
    e3_arr = np.array(err_3d, dtype=np.float64)
    p50 = float(np.percentile(h_arr, 50))
    p95 = float(np.percentile(h_arr, 95))
    return {
        "count": len(horiz_errs),
        "horiz_rms_m": float(np.sqrt(np.mean(h_arr ** 2))),
        "horiz_p50_m": p50,
        "horiz_p95_m": p95,
        "gsdc_score_m": 0.5 * (p50 + p95),
        "err3d_rms_m": float(np.sqrt(np.mean(e3_arr ** 2))),
    }
