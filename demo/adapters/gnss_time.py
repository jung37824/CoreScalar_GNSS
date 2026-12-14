# demo/adapters/gnss_time.py
"""
GNSS Time Systems, WGS-84/ITRF Coordinate Transforms, Multi-GNSS Carrier Frequencies,
and Phase Wind-Up Correction (Wu et al. 1993) for CoreScalar Nav v1.1 Adapters.
"""

from __future__ import annotations

import datetime
import math
from typing import Dict, Optional, Tuple

import numpy as np

C0 = 299792458.0
GM_WGS84 = 3.986005e14
GM_GALILEO = 3.986004418e14
GM_BEIDOU = 3.986004418e14
GM_GLONASS = 3.986004418e14

OMEGA_E_WGS84 = 7.2921151467e-5
OMEGA_E_BEIDOU = 7.2921150e-5
OMEGA_E_GLONASS = 7.2921150e-5

RE_WGS84 = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)

_GPS_EPOCH = datetime.datetime(1980, 1, 6, 0, 0, 0, tzinfo=datetime.timezone.utc)
_UNIX_EPOCH = datetime.datetime(1970, 1, 1, 0, 0, 0, tzinfo=datetime.timezone.utc)
GPS_UNIX_OFFSET_S = (_GPS_EPOCH - _UNIX_EPOCH).total_seconds()
WEEK_SECONDS = 604800.0
BDT_TO_GPST_OFFSET_S = 14.0
DEFAULT_LEAP_SECONDS = 18.0

RINEX_SYS_TO_ENUM: Dict[str, int] = {
    "G": 0,  # CS_NAV_SYS_GPS
    "E": 1,  # CS_NAV_SYS_GALILEO
    "C": 2,  # CS_NAV_SYS_BEIDOU
    "R": 3,  # CS_NAV_SYS_GLONASS
    "J": 4,  # CS_NAV_SYS_QZSS
}
ENUM_TO_RINEX_SYS: Dict[int, str] = {v: k for k, v in RINEX_SYS_TO_ENUM.items()}

CARRIER_FREQ_HZ: Dict[Tuple[str, str], float] = {
    ("G", "1"): 1575.42e6,
    ("G", "2"): 1227.60e6,
    ("G", "5"): 1176.45e6,
    ("E", "1"): 1575.42e6,
    ("E", "5"): 1176.45e6,
    ("E", "7"): 1207.14e6,
    ("E", "8"): 1191.795e6,
    ("E", "6"): 1278.75e6,
    ("C", "2"): 1561.098e6,
    ("C", "1"): 1575.42e6,
    ("C", "5"): 1176.45e6,
    ("C", "7"): 1207.14e6,
    ("C", "6"): 1268.52e6,
    ("J", "1"): 1575.42e6,
    ("J", "2"): 1227.60e6,
    ("J", "5"): 1176.45e6,
    ("J", "6"): 1278.75e6,
}


def get_carrier_freq_hz(sys_char: str, band: str, glo_fcn: int = 0) -> float:
    if sys_char == "R":
        if band == "1":
            return 1602.0e6 + glo_fcn * 0.5625e6
        if band == "2":
            return 1246.0e6 + glo_fcn * 0.4375e6
        if band == "3":
            return 1202.025e6
    return CARRIER_FREQ_HZ.get((sys_char, band), 0.0)


def ymdhms_to_gpst(year: int, month: int, day: int, hour: int, minute: int, sec: float) -> Tuple[int, float, float]:
    if year < 80:
        year += 2000
    elif year < 100:
        year += 1900
    sec_int = int(math.floor(sec))
    sec_frac = sec - sec_int
    dt = datetime.datetime(year, month, day, hour, minute, 0, tzinfo=datetime.timezone.utc) + datetime.timedelta(seconds=sec_int)
    total_s = (dt - _GPS_EPOCH).total_seconds() + sec_frac
    week = int(math.floor(total_s / WEEK_SECONDS))
    tow = total_s - week * WEEK_SECONDS
    return week, tow, total_s


def gpst_to_unix_millis(continuous_gps_s: float, leap_seconds: float = DEFAULT_LEAP_SECONDS) -> float:
    return (continuous_gps_s + GPS_UNIX_OFFSET_S - leap_seconds) * 1000.0


def unix_millis_to_gpst(unix_millis: float, leap_seconds: float = DEFAULT_LEAP_SECONDS) -> float:
    return (unix_millis * 1e-3) - GPS_UNIX_OFFSET_S + leap_seconds


def llh_to_ecef(lat_rad: float, lon_rad: float, h_m: float) -> np.ndarray:
    s, c = math.sin(lat_rad), math.cos(lat_rad)
    n_val = RE_WGS84 / math.sqrt(1.0 - WGS84_E2 * s * s)
    return np.array([
        (n_val + h_m) * c * math.cos(lon_rad),
        (n_val + h_m) * c * math.sin(lon_rad),
        (n_val * (1.0 - WGS84_E2) + h_m) * s,
    ], dtype=np.float64)


def ecef_to_llh(pos_ecef: np.ndarray) -> Tuple[float, float, float]:
    x, y, z = float(pos_ecef[0]), float(pos_ecef[1]), float(pos_ecef[2])
    r_xy = math.hypot(x, y)
    lon = math.atan2(y, x)
    lat = math.atan2(z, r_xy * (1.0 - WGS84_E2))
    h = 0.0
    for _ in range(6):
        s = math.sin(lat)
        n_val = RE_WGS84 / math.sqrt(1.0 - WGS84_E2 * s * s)
        if r_xy > 1e-3:
            h = r_xy / math.cos(lat) - n_val
        else:
            h = abs(z) - n_val * (1.0 - WGS84_E2)
        lat = math.atan2(z, r_xy * (1.0 - WGS84_E2 * n_val / (n_val + h)))
    return lat, lon, h


def ecef_to_enu_matrix(lat_rad: float, lon_rad: float) -> np.ndarray:
    sl, cl = math.sin(lat_rad), math.cos(lat_rad)
    so, co = math.sin(lon_rad), math.cos(lon_rad)
    return np.array([
        [-so,      co,      0.0],
        [-sl * co, -sl * so, cl],
        [cl * co,  cl * so,  sl],
    ], dtype=np.float64)


def sagnac_range(sat_pos_ecef: np.ndarray, rx_pos_ecef: np.ndarray) -> float:
    """Computes Sagnac-rotated geometric range matching libcs_nav_core.so."""
    rho = float(np.linalg.norm(sat_pos_ecef - rx_pos_ecef))
    tau = rho / C0
    for _ in range(2):
        th = OMEGA_E_WGS84 * tau
        ct, st = math.cos(th), math.sin(th)
        sx = ct * sat_pos_ecef[0] + st * sat_pos_ecef[1]
        sy = -st * sat_pos_ecef[0] + ct * sat_pos_ecef[1]
        sz = sat_pos_ecef[2]
        dx = sx - rx_pos_ecef[0]
        dy = sy - rx_pos_ecef[1]
        dz = sz - rx_pos_ecef[2]
        rho = math.sqrt(dx * dx + dy * dy + dz * dz)
        tau = rho / C0
    return rho


def approx_sun_ecef(continuous_gps_s: float) -> np.ndarray:
    d = (continuous_gps_s - 630763149.0) / 86400.0
    g = math.radians((357.529 + 0.98560028 * d) % 360.0)
    q = math.radians((280.459 + 0.98564736 * d) % 360.0)
    lam = q + math.radians(1.915) * math.sin(g) + math.radians(0.020) * math.sin(2.0 * g)
    eps = math.radians(23.439 - 0.00000036 * d)
    r_au = 1.495978707e11 * (1.00014 - 0.01671 * math.cos(g) - 0.00014 * math.cos(2.0 * g))
    x_i = r_au * math.cos(lam)
    y_i = r_au * math.cos(eps) * math.sin(lam)
    z_i = r_au * math.sin(eps) * math.sin(lam)
    gmst = math.radians((280.46061837 + 360.98564736629 * d) % 360.0)
    cg, sg = math.cos(gmst), math.sin(gmst)
    return np.array([cg * x_i + sg * y_i, -sg * x_i + cg * y_i, z_i], dtype=np.float64)


def compute_phase_windup_cycles(
    sat_pos_ecef: np.ndarray,
    rx_pos_ecef: np.ndarray,
    continuous_gps_s: float,
    prev_windup_cycles: Optional[float] = None,
) -> float:
    sun_pos = approx_sun_ecef(continuous_gps_s)
    e_z = -sat_pos_ecef / np.linalg.norm(sat_pos_ecef)
    s_vec = sun_pos - sat_pos_ecef
    e_s = s_vec / np.linalg.norm(s_vec)
    y_raw = np.cross(e_z, e_s)
    y_norm = np.linalg.norm(y_raw)
    if y_norm < 1e-8:
        return prev_windup_cycles if prev_windup_cycles is not None else 0.0
    e_y = y_raw / y_norm
    e_x = np.cross(e_y, e_z)

    lat, lon, _ = ecef_to_llh(rx_pos_ecef)
    r_enu = ecef_to_enu_matrix(lat, lon)
    r_x = r_enu[1]
    r_y = -r_enu[0]

    k_vec = rx_pos_ecef - sat_pos_ecef
    k_hat = k_vec / np.linalg.norm(k_vec)

    d_sat = e_x - k_hat * float(np.dot(k_hat, e_x)) - np.cross(k_hat, e_y)
    d_rx = r_x - k_hat * float(np.dot(k_hat, r_x)) + np.cross(k_hat, r_y)

    dn = float(np.linalg.norm(d_sat) * np.linalg.norm(d_rx))
    if dn < 1e-12:
        return prev_windup_cycles if prev_windup_cycles is not None else 0.0

    cos_phi = max(-1.0, min(1.0, float(np.dot(d_sat, d_rx)) / dn))
    sign_val = float(np.dot(k_hat, np.cross(d_sat, d_rx)))
    dphi = math.copysign(math.acos(cos_phi), sign_val) / (2.0 * math.pi)

    if prev_windup_cycles is not None:
        n_cycles = round(prev_windup_cycles - dphi)
        return float(n_cycles + dphi)
    return float(dphi)
