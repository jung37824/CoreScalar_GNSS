# demo/python/cs_nav_loader.py
"""
CoreScalar On-Board Real-Time Positioning Engine - Python ctypes Wrapper.
Loads pre-compiled symbol-hidden shared library (libcs_nav_core.so) and allocates
a single 64-byte aligned static workspace buffer once at initialization.
"""

from __future__ import annotations

import ctypes
import os
from typing import Optional, Sequence

import numpy as np

CS_NAV_WORKSPACE_ALIGN = 64

MODE_WLS_ONLY   = 0
MODE_GROUND_PPP = 1
MODE_GROUND_RTK = 2
MODE_HYBRID     = 3

REL_NATIVE        = 0
REL_CALIBRATED_4D = 1

SYS_GPS     = 0
SYS_GALILEO = 1
SYS_BEIDOU  = 2
SYS_GLONASS = 3
SYS_QZSS    = 4

FIX_NONE      = 0
FIX_SPP_WLS   = 1
FIX_PPP_FLOAT = 2
FIX_RTK_FLOAT = 3
FIX_RTK_FIXED = 4

FIX_STATUS_NAMES = {
    FIX_NONE:      "NONE",
    FIX_SPP_WLS:   "SPP_WLS",
    FIX_PPP_FLOAT: "PPP_FLOAT",
    FIX_RTK_FLOAT: "RTK_FLOAT",
    FIX_RTK_FIXED: "RTK_FIXED",
}

OBS_P1        = 1 << 0
OBS_P2        = 1 << 1
OBS_L1        = 1 << 2
OBS_L2        = 1 << 3
OBS_DOPPLER1  = 1 << 4
OBS_BASE_DD   = 1 << 5
OBS_SLIP_HINT = 1 << 6

FEAT_SHAPIRO = 1 << 0
FEAT_J2_CLK  = 1 << 1
FEAT_IGG3    = 1 << 2
FEAT_NHC     = 1 << 3
FEAT_ZUPT    = 1 << 4
FEAT_PAR     = 1 << 5
FEAT_DEFAULT = 0x3F

_ROOT_DIR = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
_DEFAULT_LIB_CANDIDATES = [
    os.path.join(_ROOT_DIR, "prebuilt", "linux_x86_64", "libcs_nav_core.so"),
    os.path.join(_ROOT_DIR, "out_linux", "libcs_nav_core.so"),
    os.path.join(_ROOT_DIR, "out", "libcs_nav_core.so"),
]


class CsNavLicenseBlob(ctypes.Structure):
    _fields_ = [
        ("data",      ctypes.POINTER(ctypes.c_uint8)),
        ("size",      ctypes.c_size_t),
        ("device_id", ctypes.c_uint64),
    ]


class CsNavConfig(ctypes.Structure):
    _fields_ = [
        ("abi_version",     ctypes.c_uint32),
        ("mode",            ctypes.c_int),
        ("rel_mode",        ctypes.c_int),
        ("max_sats",        ctypes.c_uint32),
        ("feature_flags",   ctypes.c_uint32),
        ("sigma_acc_horiz", ctypes.c_double),
        ("sigma_acc_vert",  ctypes.c_double),
        ("osc_sf",          ctypes.c_double),
        ("osc_sg",          ctypes.c_double),
        ("tropo_rw_psd",    ctypes.c_double),
        ("elev_mask_rad",   ctypes.c_double),
        ("igg3_k0",         ctypes.c_double),
        ("igg3_k1",         ctypes.c_double),
        ("rtk_ratio_min",   ctypes.c_double),
    ]


class CsNavSatObs(ctypes.Structure):
    _fields_ = [
        ("sys",            ctypes.c_uint8),
        ("prn",            ctypes.c_uint8),
        ("valid_mask",     ctypes.c_uint16),
        ("reserved",       ctypes.c_uint32),
        ("f1_hz",          ctypes.c_double),
        ("f2_hz",          ctypes.c_double),
        ("sat_pos_ecef",   ctypes.c_double * 3),
        ("sat_vel_ecef",   ctypes.c_double * 3),
        ("sat_clk_bias",   ctypes.c_double),
        ("sat_clk_drift",  ctypes.c_double),
        ("p1_m",           ctypes.c_double),
        ("p2_m",           ctypes.c_double),
        ("l1_cycles",      ctypes.c_double),
        ("l2_cycles",      ctypes.c_double),
        ("doppler1_hz",    ctypes.c_double),
        ("cn0_dbhz",       ctypes.c_double),
        ("base_p1_m",      ctypes.c_double),
        ("base_p2_m",      ctypes.c_double),
        ("base_l1_cycles", ctypes.c_double),
        ("base_l2_cycles", ctypes.c_double),
    ]


class CsNavEpochInput(ctypes.Structure):
    _fields_ = [
        ("gps_time_s",     ctypes.c_double),
        ("num_sats",       ctypes.c_uint32),
        ("base_pos_valid", ctypes.c_uint32),
        ("base_pos_ecef",  ctypes.c_double * 3),
        ("sats",           ctypes.POINTER(CsNavSatObs)),
    ]


class CsNavSolution(ctypes.Structure):
    _fields_ = [
        ("gps_time_s",         ctypes.c_double),
        ("fix_status",         ctypes.c_int),
        ("sats_used",          ctypes.c_uint32),
        ("sats_rejected_igg3", ctypes.c_uint32),
        ("cycle_slip_count",   ctypes.c_uint32),
        ("pos_ecef",           ctypes.c_double * 3),
        ("vel_ecef",           ctypes.c_double * 3),
        ("llh",                ctypes.c_double * 3),
        ("std_enu",            ctypes.c_double * 3),
        ("clk_bias_m",         ctypes.c_double),
        ("clk_drift_mps",      ctypes.c_double),
        ("zwd_m",              ctypes.c_double),
        ("pdop",               ctypes.c_double),
        ("rtk_ratio",          ctypes.c_double),
        ("rms_code_m",         ctypes.c_double),
        ("rms_phase_m",        ctypes.c_double),
        ("nhc_active",         ctypes.c_uint32),
        ("zupt_active",        ctypes.c_uint32),
    ]


class CsNavDiagnostics(ctypes.Structure):
    _fields_ = [
        ("workspace_bytes_used", ctypes.c_size_t),
        ("total_epochs",         ctypes.c_uint64),
        ("heap_alloc_bytes",     ctypes.c_uint64),
        ("last_rel_clk_max_ns",  ctypes.c_double),
        ("last_shapiro_max_mm",  ctypes.c_double),
        ("last_j2_max_mm",       ctypes.c_double),
    ]


def _resolve_lib_path(lib_path: Optional[str]) -> str:
    if lib_path:
        if not os.path.isfile(lib_path):
            raise FileNotFoundError(f"CoreScalar Nav library not found: {lib_path}")
        return lib_path
    for cand in _DEFAULT_LIB_CANDIDATES:
        if os.path.isfile(cand):
            return cand
    raise FileNotFoundError(
        "Pre-compiled libcs_nav_core.so not found. Run build/build_linux.sh first."
    )


class CoreScalarNav:
    """Zero-allocation C99 ABI wrapper for CoreScalar On-Board Navigation Engine."""

    def __init__(
        self,
        mode: int = MODE_GROUND_PPP,
        rel_mode: int = REL_CALIBRATED_4D,
        lib_path: Optional[str] = None,
        sigma_acc_horiz: Optional[float] = None,
        feature_flags: int = FEAT_DEFAULT,
    ) -> None:
        self.lib_path = _resolve_lib_path(lib_path)
        self._lib = ctypes.CDLL(self.lib_path)
        self._bind_symbols()

        self.cfg = CsNavConfig()
        rc = self._lib.cs_nav_default_config(int(mode), ctypes.byref(self.cfg))
        if rc != 0:
            raise RuntimeError(f"cs_nav_default_config failed: {rc}")

        self.cfg.rel_mode = int(rel_mode)
        self.cfg.feature_flags = int(feature_flags)
        if sigma_acc_horiz is not None:
            self.cfg.sigma_acc_horiz = float(sigma_acc_horiz)

        self.workspace_bytes = int(self._lib.cs_nav_workspace_size(ctypes.byref(self.cfg)))

        self._raw_buf = np.zeros(self.workspace_bytes + CS_NAV_WORKSPACE_ALIGN, dtype=np.uint8)
        raw_addr = int(self._raw_buf.ctypes.data)
        offset = (CS_NAV_WORKSPACE_ALIGN - (raw_addr % CS_NAV_WORKSPACE_ALIGN)) % CS_NAV_WORKSPACE_ALIGN
        self._aligned_view = self._raw_buf[offset : offset + self.workspace_bytes]
        ws_ptr = ctypes.c_void_p(int(self._aligned_view.ctypes.data))

        self._ctx = ctypes.c_void_p()
        rc = self._lib.cs_nav_init(
            ws_ptr,
            ctypes.c_size_t(self.workspace_bytes),
            ctypes.byref(self.cfg),
            None,
            ctypes.byref(self._ctx),
        )
        if rc != 0:
            raise RuntimeError(f"cs_nav_init failed: {rc}")

    def _bind_symbols(self) -> None:
        self._lib.cs_nav_get_abi_version.argtypes = []
        self._lib.cs_nav_get_abi_version.restype = ctypes.c_uint32

        self._lib.cs_nav_default_config.argtypes = [ctypes.c_int, ctypes.POINTER(CsNavConfig)]
        self._lib.cs_nav_default_config.restype = ctypes.c_int

        self._lib.cs_nav_workspace_size.argtypes = [ctypes.POINTER(CsNavConfig)]
        self._lib.cs_nav_workspace_size.restype = ctypes.c_size_t

        self._lib.cs_nav_init.argtypes = [
            ctypes.c_void_p,
            ctypes.c_size_t,
            ctypes.POINTER(CsNavConfig),
            ctypes.POINTER(CsNavLicenseBlob),
            ctypes.POINTER(ctypes.c_void_p),
        ]
        self._lib.cs_nav_init.restype = ctypes.c_int

        self._lib.cs_nav_reset.argtypes = [ctypes.c_void_p]
        self._lib.cs_nav_reset.restype = ctypes.c_int

        self._lib.cs_nav_step_epoch.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(CsNavEpochInput),
            ctypes.POINTER(CsNavSolution),
        ]
        self._lib.cs_nav_step_epoch.restype = ctypes.c_int

        self._lib.cs_nav_get_diagnostics.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(CsNavDiagnostics),
        ]
        self._lib.cs_nav_get_diagnostics.restype = ctypes.c_int

    @property
    def abi_version(self) -> tuple[int, int, int]:
        v = int(self._lib.cs_nav_get_abi_version())
        return ((v >> 16) & 0xFF, (v >> 8) & 0xFF, v & 0xFF)

    def reset(self) -> None:
        rc = self._lib.cs_nav_reset(self._ctx)
        if rc != 0:
            raise RuntimeError(f"cs_nav_reset failed: {rc}")

    def step_epoch(
        self,
        gps_time_s: float,
        sat_obs: Sequence[CsNavSatObs],
        base_pos_ecef: Optional[Sequence[float]] = None,
    ) -> CsNavSolution:
        n = len(sat_obs)
        arr_type = CsNavSatObs * n
        sat_arr = arr_type(*sat_obs)

        inp = CsNavEpochInput()
        inp.gps_time_s = float(gps_time_s)
        inp.num_sats = n
        if base_pos_ecef is not None:
            inp.base_pos_valid = 1
            for k in range(3):
                inp.base_pos_ecef[k] = float(base_pos_ecef[k])
        else:
            inp.base_pos_valid = 0
        inp.sats = sat_arr

        sol = CsNavSolution()
        rc = self._lib.cs_nav_step_epoch(self._ctx, ctypes.byref(inp), ctypes.byref(sol))
        if rc != 0:
            raise RuntimeError(f"cs_nav_step_epoch failed: {rc}")
        return sol

    def get_diagnostics(self) -> CsNavDiagnostics:
        diag = CsNavDiagnostics()
        rc = self._lib.cs_nav_get_diagnostics(self._ctx, ctypes.byref(diag))
        if rc != 0:
            raise RuntimeError(f"cs_nav_get_diagnostics failed: {rc}")
        return diag
