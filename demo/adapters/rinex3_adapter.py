# demo/adapters/rinex3_adapter.py
"""
Standard RINEX v3.0x Observation Adapter (Single-Receiver WLS/PPP & Rover+Base RTK).
Includes exact Base-to-Rover transmission-time alignment so RTK double-differences
remain unbiased regardless of rover vs. base receiver clock offsets or baseline length.
"""

from __future__ import annotations

import os
import sys
from dataclasses import dataclass
from typing import Dict, Iterator, List, Optional, Sequence, Tuple, Union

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
)

from .brdc_ephem import BroadcastEphemerisStore, SatOrbitClockState
from .gnss_time import (
    C0,
    RINEX_SYS_TO_ENUM,
    compute_phase_windup_cycles,
    get_carrier_freq_hz,
    sagnac_range,
    ymdhms_to_gpst,
)
from .sp3_clk_interp import PreciseOrbitClockStore

OrbitSource = Union[BroadcastEphemerisStore, PreciseOrbitClockStore]

_BAND_PREFS: Dict[str, Tuple[str, Tuple[str, ...]]] = {
    "G": ("1", ("2", "5")),
    "E": ("1", ("5", "7")),
    "C": ("2", ("6", "7")),
    "J": ("1", ("2", "5")),
    "R": ("1", ("2",)),
}

_ATTR_PRIORITY: Dict[Tuple[str, str], Tuple[str, ...]] = {
    ("G", "1"): ("C", "W", "S", "L", "X", "P", "Y"),
    ("G", "2"): ("W", "L", "S", "X", "D", "C", "P", "Y"),
    ("G", "5"): ("Q", "X", "I"),
    ("E", "1"): ("C", "X", "B", "A"),
    ("E", "5"): ("Q", "X", "I"),
    ("E", "7"): ("Q", "X", "I"),
    ("C", "2"): ("I", "Q", "X"),
    ("C", "6"): ("I", "Q", "X"),
    ("C", "7"): ("I", "Q", "X"),
    ("J", "1"): ("C", "L", "S", "X"),
    ("J", "2"): ("L", "S", "X"),
    ("J", "5"): ("Q", "X", "I"),
    ("R", "1"): ("C", "P"),
    ("R", "2"): ("C", "P"),
}


@dataclass
class RinexObsValue:
    val: float
    lli: int = 0
    ssi: int = 0


@dataclass
class RinexRawEpoch:
    gps_time_s: float
    flag: int
    sats: Dict[Tuple[str, int], Dict[str, RinexObsValue]]


@dataclass
class RinexObsFile:
    approx_pos_ecef: Optional[np.ndarray]
    obs_types: Dict[str, List[str]]
    epochs: List[RinexRawEpoch]


def parse_rinex3_obs_file(rinex_path: str) -> RinexObsFile:
    obs_types: Dict[str, List[str]] = {}
    approx_pos: Optional[np.ndarray] = None
    epochs: List[RinexRawEpoch] = []

    in_header = True
    last_sys_hdr = ""
    cur_epoch: Optional[RinexRawEpoch] = None

    with open(rinex_path, "r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            if in_header:
                label = line[60:].strip()
                if label == "APPROX POSITION XYZ":
                    parts = line[:60].split()
                    if len(parts) >= 3:
                        approx_pos = np.array(
                            [float(parts[0]), float(parts[1]), float(parts[2])],
                            dtype=np.float64,
                        )
                elif label == "SYS / # / OBS TYPES":
                    sc = line[0].strip()
                    if sc:
                        last_sys_hdr = sc
                        obs_types[sc] = line[7:60].split()
                    elif last_sys_hdr:
                        obs_types[last_sys_hdr].extend(line[7:60].split())
                elif label == "END OF HEADER":
                    in_header = False
                continue

            if not line.strip():
                continue

            if line.startswith(">"):
                if cur_epoch is not None and cur_epoch.sats:
                    epochs.append(cur_epoch)
                parts = line[1:].split()
                if len(parts) >= 7:
                    yr, mo, dy = int(parts[0]), int(parts[1]), int(parts[2])
                    hr, mn, sc = int(parts[3]), int(parts[4]), float(parts[5])
                    flag = int(parts[6])
                    _, _, t_gpst = ymdhms_to_gpst(yr, mo, dy, hr, mn, sc)
                    cur_epoch = RinexRawEpoch(gps_time_s=t_gpst, flag=flag, sats={})
                else:
                    cur_epoch = None
                continue

            if cur_epoch is None or cur_epoch.flag != 0:
                continue

            sys_c = line[0]
            if sys_c not in obs_types or sys_c not in RINEX_SYS_TO_ENUM:
                continue
            try:
                prn = int(line[1:3])
            except ValueError:
                continue

            codes = obs_types[sys_c]
            sat_map: Dict[str, RinexObsValue] = {}
            for idx, code in enumerate(codes):
                base = 3 + idx * 16
                if base >= len(line):
                    break
                val_str = line[base : base + 14].strip()
                if not val_str:
                    continue
                try:
                    val = float(val_str)
                except ValueError:
                    continue
                lli_ch = line[base + 14 : base + 15].strip() if base + 14 < len(line) else ""
                ssi_ch = line[base + 15 : base + 16].strip() if base + 15 < len(line) else ""
                lli = int(lli_ch) if lli_ch.isdigit() else 0
                ssi = int(ssi_ch) if ssi_ch.isdigit() else 0
                sat_map[code] = RinexObsValue(val=val, lli=lli, ssi=ssi)

            if sat_map:
                cur_epoch.sats[(sys_c, prn)] = sat_map

    if cur_epoch is not None and cur_epoch.sats:
        epochs.append(cur_epoch)

    return RinexObsFile(approx_pos_ecef=approx_pos, obs_types=obs_types, epochs=epochs)


def _pick_obs(
    sat_obs: Dict[str, RinexObsValue],
    obs_kind: str,
    sys_c: str,
    band: str,
) -> Optional[RinexObsValue]:
    attrs = _ATTR_PRIORITY.get((sys_c, band), ("C", "W", "Q", "X", "I", "L", "S"))
    for a in attrs:
        code = f"{obs_kind}{band}{a}"
        if code in sat_obs:
            return sat_obs[code]
    prefix = f"{obs_kind}{band}"
    for code, v in sat_obs.items():
        if code.startswith(prefix):
            return v
    return None


@dataclass
class AdaptedEpoch:
    gps_time_s: float
    base_pos_ecef: Optional[np.ndarray]
    sats: List[CsNavSatObs]


class Rinex3CoreAdapter:
    """
    Converts parsed RINEX v3 observation streams + Broadcast/Precise orbits into
    CsNavSatObs arrays for CoreScalarNav (WLS / PPP / RTK).
    """

    def __init__(
        self,
        orbit_source: OrbitSource,
        systems: Sequence[str] = ("G", "E", "C", "J"),
        enable_phase_windup: bool = False,
        base_pos_override: Optional[np.ndarray] = None,
        l1_only: bool = False,
    ) -> None:
        self.orbit_source = orbit_source
        self.allowed_systems = set(systems)
        self.enable_phase_windup = enable_phase_windup
        self.base_pos_override = base_pos_override
        self.l1_only = l1_only
        self._windup_state: Dict[Tuple[str, int], float] = {}

    def _build_sat_obs(
        self,
        t_rx_gpst: float,
        t_base_gpst: float,
        sys_c: str,
        prn: int,
        rover_map: Dict[str, RinexObsValue],
        base_map: Optional[Dict[str, RinexObsValue]],
        approx_rx_pos: Optional[np.ndarray],
        base_pos_ecef: Optional[np.ndarray],
    ) -> Optional[CsNavSatObs]:
        if sys_c not in self.allowed_systems or sys_c not in _BAND_PREFS:
            return None

        b1, b2_cands = _BAND_PREFS[sys_c]
        p1 = _pick_obs(rover_map, "C", sys_c, b1)
        if p1 is None or not (1.5e7 < p1.val < 4.5e7):
            return None

        l1 = _pick_obs(rover_map, "L", sys_c, b1)
        d1 = _pick_obs(rover_map, "D", sys_c, b1)
        s1 = _pick_obs(rover_map, "S", sys_c, b1)

        chosen_b2 = None
        p2 = None
        l2 = None
        if not self.l1_only:
            for b2 in b2_cands:
                cand_p2 = _pick_obs(rover_map, "C", sys_c, b2)
                cand_l2 = _pick_obs(rover_map, "L", sys_c, b2)
                if cand_p2 is not None and (1.5e7 < cand_p2.val < 4.5e7):
                    chosen_b2 = b2
                    p2 = cand_p2
                    l2 = cand_l2
                    break

        has_dual_code = p2 is not None
        sat_state: Optional[SatOrbitClockState] = self.orbit_source.eval_sat_at_transmission(
            sys_c=sys_c,
            prn=prn,
            t_rx_gpst=t_rx_gpst,
            pseudorange_m=p1.val,
            apply_single_freq_tgd=(not has_dual_code),
        )
        if sat_state is None:
            return None

        f1_hz = get_carrier_freq_hz(sys_c, b1, sat_state.glo_fcn)
        f2_hz = get_carrier_freq_hz(sys_c, chosen_b2, sat_state.glo_fcn) if chosen_b2 else 0.0
        if f1_hz <= 0.0:
            return None

        obs = CsNavSatObs()
        obs.sys = RINEX_SYS_TO_ENUM[sys_c]
        obs.prn = prn
        obs.f1_hz = f1_hz
        obs.f2_hz = f2_hz

        for k in range(3):
            obs.sat_pos_ecef[k] = float(sat_state.pos_ecef[k])
            obs.sat_vel_ecef[k] = float(sat_state.vel_ecef[k])
        obs.sat_clk_bias = float(sat_state.clk_poly_s)
        obs.sat_clk_drift = float(sat_state.clk_poly_drift_sps)

        vmask = OBS_P1
        obs.p1_m = float(p1.val)
        if p2 is not None and f2_hz > 0.0:
            obs.p2_m = float(p2.val)
            vmask |= OBS_P2

        windup_cyc = 0.0
        if self.enable_phase_windup and approx_rx_pos is not None and np.linalg.norm(approx_rx_pos) > 1e5:
            prev_wu = self._windup_state.get((sys_c, prn))
            windup_cyc = compute_phase_windup_cycles(
                sat_state.pos_ecef, approx_rx_pos, t_rx_gpst, prev_wu
            )
            self._windup_state[(sys_c, prn)] = windup_cyc

        if l1 is not None:
            obs.l1_cycles = float(l1.val) - windup_cyc
            vmask |= OBS_L1
            if (l1.lli & 0x01) != 0:
                vmask |= OBS_SLIP_HINT
        if l2 is not None and f2_hz > 0.0:
            obs.l2_cycles = float(l2.val) - windup_cyc
            vmask |= OBS_L2
            if (l2.lli & 0x01) != 0:
                vmask |= OBS_SLIP_HINT
        if d1 is not None:
            obs.doppler1_hz = float(d1.val)
            vmask |= OBS_DOPPLER1
        obs.cn0_dbhz = float(s1.val) if s1 is not None else 42.0

        # RTK Base Station matching with exact Base-to-Rover transmission-time alignment (Dual-Freq & L1-Only)
        if base_map is not None:
            bp1 = _pick_obs(base_map, "C", sys_c, b1)
            bl1 = _pick_obs(base_map, "L", sys_c, b1)
            if bp1 is not None and bl1 is not None:
                delta_align_m = 0.0
                if base_pos_ecef is not None and np.linalg.norm(base_pos_ecef) > 1e5:
                    base_sat_state = self.orbit_source.eval_sat_at_transmission(
                        sys_c=sys_c,
                        prn=prn,
                        t_rx_gpst=t_base_gpst,
                        pseudorange_m=bp1.val,
                        apply_single_freq_tgd=False,
                    )
                    if base_sat_state is not None:
                        rho_b_core = sagnac_range(sat_state.pos_ecef, base_pos_ecef)
                        rho_b_true = sagnac_range(base_sat_state.pos_ecef, base_pos_ecef)
                        dclk_sat_m = C0 * (
                            (sat_state.clk_poly_s + sat_state.dt_rel_s)
                            - (base_sat_state.clk_poly_s + base_sat_state.dt_rel_s)
                        )
                        delta_align_m = (rho_b_core - rho_b_true) - dclk_sat_m

                lam1 = C0 / f1_hz
                obs.base_p1_m = float(bp1.val) + delta_align_m
                obs.base_l1_cycles = float(bl1.val) + (delta_align_m / lam1)
                vmask |= OBS_BASE_DD
                if (bl1.lli & 0x01) != 0:
                    vmask |= OBS_SLIP_HINT

                if chosen_b2 is not None and f2_hz > 0.0:
                    bp2 = _pick_obs(base_map, "C", sys_c, chosen_b2)
                    bl2 = _pick_obs(base_map, "L", sys_c, chosen_b2)
                    if bp2 is not None and bl2 is not None:
                        lam2 = C0 / f2_hz
                        obs.base_p2_m = float(bp2.val) + delta_align_m
                        obs.base_l2_cycles = float(bl2.val) + (delta_align_m / lam2)
                        if (bl2.lli & 0x01) != 0:
                            vmask |= OBS_SLIP_HINT

        obs.valid_mask = vmask
        return obs

    def iter_epochs(
        self,
        rover_obs_path: str,
        base_obs_path: Optional[str] = None,
        max_base_age_s: float = 0.25,
    ) -> Iterator[AdaptedEpoch]:
        rover_file = parse_rinex3_obs_file(rover_obs_path)
        base_file = parse_rinex3_obs_file(base_obs_path) if base_obs_path else None

        base_pos = self.base_pos_override
        if base_pos is None and base_file is not None:
            base_pos = base_file.approx_pos_ecef

        b_idx = 0
        b_epochs = base_file.epochs if base_file is not None else []
        n_base = len(b_epochs)

        for r_ep in rover_file.epochs:
            matched_base: Optional[RinexRawEpoch] = None
            if n_base > 0:
                while b_idx + 1 < n_base and b_epochs[b_idx + 1].gps_time_s <= r_ep.gps_time_s + max_base_age_s:
                    if abs(b_epochs[b_idx + 1].gps_time_s - r_ep.gps_time_s) <= abs(b_epochs[b_idx].gps_time_s - r_ep.gps_time_s):
                        b_idx += 1
                    else:
                        break
                if abs(b_epochs[b_idx].gps_time_s - r_ep.gps_time_s) <= max_base_age_s:
                    matched_base = b_epochs[b_idx]

            t_base = matched_base.gps_time_s if matched_base is not None else r_ep.gps_time_s
            sat_list: List[CsNavSatObs] = []
            for (sys_c, prn), r_map in sorted(r_ep.sats.items()):
                b_map = matched_base.sats.get((sys_c, prn)) if matched_base is not None else None
                cs_obs = self._build_sat_obs(
                    t_rx_gpst=r_ep.gps_time_s,
                    t_base_gpst=t_base,
                    sys_c=sys_c,
                    prn=prn,
                    rover_map=r_map,
                    base_map=b_map,
                    approx_rx_pos=rover_file.approx_pos_ecef,
                    base_pos_ecef=base_pos,
                )
                if cs_obs is not None:
                    sat_list.append(cs_obs)
                if len(sat_list) >= 32:
                    break

            yield AdaptedEpoch(
                gps_time_s=r_ep.gps_time_s,
                base_pos_ecef=base_pos if matched_base is not None else None,
                sats=sat_list,
            )
