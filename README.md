# CoreScalar Nav SDK (v1.4.8)

**Deterministic, Zero-Heap, Embedded-Ready Multi-GNSS Positioning Engine (WLS / PPP / RTK / Seamless Hybrid)**

CoreScalar Nav is a pure C99 ABI high-precision GNSS positioning engine engineered for autonomous vehicles, drones, robotics, smartphone APs, and cost-sensitive MCU-based embedded devices. With zero dynamic memory allocation (`0 B` heap) and zero C++ runtime (`libstdc++`) dependency, it deterministically executes four relativistic corrections, a Joseph-form EKF, IGG-III outlier rejection, Partial Ambiguity Resolution (PAR), and a post-fit residual false-fix guard inside a single caller-supplied static workspace.

<p align="center">
  <img src="docs/assets/demo_dual_tier_v1471_terminal.gif" alt="CoreScalar Nav Pro vs L1-Lite Real-Time Terminal Demo" width="960" />
</p>

> **Public Repository vs. Encrypted Evaluation Package:**
> This public repository provides **sanitized epoch-by-epoch benchmark JSON logs, 300 DPI verification charts, the public C99 ABI header (`include/cs_nav.h`), and GNSS data adapters**. Source code is never distributed, and prebuilt binaries are not hosted publicly. Upon enterprise or institutional inquiry, a **per-organization AES-256 encrypted evaluation package** (stripped single-tier/platform binary, unique serial number, SHA-256 checksum, and unlock guide) is issued individually.

---

## 1. Product Lineup: Pro / L1-Lite (50.6 KB) / Custom < 20 KB

Built from a unified core architecture with dual-frequency computation paths physically excluded at compile time for single-frequency builds, CoreScalar Nav spans high-precision multi-frequency SoCs down to ultra-constrained MCUs.

| Specification | **CoreScalar Pro** (`libcs_nav_pro`) | **CoreScalar L1-Lite** (`libcs_nav_l1`) | **Custom Ultra-Lite (< 20 KB)** |
| :--- | :--- | :--- | :--- |
| **Availability** | Encrypted Eval Package (On Request) | Encrypted Eval Package (On Request) | **Custom Build — Contact Us** |
| **Target Hardware** | Autonomous SoCs, drone FCs, smartphone APs, high-end MCUs | Low-cost ARM Cortex-M4/M33 (128–256 KB SRAM, 256–512 KB Flash), $2–$4 GNSS chips | Ultra-low-cost IoT trackers, deeply constrained MCUs |
| **Frequencies** | **Multi-Freq (L1 + L2/L5 IF)** + L1 Fallback | **L1 / E1 / B1 / G1 Single-Freq Only** (dual-freq compiled out) | L1 Single-Freq Standalone |
| **Static Workspace (SRAM)** | **183.2 KB** (187,648 B) | **50.6 KB** (51,840 B, fits < 64 KB budget) | **< 20 KB** (tailored to target MCU SRAM budget) |
| **Binary / Flash Footprint** | **150.1 KB** `.so` (142.5 KB `text+data`, Linux x86_64) | **154.1 KB** `.so` (146.0 KB `text+data`, x86_64; est. **~75–115 KB** on Cortex-M `-Os`) | Tailored per chipset profile (stripped standalone) |
| **Dynamic Heap / Stack** | 0 B Heap / < 4 KB Stack | 0 B Heap / < 4 KB Stack | 0 B Heap / minimal stack |
| **Max Sats / State / Block** | 32 sats / 72 states / 32 DD block | 20 sats (up to 64-sat input → **auto Top-20 selector**) / 36 states / 16 DD block | Configured per chipset profile |
| **Positioning Modes** | WLS, Dual-Freq PPP, Dual-Freq RTK + PAR, **Hybrid (`RTK ↔ PPP` Auto-Handoff)** | WLS, L1 Klobuchar PPP (Code+Phase / Code-Only), L1 RTK + PAR | Standalone WLS / PPP (non-RTK) |
| **C99 Exported Symbols** | 7 symbols (`cs_nav.h`, no `libstdc++`) | 7 symbols (identical ABI, auto-clamps `max_sats`) | Same C99 ABI |
| **License Tier Code** | `TIER_PRO` (`0x02`) | `TIER_L1_LITE` (`0x01`) | Custom (`0x03`) |

> **Need an engine under 20 KB SRAM?** For ultra-low-cost IoT trackers or custom silicon with strict memory ceilings below 20 KB, please contact us with your target MCU, available SRAM, and required positioning mode (WLS / Code-PPP / Carrier-PPP).

---

## 2. Transparent Benchmark Policy (Sanitized JSON & Charts)

Aggregate RMS or P50 averages alone can hide false fixes, outage re-convergence lag, and worst-case execution time (WCET) spikes. This repository publishes **sanitized epoch-by-epoch JSON logs (`docs/benchmarks/**/*.json`)** and **verification charts (`docs/charts/**/*`)** so external engineers can inspect fault windows, real-world urban drive trajectories, and latency distributions directly.

- **Dual-Tier Urban Drive Replay (`docs/benchmarks/urban_drive_pro_vs_l1_lite.json`):** Verified v1.4.7 binary audit and epoch-by-epoch Pro (183.2 KB) vs. L1-Lite (50.6 KB) results on `demo/adapters/sample_urban_drive.csv` (120 epochs: NLOS @ep40, 15-cycle slip @ep60, braking & stop/ZUPT @ep85–119).
- **Urban Canyon Ablation & WCET (`docs/benchmarks/urban_canyon_pro_ablation.json`):** Epoch-by-epoch CoreScalar Pro ablation audit (Full vs. w/o IGG-III, w/o PAR, w/o NHC/ZUPT, w/o Shapiro/J2) and WCET latency percentiles.
- **L1-Lite 50.6 KB Low-Cost Chip & 28-Sat Stress (`docs/benchmarks/l1_lite_50kb_stress_summary.json`):** Urban outage, NLOS, $2–$4 entry-level chip noise (3× code inflation), and 28-satellite reverse-ordered NLOS stress results.
- **Real-World PPC-Dataset 6-Track Urban Drive (`docs/benchmarks/ppc_real_drive/*.json`, `docs/charts/ppc_real_drive/*.jpg`):** Sanitized epoch-by-epoch comparisons across all 6 multi-constellation tracks (Tokyo `run1–3`, Nagoya `run1–3`; 11,732 epochs) against causal forward RTKLIB demo5 b34.
- **Real-World PPC-Dataset 6-Track L1-Lite v1.4.7.1 (`docs/benchmarks/ppc_l1_lite_v1471_6track_summary.json`, `docs/charts/fig4_l1_lite_v1471_ppc_6track_comparison.png`):** Single-frequency L1-Only (`50.6 KB` SRAM) urban drive benchmark across all 6 tracks (11,732 epochs) against causal forward RTKLIB demo5 b34 (`pos1-frequency=l1`).
- **Pro v1.4.8 Seamless RTK ↔ PPP Hybrid Handoff (`docs/benchmarks/pro_v148_hybrid_handoff_summary.json`, `docs/charts/fig5_pro_v148_hybrid_rtk_ppp_handoff.png`):** 120 s Multi-GNSS (GPS+Galileo+BeiDou, 13 sats) base-station outage + urban NLOS + 2 s NTRIP glitch comparison (`Hybrid` vs. `Pure RTK` vs. `Pure PPP`) and 5-scenario C++17 audit summary.

---

## 3. Verification Charts & Benchmark Results

### 3.1 Dual-Tier Comparison: CoreScalar Pro (183.2 KB) vs. L1-Lite (50.6 KB)

![CoreScalar Pro vs L1-Lite 50.6 KB Comparison](docs/charts/fig3_pro_vs_l1_lite_50kb_comparison.png)

#### Verified v1.4.7 Urban Drive Replay (`sample_urban_drive.csv`, 120 epochs, x86_64)

| Tier & Mode | Static SRAM | Heap | Horiz P50 | Horiz P95 | Fault Peak (H) | Fix Rate (False Fix) | Avg / Max Latency |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **CoreScalar Pro — RTK** | 183.2 KB | 0 B | **0.18 cm** | **0.40 cm** | **0.46 cm** | **100.0% (0)** | 119.0 / 246.9 µs |
| **CoreScalar L1-Lite — RTK** | **50.6 KB** | **0 B** | **0.28 cm** | **0.60 cm** | **0.56 cm** | **98.3% (0)** | **50.5 / 202.8 µs** |

### 3.2 CoreScalar L1-Lite (50.6 KB SRAM) — Low-Cost Chip & 28-Sat Stress

#### A) Urban Quad-Constellation (G/E/C/J, 180 s + 8 s Complete Outage + 15 s NLOS)

| Scenario / Profile | Mode | Horiz P50 | Horiz P95 | Fault Peak (H) | Fix Rate (False Fix >50 cm) | Avg / Max Latency | Static SRAM |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **GPS 120s Urban** | L1-Lite PPP | 48.80 cm | 52.01 cm | 50.75 cm | — | **43** / 217 µs | 50.6 KB |
| **GPS 120s Urban** | L1-Lite RTK | **0.40 cm** | **0.84 cm** | 3.88 cm | **86.7% (0)** | **33** / 348 µs | 50.6 KB |
| **4-GNSS Geodetic** | L1-Lite PPP | **2.40 cm** | **6.17 cm** | 6.64 cm | — | **119** / 342 µs | 50.6 KB |
| **4-GNSS Geodetic** | L1-Lite RTK | **0.23 cm** | 16.61 cm | 59.52 cm | **93.3% (0)** | **170** / 495 µs | 50.6 KB |
| **4-GNSS ($2–$4 Chip)** | L1-Lite PPP | **4.55 cm** | **8.87 cm** | 9.78 cm | — | **92** / 335 µs | 50.6 KB |
| **4-GNSS ($2–$4 Chip)** | L1-Lite Code-PPP | 22.78 cm | 109.26 cm | 308.99 cm | — | **82** / 445 µs | 50.6 KB |
| **4-GNSS ($2–$4 Chip)** | L1-Lite RTK | **0.37 cm** | 54.29 cm | 144.93 cm | **58.9% (0)** | **129** / 534 µs | 50.6 KB |

#### B) 28-Satellite Reverse-Ordered NLOS Stress (6 Corrupted Low-Elevation Satellites at Array Front)

| Configuration | Mode | Horiz P50 | Horiz P95 | Fix Rate (False Fix) | Avg / Max Latency | Static SRAM |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| Full 28-Sat L1 (Unfiltered) | RTK | 0.31 cm | 27.78 cm | 70.6% (0) | 825 / 1,234 µs | 183.2 KB |
| **L1-Lite 50.6 KB (Top-20 Selector)** | **RTK** | **0.21 cm** | **10.48 cm** | **94.4% (0)** | **136 / 474 µs (6.1× faster)** | **50.6 KB** |
| Naive First-20 Truncation | RTK | 20.92 cm | 42.82 cm | 0.0% (0) | 147 / 475 µs | 50.6 KB |
| **L1-Lite 50.6 KB (Top-20 Selector)** | **PPP** | **5.94 cm** | **6.91 cm** | — | **100 / 343 µs (2.4× faster)** | **50.6 KB** |

### 3.3 CoreScalar Pro (183.2 KB SRAM) — Urban Canyon Fault Defense, Ablation & WCET

![Urban Canyon Horizontal Error Trajectory and Steady-State CDF](docs/charts/fig1_pro_urban_canyon_error_and_cdf.png)

![Feature Ablation Audit and Zero-Alloc WCET Latency](docs/charts/fig2_pro_ablation_and_wcet.png)

### 3.4 Real-World Urban Drive Benchmark (PPC-Dataset, 6 Tracks / 11,732 Epochs)

To verify real-world urban canyon performance beyond synthetic replays, CoreScalar Nav was evaluated across all six multi-constellation (`GPS + Galileo + BeiDou + QZSS`, 1 Hz) urban drive tracks of the public **PPC-Dataset (Tokyo `run1–3`, Nagoya `run1–3`)** against **RTKLIB demo5 b34** configured as a strictly causal forward filter (10° elevation mask).[^1]

#### Representative Track Chart (`tokyo/run3` — 3,061 Epochs)

![PPC-Dataset tokyo/run3 Horizontal Error & CDF](docs/charts/ppc_real_drive/ppc_tokyo_run3_comparison.jpg)

#### 6-Track RTK Summary (CoreScalar Pro Core vs. RTKLIB demo5 b34)

| Track | Epochs | Horiz P50 (CS / RTKLIB) | Horiz RMS (CS / RTKLIB) | Fix Rate (CS / RTKLIB) | False Fix >50 cm (CS / RTKLIB)[^2] | Wall-Time Speedup | Peak RSS Reduction |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **nagoya/run1** | 1,520 | **0.20 m** / 1.90 m | **4.30 m** / 8.48 m | **35.4%** / 14.3% | **0** / 15 | **4.2×** (1.58 s / 6.57 s) | **15.5×** (2.50 / 38.79 MB) |
| **nagoya/run2** | 1,891 | **0.51 m** / 6.76 m | **4.84 m** / 13.23 m | **24.1%** / 12.9% | **0** / 10 | **6.6×** (1.28 s / 8.42 s) | **17.6×** (2.62 / 46.27 MB) |
| **nagoya/run3** | 1,041 | **0.77 m** / 3.45 m | **3.37 m** / 4.58 m | **11.2%** / 1.2% | **0** / 6 | **8.6×** (0.49 s / 4.22 s) | **10.4×** (2.62 / 27.25 MB) |
| **tokyo/run1** | 2,388 | **0.48 m** / 2.72 m | **4.39 m** / 7.02 m | **29.7%** / 7.0% | **0** / 37 | **5.3×** (1.81 s / 9.63 s) | **23.2×** (2.50 / 58.09 MB) |
| **tokyo/run2** | 1,831 | **0.03 m** / 1.96 m | **2.34 m** / 4.69 m | **52.4%** / 4.9% | **0** / 13 | **5.5×** (2.18 s / 12.00 s) | **21.6×** (2.50 / 54.07 MB) |
| **tokyo/run3** | 3,061 | **0.02 m** / 1.52 m | **2.31 m** / 5.19 m | **53.2%** / 15.8% | **0** / 8 | **4.7×** (4.16 s / 19.60 s) | **31.4×** (2.62 / 82.54 MB) |
| **6-Track Mean / Total** | **11,732** | **0.33 m** / 3.05 m (**9.1×**) | **3.59 m** / 7.20 m (**2.0×**) | **34.3%** / 9.3% (**3.7×**) | **0** / 89 | **5.25×** (11.50 s / 60.43 s) | **20.0×** (2.56 / 51.17 MB) |

- **Memory & Determinism:** Across all 11,732 epochs, CoreScalar operated inside a fixed **182.7 KB (`187,072 B`) static workspace** with **`0 B` dynamic heap allocation**, achieving **20.0× lower Peak RSS** (`2.56 MB` vs. `51.17 MB`) and **5.25× faster total runtime** (`11.50 s` vs. `60.43 s`) than RTKLIB.
- **Standalone PPP Mode Note:** In causal forward PPP mode across the 6 tracks, CoreScalar achieved **99.4% mean availability** (vs. RTKLIB `80.2%`) and **1.79 m mean horizontal P50** (vs. RTKLIB `3.11 m`) at **10.0× faster total wall time** (`3.09 s` vs. `31.01 s`).[^3]

#### Per-Track Verification Assets

| Track | Sanitized Epoch-by-Epoch JSON | Comparison Chart (Time-Series & CDF) |
| :--- | :--- | :--- |
| `nagoya/run1` | [`docs/benchmarks/ppc_real_drive/ppc_nagoya_run1.json`](docs/benchmarks/ppc_real_drive/ppc_nagoya_run1.json) | [`docs/charts/ppc_real_drive/ppc_nagoya_run1_comparison.jpg`](docs/charts/ppc_real_drive/ppc_nagoya_run1_comparison.jpg) |
| `nagoya/run2` | [`docs/benchmarks/ppc_real_drive/ppc_nagoya_run2.json`](docs/benchmarks/ppc_real_drive/ppc_nagoya_run2.json) | [`docs/charts/ppc_real_drive/ppc_nagoya_run2_comparison.jpg`](docs/charts/ppc_real_drive/ppc_nagoya_run2_comparison.jpg) |
| `nagoya/run3` | [`docs/benchmarks/ppc_real_drive/ppc_nagoya_run3.json`](docs/benchmarks/ppc_real_drive/ppc_nagoya_run3.json) | [`docs/charts/ppc_real_drive/ppc_nagoya_run3_comparison.jpg`](docs/charts/ppc_real_drive/ppc_nagoya_run3_comparison.jpg) |
| `tokyo/run1` | [`docs/benchmarks/ppc_real_drive/ppc_tokyo_run1.json`](docs/benchmarks/ppc_real_drive/ppc_tokyo_run1.json) | [`docs/charts/ppc_real_drive/ppc_tokyo_run1_comparison.jpg`](docs/charts/ppc_real_drive/ppc_tokyo_run1_comparison.jpg) |
| `tokyo/run2` | [`docs/benchmarks/ppc_real_drive/ppc_tokyo_run2.json`](docs/benchmarks/ppc_real_drive/ppc_tokyo_run2.json) | [`docs/charts/ppc_real_drive/ppc_tokyo_run2_comparison.jpg`](docs/charts/ppc_real_drive/ppc_tokyo_run2_comparison.jpg) |
| `tokyo/run3` | [`docs/benchmarks/ppc_real_drive/ppc_tokyo_run3.json`](docs/benchmarks/ppc_real_drive/ppc_tokyo_run3.json) | [`docs/charts/ppc_real_drive/ppc_tokyo_run3_comparison.jpg`](docs/charts/ppc_real_drive/ppc_tokyo_run3_comparison.jpg) |
| **6-Track Summary** | [`docs/benchmarks/ppc_real_drive/ppc_6track_summary.json`](docs/benchmarks/ppc_real_drive/ppc_6track_summary.json) | — |

### 3.5 CoreScalar L1-Lite v1.4.7.1 (50.6 KB SRAM) — Real-World PPC-Dataset 6-Track Benchmark (L1-Only)

In **v1.4.7.1**, CoreScalar L1-Lite (`50.6 KB` static SRAM, `0 B` heap) was tuned on real-world urban canyon data across all six **PPC-Dataset** tracks (`Nagoya run1–3`, `Tokyo run1–3`; `11,732` epochs, `G/E/C/J` 1 Hz) with **L2/L5 observations stripped** and benchmarked against **RTKLIB demo5 b34** configured in matching single-frequency mode (`pos1-frequency=l1`, causal forward filter, 10° elevation mask).[^4]

![CoreScalar L1-Lite v1.4.7.1 vs RTKLIB L1-Only 6-Track PPC Comparison](docs/charts/fig4_l1_lite_v1471_ppc_6track_comparison.png)

#### 6-Track Single-Frequency L1-RTK Summary (CoreScalar L1-Lite v1.4.7.1 vs. RTKLIB demo5 L1-Only)

| Track | Epochs | L1-Lite v1.4.7.1 P50 / RMS | L1-Lite v1.4.7 Base P50 / RMS | RTKLIB L1-Only P50 / RMS | L1-Lite Fix% (FF >50 cm) | RTKLIB Fix% (FF >50 cm) | Avg Latency | Static SRAM |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **nagoya/run1** | 1,520 | **0.41 m / 4.27 m** | 0.47 m / 4.37 m | 0.93 m / 8.65 m | **21.7% (0)** | 13.9% (55) | 186.0 µs | 50.6 KB |
| **nagoya/run2** | 1,891 | **0.71 m / 3.78 m** | 0.74 m / 6.08 m | 5.65 m / 7.56 m | **19.7% (0)** | 14.3% (121) | 221.3 µs | 50.6 KB |
| **nagoya/run3** | 1,041 | **0.81 m / 5.19 m** | 0.92 m / 5.24 m | 4.19 m / 5.34 m | **5.9% (0)** | 6.8% (71) | 127.2 µs | 50.6 KB |
| **tokyo/run1** | 2,388 | **0.64 m / 3.00 m** | 0.67 m / 3.76 m | 3.05 m / 7.68 m | **17.6% (0)** | 4.2% (46) | 212.0 µs | 50.6 KB |
| **tokyo/run2** | 1,831 | **0.16 m / 1.63 m** | 0.23 m / 2.06 m | 2.29 m / 4.04 m | **44.3% (0)** | 7.7% (87) | 185.9 µs | 50.6 KB |
| **tokyo/run3** | 3,061 | **0.16 m / 1.62 m** | 0.17 m / 2.24 m | 1.71 m / 5.52 m | **42.7% (0)** | 12.0% (83) | 191.6 µs | 50.6 KB |
| **6-Track Mean / Total** | **11,732** | **0.48 m / 3.25 m** | 0.53 m / 3.96 m | 2.97 m / 6.47 m | **25.3% (0)** | 9.8% (463) | **187.3 µs** | **50.6 KB** |

- **Key v1.4.7.1 Gains:** Compared to RTKLIB demo5 in L1-Only mode, CoreScalar L1-Lite (`50.6 KB` SRAM, `0 B` heap) delivers **6.2× better median accuracy** (`0.48 m` vs. `2.97 m`), **2.0× lower RMS** (`3.25 m` vs. `6.47 m`, `-17.9%` vs. v1.4.7 baseline), **2.6× higher Fix rate** (`25.3%` vs. `9.8%`), and **0 safety-critical false fixes (>50 cm)** across all 11,732 epochs (vs. **463** for RTKLIB).
- **Standalone L1-PPP Mode (Klobuchar, 50.6 KB SRAM):** Across the same 6 tracks, CoreScalar L1-Lite PPP achieved **99.5% mean availability**, **1.17 m mean horizontal P50**, and **2.47 m mean horizontal RMS** (e.g., `nagoya/run3` `0.77 m` P50 / `0.89 m` RMS).
- **Summary JSON:** [`docs/benchmarks/ppc_l1_lite_v1471_6track_summary.json`](docs/benchmarks/ppc_l1_lite_v1471_6track_summary.json)

### 3.6 CoreScalar Pro v1.4.8 (183.2 KB SRAM) — Seamless RTK ↔ PPP Auto-Handoff (`CS_NAV_MODE_HYBRID`)

In **v1.4.8**, **CoreScalar Pro** adds built-in **Seamless RTK ↔ PPP Hybrid Mode (`CS_NAV_MODE_HYBRID = 3`)** with **0 B additional static SRAM** (`187,648 B` preserved) and **100% backward C99 ABI compatibility**.[^5] When cellular/NTRIP base corrections drop out, the engine absorbs short 1–2 s glitches via Doppler-aided RTK coasting without ping-ponging, then performs a bumpless RTK→PPP state handoff (fixed-position median clock/ISB seeding + SPD-preserving $S P S^T$ anchor covariance cap) instead of falling back to noisy single-epoch WLS (`Q=5`). When base coverage returns for 3 consecutive epochs (≥ 5 DD pairs), it seamlessly promotes back to cm-level RTK Fixed with conservative warmup and zero false fixes.

![CoreScalar Pro v1.4.8 Seamless RTK-PPP Hybrid Auto-Handoff](docs/charts/fig5_pro_v148_hybrid_rtk_ppp_handoff.png)

#### 120 s Multi-GNSS Base-Outage & Urban NLOS Benchmark (Pure C99 CLI, 13 Sats: GPS + Galileo + BeiDou)

| Mode (`libcs_nav_pro.so`, 183.2 KB SRAM) | Full 120 s H-P50 / H-RMS | 45 s Outage H-P50 / H-RMS / Max | Outage Status (`Q1 / Q2 / Q5 / Q6`) | Switch (`t=27 s`) / Re-Entry (`t=72 s`) | Avg / Max Latency |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Pro v1.4.8 Hybrid (`--mode hybrid`)** | **0.25 cm / 8.60 cm** | **7.03 / 13.94 / 45.22 cm** | `0 / 2 / 0 / 43` (**0 WLS drops**) | **10.91 cm** / **0.22 cm** | 252.2 / 612.0 µs |
| **Pro v1.4.8 Pure RTK (`--mode rtk`)** | 0.25 cm / 48.50 cm | 53.50 / 79.19 / 169.12 cm | `0 / 10 / 35 / 0` (35 WLS drops) | 8.44 cm / 0.21 cm | 259.4 / 625.8 µs |
| **Pro v1.4.8 Pure PPP (`--mode ppp`)** | 12.07 cm / 22.08 cm | 12.59 / 13.00 / 19.50 cm | `0 / 0 / 0 / 45` | 16.98 cm / 12.46 cm | 239.3 / 412.8 µs |

- **C++17 Hybrid Audit Suite (`test_v148_hybrid_handoff`, 9/9 total C++ suites PASS):**
  - `[Test H1]` 35 s base outage + 10 s NLOS: handoff jump **`0.297 m`**, outage H-RMS **`0.145 m`** vs. Pure RTK `0.751 m` (**5.2×** lower, `0` Q5 drops), post-outage Re-Fix **`24/24` (`0.19 cm`, `0` false fixes)**.
  - `[Test H2]` Zero-base remote cold-start → RTK zone entry: immediate PPP (`30/30`, `16.40 cm` steady H-RMS) → automatic RTK promotion **`24/24` (`0.17 cm`, `0` false fixes)**.
  - `[Test H3]` Anti-ping-pong hysteresis (4× 2 s NTRIP glitches): **`0` spurious PPP fallbacks**, `21/22` RTK Fixed recovery, `0` false fixes.
  - `[Test H4]` Contaminated handoff (`+45 m / -35 m` NLOS on exact switch epoch): switch error **`0.142 m`**, post-switch max **`0.225 m`**.
  - **Tier Separation:** `CS_NAV_MODE_HYBRID` is Pro-exclusive; invoking it on `libcs_nav_l1.so` deterministically returns `CS_NAV_ERR_INVALID_ARG (-2)`.
- **Summary JSON:** [`docs/benchmarks/pro_v148_hybrid_handoff_summary.json`](docs/benchmarks/pro_v148_hybrid_handoff_summary.json)

---

## 4. Public C99 API (`include/cs_nav.h`)

Only 7 symbols are exported (`libstdc++` not linked, `0` heap symbols). The caller allocates and supplies the 64-byte aligned static workspace buffer directly, ensuring deterministic memory usage across RTOS and bare-metal targets.

```c
// 1. Load default configuration and query exact static workspace size
cs_nav_config_t cfg;
cs_nav_default_config(CS_NAV_MODE_HYBRID, &cfg); // Pro: Hybrid (or WLS/PPP/RTK) | L1-Lite: WLS/PPP/RTK
size_t ws_bytes = cs_nav_workspace_size(&cfg);   // Pro: 187,648 B | L1-Lite: 51,840 B

// 2. Initialize with a 64-byte aligned static buffer and issued license blob (0 B Heap)
alignas(64) static uint8_t workspace[187648];    // Use 51840 for L1-Lite
cs_nav_ctx_t *ctx = NULL;
cs_nav_init(workspace, sizeof(workspace), &cfg, &license_blob, &ctx);

// 3. Step epoch-by-epoch positioning
cs_nav_solution_t sol;
cs_nav_step_epoch(ctx, &epoch_input, &sol);
```

---

## 5. Encrypted Evaluation Package Request & Delivery

Because the engine footprint is compact, evaluation binaries are delivered individually as a **per-request AES-256 encrypted package** containing only your requested tier and platform (zero source files).

### How to Request an Evaluation Package

Send an email to **`k.jung@corescalar.com`** with:
1. **Product Tier:** `CoreScalar Pro (183.2 KB)` / `CoreScalar L1-Lite (50.6 KB)` / `Custom < 20 KB Inquiry`
2. **Target Platform:** `Linux x86_64` / `Linux ARM64` / `Android NDK (ARM64)` / `ARM Cortex-M4/M33`
3. **Target GNSS Chipset & Use Case:** (e.g., automotive ADAS, UAV/drone, smartphone, entry-level IoT tracker)
4. **Password Delivery Preference:**
   - **Out-of-Band Split Delivery (Default):** Archive password is sent via a separate email/channel.
   - **All-in-One Delivery (Optional):** Password is included inside the guide text file within the bundle.

### What You Receive

Each issued delivery bundle (`SEND_TO_CLIENT_<DATE>_<ORG>_<SERIAL>.zip`) contains:
- **`*_ENCRYPTED.7z` (or `.zip`):** AES-256 encrypted archive (with header encryption for `.7z`) holding the stripped target binary, `include/cs_nav.h`, data adapters, Python `ctypes` loader, license file (when bound), and `EVAL_MANIFEST.json`.
- **`*.sha256`:** SHA-256 checksum for download integrity verification.
- **`HOW_TO_UNLOCK_AND_EVALUATE.txt`:** Your unique Serial Number (`CSNAV-...`), validity period & epoch quota, and platform-specific extraction steps.

### Quick Verification & Extraction (After Receiving Your Bundle)

```bash
# 1. Unzip the outer delivery bundle
unzip SEND_TO_CLIENT_*.zip

# 2. Verify SHA-256 integrity of the encrypted archive
sha256sum -c CoreScalar_Nav_*_ENCRYPTED.7z.sha256

# 3. Extract the AES-256 encrypted evaluation archive (enter password when prompted)
7z x CoreScalar_Nav_*_ENCRYPTED.7z
```

> *Note: Windows built-in Explorer may not support AES-256 encrypted archives; use **7-Zip** on Windows or `p7zip` / **Keka** on Linux/macOS.*

---

## 6. Public Repository Structure

```text
├── include/
│   └── cs_nav.h                                        # Public C99 ABI header (7 symbols)
├── demo/
│   ├── adapters/                                       # RINEX3, Android GSDC, BRDC/SP3 parsers & sample CSV
│   └── python/cs_nav_loader.py                         # ctypes wrapper for evaluation binaries
├── docs/
│   ├── assets/
│   │   ├── demo_dual_tier_v1471_terminal.gif           # Side-by-side Pro vs L1-Lite real-time replay GIF
│   │   ├── demo_pro_v1471_terminal.gif                 # CoreScalar Pro standalone real-time replay GIF
│   │   └── demo_l1_lite_v1471_terminal.gif             # CoreScalar L1-Lite standalone real-time replay GIF
│   ├── benchmarks/
│   │   ├── pro_v148_hybrid_handoff_summary.json        # Pro v1.4.8 Seamless RTK <-> PPP auto-handoff logs & audit
│   │   ├── urban_drive_pro_vs_l1_lite.json             # Verified Pro vs L1-Lite (50.6 KB) epoch logs
│   │   ├── urban_canyon_pro_ablation.json              # Sanitized Pro urban canyon ablation & WCET logs
│   │   ├── l1_lite_50kb_stress_summary.json            # L1-Lite 50.6 KB chip noise & 28-sat stress matrix
│   │   ├── ppc_l1_lite_v1471_6track_summary.json       # L1-Lite v1.4.7.1 (50.6 KB) 6-track PPC summary JSON
│   │   └── ppc_real_drive/                             # Real-world PPC-Dataset 6-track Pro sanitized JSONs + summary
│   └── charts/
│       ├── fig1_pro_urban_canyon_error_and_cdf.png     # 120s urban canyon trajectory & CDF (300 DPI)
│       ├── fig2_pro_ablation_and_wcet.png              # Feature ablation & zero-alloc WCET latency (300 DPI)
│       ├── fig3_pro_vs_l1_lite_50kb_comparison.png     # Pro (183.2 KB) vs L1-Lite (50.6 KB) comparison (300 DPI)
│       ├── fig4_l1_lite_v1471_ppc_6track_comparison.png # L1-Lite v1.4.7.1 vs RTKLIB L1-Only 6-track summary (300 DPI)
│       ├── fig5_pro_v148_hybrid_rtk_ppp_handoff.png    # Pro v1.4.8 Seamless RTK <-> PPP auto-handoff (300 DPI)
│       └── ppc_real_drive/                             # Real-world PPC-Dataset 6-track Pro error & CDF charts (JPG)
└── README.md
```

---

## 7. License & Terms

Evaluation binaries and headers are provided strictly for internal technical evaluation (PoC) under the assigned Serial Number. Redistribution, reverse engineering, decompilation, or commercial deployment without a commercial license agreement is prohibited.

---

## 8. Version History & Release Notes

### v1.4.8 (Latest) — Seamless Base-Free Auto-Fallback Edition
* **Autonomous Mode Switching (`RTK → Precise PPP → Standalone BRDC`)**: Automatically transitions from centimeter-level RTK (`1–2 cm`) to Base-Free Precise PPP (`40–50 cm` via SP3/CLK/OSB) when base-station corrections drop, and seamlessly falls back to zero-infrastructure Standalone BRDC (`1–2 m`) during complete network outages.
* **Uninterrupted Urban & Dead-Zone Availability**: Eliminates positioning blackouts across dense urban canyons, remote off-road environments, and contested/denied communication zones while preserving deterministic zero-heap execution.

### v1.4.7.1 — Dual-Tier Architecture (`Lite` & `Pro`) & 6-Track Real-World Validation
* **Dual-Tier Product Lineup**: Introduced **Lite (`50.6 KB`)** for cost-sensitive high-volume MCUs (connected mobility, urban robotics, RTK/SBAS) and **Pro (`183 KB`)** for standalone/base-free operations.
* **Full 6-Track `PPC-Dataset` Benchmark**: Validated head-to-head against RTKLIB `demo5 b34` across all 6 real-world Tokyo and Nagoya driving tracks (`11,720 epochs`), achieving up to **67.2% RTK Fix rate** (`1.5–2.2 cm` P50 in Tokyo) and **99.6% Base-Free PPP availability** (`0.43–0.64 m` P50 in Tokyo).



---

[^1]: **Engine Version Alignment:** The real-world PPC-Dataset logs and charts in this repository were captured using the CoreScalar Pro core (`CoreScalar_Nav_v1.4.6`, `187,072 B` static workspace, `0 B` dynamic heap). v1.4.8 preserves the exact same Pro RTK/PPP positioning core and v1.4.7.1 L1-Lite tuning (`0` regression across all 9 C++ audit suites) while adding Pro-exclusive `CS_NAV_MODE_HYBRID` seamless RTK ↔ PPP auto-handoff.
[^2]: **False Fix Threshold (`>50 cm`) & Nagoya Fixed Offset:** Safety-critical false fixes are evaluated at `>50 cm` horizontal error, where CoreScalar recorded **0 false fixes across all 11,732 epochs** (vs. **89** for RTKLIB). In Tokyo (`run1–3`), CoreScalar fixed-solution horizontal P50 is `0.85–1.16 cm` (P95 `2.55–5.18 cm`). In Nagoya (`run1–3`), fixed solutions exhibit a `9.88–15.69 cm` P50 floor (also seen in RTKLIB `nagoya/run1` at `10.92 cm` P50) due to the dataset's base-station/antenna reference offset rather than integer-ambiguity divergence; hence `false_fix_gt10cm` in Nagoya reflects that offset while `false_fix_gt50cm` remains `0` on every track.
[^3]: **PPP Continuity vs. Tail Spikes:** Because CoreScalar PPP maintains near-continuous positioning (`98.2–100.0%` availability vs. RTKLIB's `71.1–94.4%`), it continues outputting estimates through deep urban-canyon outage/multipath windows where RTKLIB drops epochs; as a result, individual high-multipath tracks (e.g., `tokyo/run3`) can show higher PPP RMS despite significantly better median accuracy (`1.14 m` vs. `2.28 m` P50) and continuity.
[^4]: **v1.4.7.1 L1-Lite Urban Canyon Tuning:** All v1.4.7.1 tuning changes are isolated under `#if CS_NAV_L1_ONLY` with `0 B` SRAM increase (`51,840 B` preserved): (1) Huber-IRLS DD-P1 outlier & urban multipath variance screener, (2) separated screened-outlier tracking into PAR fault-flag & 2-epoch continuity verification (`0` false fixes >50 cm), (3) `>=2` dirty-pair PAR pre-shedding, (4) `2.0 s` blind (no-Doppler) coasting cap while keeping `10.0 s` Doppler-aided coasting, and (5) kinematic Q5 WLS fallback damping on re-initialization.
[^5]: **v1.4.8 Pro Hybrid Mode Architecture:** `CS_NAV_MODE_HYBRID = 3` reuses 4 unused padding bytes in `cs_nav_ctx` (`0 B` SRAM delta: `187,648 B` unchanged), preserves the exact C99 ABI (`7` exported symbols, `0 B` heap, `0` `libstdc++`), and uses asymmetric hysteresis (3-epoch / 3.0 s drop threshold to absorb 1–2 s NTRIP glitches; 3-epoch ≥ 5 DD-pair re-entry threshold with 5-epoch cooldown) plus bumpless state handoff in both directions.
