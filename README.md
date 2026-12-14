# CoreScalar Nav SDK (v1.4.7)

**Deterministic, Zero-Heap, Embedded-Ready Multi-GNSS Positioning Engine (WLS / PPP / RTK)**

CoreScalar Nav is a pure C99 ABI high-precision GNSS positioning engine engineered for autonomous vehicles, drones, robotics, smartphone APs, and cost-sensitive MCU-based embedded devices. With zero dynamic memory allocation (`0 B` heap) and zero C++ runtime (`libstdc++`) dependency, it deterministically executes four relativistic corrections, a Joseph-form EKF, IGG-III outlier rejection, Partial Ambiguity Resolution (PAR), and a post-fit residual false-fix guard inside a single caller-supplied static workspace.

> **Public Repository vs. Encrypted Evaluation Package:**
> This public repository provides **sanitized epoch-by-epoch benchmark JSON logs, 300 DPI verification charts, the public C99 ABI header (`include/cs_nav.h`), and GNSS data adapters**. Source code is never distributed, and prebuilt binaries are not hosted publicly. Upon enterprise or institutional inquiry, a **per-organization AES-256 encrypted evaluation package** (stripped single-tier/platform binary, unique serial number, SHA-256 checksum, and unlock guide) is issued individually.

---

## 1. Product Lineup: Pro / L1-Lite (50.6 KB) / Custom < 20 KB

Built from a unified core architecture with dual-frequency computation paths physically excluded at compile time for single-frequency builds, CoreScalar Nav spans high-precision multi-frequency SoCs down to ultra-constrained MCUs.

| Specification | **CoreScalar Pro** (`libcs_nav_pro`) | **CoreScalar L1-Lite** (`libcs_nav_l1`) | **Custom Ultra-Lite (< 20 KB)** |
| :--- | :--- | :--- | :--- |
| **Availability** | Encrypted Eval Package (On Request) | Encrypted Eval Package (On Request) | **Custom Build — Contact Us** |
| **Target Hardware** | Autonomous SoCs, drone FCs, smartphone APs, high-end MCUs | Low-cost ARM Cortex-M4/M33 (128–256 KB SRAM), $2–$4 GNSS chips | Ultra-low-cost IoT trackers, deeply constrained MCUs |
| **Frequencies** | **Multi-Freq (L1 + L2/L5 IF)** + L1 Fallback | **L1 / E1 / B1 / G1 Single-Freq Only** (dual-freq compiled out) | L1 Single-Freq Standalone |
| **Static Workspace (SRAM)** | **183.2 KB** (187,648 B) | **50.6 KB** (51,840 B, fits < 64 KB budget) | **< 20 KB** (tailored to target MCU SRAM budget) |
| **Dynamic Heap / Stack** | 0 B Heap / < 4 KB Stack | 0 B Heap / < 4 KB Stack | 0 B Heap / minimal stack |
| **Max Sats / State / Block** | 32 sats / 72 states / 32 DD block | 20 sats (up to 64-sat input → **auto Top-20 selector**) / 36 states / 16 DD block | Configured per chipset profile |
| **Positioning Modes** | WLS, Dual-Freq PPP, Dual-Freq RTK + PAR | WLS, L1 Klobuchar PPP (Code+Phase / Code-Only), L1 RTK + PAR | Standalone WLS / PPP (non-RTK) |
| **C99 Exported Symbols** | 7 symbols (`cs_nav.h`, no `libstdc++`) | 7 symbols (identical ABI, auto-clamps `max_sats`) | Same C99 ABI |
| **License Tier Code** | `TIER_PRO` (`0x02`) | `TIER_L1_LITE` (`0x01`) | Custom (`0x03`) |

> **Need an engine under 20 KB SRAM?** For ultra-low-cost IoT trackers or custom silicon with strict memory ceilings below 20 KB, please contact us with your target MCU, available SRAM, and required positioning mode (WLS / Code-PPP / Carrier-PPP).

---

## 2. Transparent Benchmark Policy (Sanitized JSON & Charts)

Aggregate RMS or P50 averages alone can hide false fixes, outage re-convergence lag, and worst-case execution time (WCET) spikes. This repository publishes **sanitized epoch-by-epoch JSON logs (`docs/benchmarks/*.json`)** and **300 DPI comparison charts (`docs/charts/*.png`)** so external engineers can inspect fault windows and latency distributions directly.

- **Dual-Tier Urban Drive Replay (`docs/benchmarks/urban_drive_pro_vs_l1_lite.json`):** Verified v1.4.7 binary audit and epoch-by-epoch Pro (183.2 KB) vs. L1-Lite (50.6 KB) results on `demo/adapters/sample_urban_drive.csv` (120 epochs: NLOS @ep40, 15-cycle slip @ep60, braking & stop/ZUPT @ep85–119).
- **Urban Canyon Ablation & WCET (`docs/benchmarks/urban_canyon_pro_ablation.json`):** Epoch-by-epoch CoreScalar Pro ablation audit (Full vs. w/o IGG-III, w/o PAR, w/o NHC/ZUPT, w/o Shapiro/J2) and WCET latency percentiles.
- **L1-Lite 50.6 KB Low-Cost Chip & 28-Sat Stress (`docs/benchmarks/l1_lite_50kb_stress_summary.json`):** Urban outage, NLOS, $2–$4 entry-level chip noise (3× code inflation), and 28-satellite reverse-ordered NLOS stress results. *(Real-world PPC-Dataset 6-track comparisons matched to your target chipset profile are provided during PoC.)*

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

---

## Real-World Urban Drive Benchmark (PPC-Dataset, 6 Tracks / 11,732 Epochs)

To verify real-world urban canyon performance beyond synthetic replays, CoreScalar Nav was evaluated across all six multi-constellation (`GPS + Galileo + BeiDou + QZSS`, 1 Hz) urban drive tracks of the public **PPC-Dataset (Tokyo `run1–3`, Nagoya `run1–3`)** against **RTKLIB demo5 b34** configured as a strictly causal forward filter (10° elevation mask).[^1]

### Representative Track Chart (`tokyo/run3` — 3,061 Epochs)

![PPC-Dataset tokyo/run3 Horizontal Error & CDF](docs/charts/ppc_real_drive/ppc_tokyo_run3_comparison.jpg)

### 6-Track RTK Summary (CoreScalar Pro Core vs. RTKLIB demo5 b34)

| Track | Epochs | Horiz P50 (CS / RTKLIB) | Horiz RMS (CS / RTKLIB) | Fix Rate (CS / RTKLIB) | False Fix >50 cm (CS / RTKLIB)[^2] | Wall-Time Speedup | Peak RSS Reduction |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **nagoya/run1** | 1,520 | **0.20 m** / 1.90 m | **4.30 m** / 8.48 m | **35.4%** / 14.3% | **0** / 15 | **4.2×** (1.58 s / 6.57 s) | **15.5×** (2.50 / 38.79 MB) |
| **nagoya/run2** | 1,891 | **0.51 m** / 6.76 m | **4.84 m** / 13.23 m | **24.1%** / 12.9% | **0** / 10 | **6.6×** (1.28 s / 8.42 s) | **17.6×** (2.62 / 46.27 MB) |
| **nagoya/run3** | 1,041 | **0.77 m** / 3.45 m | **3.37 m** / 4.58 m | **11.2%** / 1.2% | **0** / 6 | **8.6×** (0.49 s / 4.22 s) | **10.4×** (2.62 / 27.25 MB) |
| **tokyo/run1** | 2,388 | **0.48 m** / 2.72 m | **4.39 m** / 7.02 m | **29.7%** / 7.0% | **0** / 37 | **5.3×** (1.81 s / 9.63 s) | **23.2×** (2.50 / 58.09 MB) |
| **tokyo/run2** | 1,831 | **0.03 m** / 1.96 m | **2.34 m** / 4.69 m | **52.4%** / 4.9% | **0** / 13 | **5.5×** (2.18 s / 12.00 s) | **21.6×** (2.50 / 54.07 MB) |
| **tokyo/run3** | 3,061 | **0.02 m** / 1.52 m | **2.31 m** / 5.19 m | **53.2%** / 15.8% | **0** / 8 | **4.7×** (4.16 s / 19.60 s) | **31.4×** (2.62 / 82.54 MB) |
| **6-Track Mean / Total** | **11,732** | **0.33 m** / 3.05 m (**9.1×**) | **3.59 m** / 7.20 m (**2.0×**) | **34.3%** / 9.3% (**3.7×**) | **0** / 89 | **5.25×** (11.50 s / 60.43 s) | **20.0×** (2.56 / 51.17 MB) |

* **Memory & Determinism:** Across all 11,732 epochs, CoreScalar operated inside a fixed **182.7 KB (`187,072 B`) static workspace** with **`0 B` dynamic heap allocation**, achieving **20.0× lower Peak RSS** (`2.56 MB` vs. `51.17 MB`) and **5.25× faster total runtime** (`11.50 s` vs. `60.43 s`) than RTKLIB.
* **Standalone PPP Mode Note:** In causal forward PPP mode across the 6 tracks, CoreScalar achieved **99.4% mean availability** (vs. RTKLIB `80.2%`) and **1.79 m mean horizontal P50** (vs. RTKLIB `3.11 m`) at **10.0× faster total wall time** (`3.09 s` vs. `31.01 s`).[^3]

### Per-Track Verification Assets

| Track | Sanitized Epoch-by-Epoch JSON | Comparison Chart (Time-Series & CDF) |
| :--- | :--- | :--- |
| `nagoya/run1` | [`benchmarks/ppc_real_drive/ppc_nagoya_run1.json`](docs/benchmarks/ppc_real_drive/ppc_nagoya_run1.json) | [`charts/ppc_real_drive/ppc_nagoya_run1_comparison.jpg`](docs/charts/ppc_real_drive/ppc_nagoya_run1_comparison.jpg) |
| `nagoya/run2` | [`benchmarks/ppc_real_drive/ppc_nagoya_run2.json`](docs/benchmarks/ppc_real_drive/ppc_nagoya_run2.json) | [`charts/ppc_real_drive/ppc_nagoya_run2_comparison.jpg`](docs/charts/ppc_real_drive/ppc_nagoya_run2_comparison.jpg) |
| `nagoya/run3` | [`benchmarks/ppc_real_drive/ppc_nagoya_run3.json`](docs/benchmarks/ppc_real_drive/ppc_nagoya_run3.json) | [`charts/ppc_real_drive/ppc_nagoya_run3_comparison.jpg`](docs/charts/ppc_real_drive/ppc_nagoya_run3_comparison.jpg) |
| `tokyo/run1` | [`benchmarks/ppc_real_drive/ppc_tokyo_run1.json`](docs/benchmarks/ppc_real_drive/ppc_tokyo_run1.json) | [`charts/ppc_real_drive/ppc_tokyo_run1_comparison.jpg`](docs/charts/ppc_real_drive/ppc_tokyo_run1_comparison.jpg) |
| `tokyo/run2` | [`benchmarks/ppc_real_drive/ppc_tokyo_run2.json`](docs/benchmarks/ppc_real_drive/ppc_tokyo_run2.json) | [`charts/ppc_real_drive/ppc_tokyo_run2_comparison.jpg`](docs/charts/ppc_real_drive/ppc_tokyo_run2_comparison.jpg) |
| `tokyo/run3` | [`benchmarks/ppc_real_drive/ppc_tokyo_run3.json`](docs/benchmarks/ppc_real_drive/ppc_tokyo_run3.json) | [`charts/ppc_real_drive/ppc_tokyo_run3_comparison.jpg`](docs/charts/ppc_real_drive/ppc_tokyo_run3_comparison.jpg) |
| **6-Track Summary** | [`benchmarks/ppc_real_drive/ppc_6track_summary.json`](docs/benchmarks/ppc_real_drive/ppc_6track_summary.json) | — |

---
---

## 4. Public C99 API (`include/cs_nav.h`)

Only 7 symbols are exported (`libstdc++` not linked, `0` heap symbols). The caller allocates and supplies the 64-byte aligned static workspace buffer directly, ensuring deterministic memory usage across RTOS and bare-metal targets.

```c
// 1. Load default configuration and query exact static workspace size
cs_nav_config_t cfg;
cs_nav_default_config(CS_NAV_MODE_GROUND_RTK, &cfg);
size_t ws_bytes = cs_nav_workspace_size(&cfg); // Pro: 187,648 B | L1-Lite: 51,840 B

// 2. Initialize with a 64-byte aligned static buffer and issued license blob (0 B Heap)
alignas(64) static uint8_t workspace[51840];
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

Send an email to **`contact@corescalar.com`** with:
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
│   ├── benchmarks/
│   │   ├── urban_drive_pro_vs_l1_lite.json             # Verified v1.4.7 Pro vs L1-Lite (50.6 KB) epoch logs
│   │   ├── urban_canyon_pro_ablation.json              # Sanitized Pro urban canyon ablation & WCET logs
│   │   └── l1_lite_50kb_stress_summary.json            # L1-Lite 50.6 KB chip noise & 28-sat stress matrix
│   └── charts/
│       ├── fig1_pro_urban_canyon_error_and_cdf.png     # 120s urban canyon trajectory & CDF (300 DPI)
│       ├── fig2_pro_ablation_and_wcet.png              # Feature ablation & zero-alloc WCET latency (300 DPI)
│       └── fig3_pro_vs_l1_lite_50kb_comparison.png     # Pro (183.2 KB) vs L1-Lite (50.6 KB) comparison (300 DPI)
└── README.md
```

---

## 7. License & Terms

Evaluation binaries and headers are provided strictly for internal technical evaluation (PoC) under the assigned Serial Number. Redistribution, reverse engineering, decompilation, or commercial deployment without a commercial license agreement is prohibited.

[^1]: **Engine Version Alignment:** The real-world PPC-Dataset logs and charts in this package were captured using the CoreScalar Pro core (`CoreScalar_Nav_v1.4.6`, `187,072 B` static workspace, `0 B` dynamic heap). v1.4.7 preserves the same Pro positioning core while introducing the dual-tier build architecture (Pro + 50.6 KB L1-Lite).
[^2]: **False Fix Threshold (`>50 cm`) & Nagoya Fixed Offset:** Safety-critical false fixes are evaluated at `>50 cm` horizontal error, where CoreScalar recorded **0 false fixes across all 11,732 epochs** (vs. **89** for RTKLIB). In Tokyo (`run1–3`), CoreScalar fixed-solution horizontal P50 is `0.85–1.16 cm` (P95 `2.55–5.18 cm`). In Nagoya (`run1–3`), fixed solutions exhibit a `9.88–15.69 cm` P50 floor (also seen in RTKLIB `nagoya/run1` at `10.92 cm` P50) due to the dataset's base-station/antenna reference offset rather than integer-ambiguity divergence; hence `false_fix_gt10cm` in Nagoya reflects that offset while `false_fix_gt50cm` remains `0` on every track.
[^3]: **PPP Continuity vs. Tail Spikes:** Because CoreScalar PPP maintains near-continuous positioning (`98.2–100.0%` availability vs. RTKLIB's `71.1–94.4%`), it continues outputting estimates through deep urban-canyon outage/multipath windows where RTKLIB drops epochs; as a result, individual high-multipath tracks (e.g., `tokyo/run3`) can show higher PPP RMS despite significantly better median accuracy (`1.14 m` vs. `2.28 m` P50) and continuity.
