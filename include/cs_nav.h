/* include/cs_nav.h
 * CoreScalar On-Board Real-Time Positioning Engine - Public C99 ABI
 * Zero dynamic allocation | Opaque workspace | IEEE-754 FP64
 */
#ifndef CS_NAV_H
#define CS_NAV_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CS_NAV_ABI_MAJOR 1u
#define CS_NAV_ABI_MINOR 4u
#define CS_NAV_ABI_PATCH 2u
#define CS_NAV_ABI_VERSION \
    ((CS_NAV_ABI_MAJOR << 16) | (CS_NAV_ABI_MINOR << 8) | CS_NAV_ABI_PATCH)

#define CS_NAV_WORKSPACE_ALIGN 64u
#define CS_NAV_MAX_SATS_STD    32u

#if defined(_WIN32) || defined(__CYGWIN__)
  #if defined(CS_NAV_BUILD_DLL)
    #define CS_NAV_API __declspec(dllexport)
  #elif defined(CS_NAV_USE_DLL)
    #define CS_NAV_API __declspec(dllimport)
  #else
    #define CS_NAV_API
  #endif
#elif defined(__GNUC__) || defined(__clang__)
  #if defined(CS_NAV_BUILD_SHARED)
    #define CS_NAV_API __attribute__((visibility("default")))
  #else
    #define CS_NAV_API
  #endif
#else
  #define CS_NAV_API
#endif

typedef enum cs_nav_status {
    CS_NAV_OK                   =  0,
    CS_NAV_ERR_NULL_PTR         = -1,
    CS_NAV_ERR_INVALID_ARG      = -2,
    CS_NAV_ERR_ALIGN            = -3,
    CS_NAV_ERR_WORKSPACE_SMALL  = -4,
    CS_NAV_ERR_NOT_INITIALIZED  = -5,
    CS_NAV_ERR_INSUFFICIENT_SAT = -6,
    CS_NAV_ERR_NUMERICAL        = -7,
    CS_NAV_ERR_LICENSE_INVALID  = -100,
    CS_NAV_ERR_LICENSE_EXPIRED  = -101
} cs_nav_status_t;

typedef enum cs_nav_mode {
    CS_NAV_MODE_WLS_ONLY   = 0,  /* Single-epoch relativistic WLS */
    CS_NAV_MODE_GROUND_PPP = 1,  /* Dual-freq IF PPP EKF (13 + m states) */
    CS_NAV_MODE_GROUND_RTK = 2,  /* Short-baseline DD RTK EKF + LAMBDA */
    CS_NAV_MODE_HYBRID     = 3   /* Pro-only: Seamless RTK <-> PPP auto-handoff */
} cs_nav_mode_t;

typedef enum cs_nav_rel_mode {
    CS_NAV_REL_NATIVE        = 0, /* Uncalibrated 3D Euclidean algebraic */
    CS_NAV_REL_CALIBRATED_4D = 1  /* 4D-isomorphic exact calibration */
} cs_nav_rel_mode_t;

typedef enum cs_nav_constellation {
    CS_NAV_SYS_GPS     = 0,
    CS_NAV_SYS_GALILEO = 1,
    CS_NAV_SYS_BEIDOU  = 2,
    CS_NAV_SYS_GLONASS = 3,
    CS_NAV_SYS_QZSS    = 4
} cs_nav_constellation_t;

typedef enum cs_nav_fix_status {
    CS_NAV_FIX_NONE      = 0,
    CS_NAV_FIX_SPP_WLS   = 1,
    CS_NAV_FIX_PPP_FLOAT = 2,
    CS_NAV_FIX_RTK_FLOAT = 3,
    CS_NAV_FIX_RTK_FIXED = 4
} cs_nav_fix_status_t;

#define CS_NAV_OBS_P1        (1u << 0)
#define CS_NAV_OBS_P2        (1u << 1)
#define CS_NAV_OBS_L1        (1u << 2)
#define CS_NAV_OBS_L2        (1u << 3)
#define CS_NAV_OBS_DOPPLER1  (1u << 4)
#define CS_NAV_OBS_BASE_DD   (1u << 5)
#define CS_NAV_OBS_SLIP_HINT (1u << 6)

#define CS_NAV_FEAT_SHAPIRO  (1u << 0)
#define CS_NAV_FEAT_J2_CLK   (1u << 1)
#define CS_NAV_FEAT_IGG3     (1u << 2)
#define CS_NAV_FEAT_NHC      (1u << 3)
#define CS_NAV_FEAT_ZUPT     (1u << 4)
#define CS_NAV_FEAT_PAR      (1u << 5) /* Partial AR + Post-Fit False-Fix Guard */
#define CS_NAV_FEAT_DEFAULT  (0x3Fu)

typedef struct cs_nav_ctx cs_nav_ctx_t;

typedef struct cs_nav_license_blob {
    const uint8_t *data;
    size_t         size;
    uint64_t       device_id;
} cs_nav_license_blob_t;

typedef struct cs_nav_config {
    uint32_t          abi_version;
    cs_nav_mode_t     mode;
    cs_nav_rel_mode_t rel_mode;
    uint32_t          max_sats;
    uint32_t          feature_flags;

    double            sigma_acc_horiz;
    double            sigma_acc_vert;
    double            osc_sf;
    double            osc_sg;
    double            tropo_rw_psd;

    double            elev_mask_rad;
    double            igg3_k0;
    double            igg3_k1;
    double            rtk_ratio_min;
} cs_nav_config_t;

typedef struct cs_nav_sat_obs {
    uint8_t  sys;
    uint8_t  prn;
    uint16_t valid_mask;
    uint32_t reserved;

    double   f1_hz;
    double   f2_hz;

    double   sat_pos_ecef[3];
    double   sat_vel_ecef[3];
    double   sat_clk_bias;
    double   sat_clk_drift;

    double   p1_m;
    double   p2_m;
    double   l1_cycles;
    double   l2_cycles;
    double   doppler1_hz;
    double   cn0_dbhz;

    double   base_p1_m;
    double   base_p2_m;
    double   base_l1_cycles;
    double   base_l2_cycles;
} cs_nav_sat_obs_t;

typedef struct cs_nav_epoch_input {
    double                  gps_time_s;
    uint32_t                num_sats;
    uint32_t                base_pos_valid;
    double                  base_pos_ecef[3];
    const cs_nav_sat_obs_t *sats;
} cs_nav_epoch_input_t;

typedef struct cs_nav_solution {
    double              gps_time_s;
    cs_nav_fix_status_t fix_status;
    uint32_t            sats_used;
    uint32_t            sats_rejected_igg3;
    uint32_t            cycle_slip_count;

    double              pos_ecef[3];
    double              vel_ecef[3];
    double              llh[3];
    double              std_enu[3];
    double              clk_bias_m;
    double              clk_drift_mps;
    double              zwd_m;

    double              pdop;
    double              rtk_ratio;
    double              rms_code_m;
    double              rms_phase_m;
    uint32_t            nhc_active;
    uint32_t            zupt_active;
} cs_nav_solution_t;

typedef struct cs_nav_diagnostics {
    size_t   workspace_bytes_used;
    uint64_t total_epochs;
    uint64_t heap_alloc_bytes;
    double   last_rel_clk_max_ns;
    double   last_shapiro_max_mm;
    double   last_j2_max_mm;
} cs_nav_diagnostics_t;

CS_NAV_API uint32_t cs_nav_get_abi_version(void);

CS_NAV_API cs_nav_status_t cs_nav_default_config(
    cs_nav_mode_t    mode,
    cs_nav_config_t *out_cfg
);

CS_NAV_API size_t cs_nav_workspace_size(
    const cs_nav_config_t *cfg
);

CS_NAV_API cs_nav_status_t cs_nav_init(
    void                        *workspace_mem,
    size_t                       workspace_bytes,
    const cs_nav_config_t       *cfg,
    const cs_nav_license_blob_t *license_opt,
    cs_nav_ctx_t               **out_ctx
);

CS_NAV_API cs_nav_status_t cs_nav_reset(
    cs_nav_ctx_t *ctx
);

CS_NAV_API cs_nav_status_t cs_nav_step_epoch(
    cs_nav_ctx_t               *ctx,
    const cs_nav_epoch_input_t *input,
    cs_nav_solution_t          *out_sol
);

CS_NAV_API cs_nav_status_t cs_nav_get_diagnostics(
    const cs_nav_ctx_t   *ctx,
    cs_nav_diagnostics_t *out_diag
);

#ifdef __cplusplus
}
#endif

#endif /* CS_NAV_H */
