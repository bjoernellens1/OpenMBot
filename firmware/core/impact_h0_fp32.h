/* Native C99 FP32 H0 Hybrid 6D Impact Estimator kernel for CyberPi ESP32 LX6.
 *
 * Fixed-size, zero-heap, deterministic, fail-closed inference combining:
 *  - Compact 200 ms streaming sensor ring buffer at 200 Hz (40 frames) of
 *    6-axis IMU, encoder/command motion history, and streaming 4-band acoustic
 *    energy features (avoiding 6.25 KiB raw 16 kHz PCM audio buffering).
 *  - Lightweight O(1) dual event trigger (sharp impulsive residual OR sustained
 *    momentum-residual integration, so weak/missing acoustics never veto
 *    sustained external pushes).
 *  - Event-triggered full H0 6D Newton-Euler impulse reconstruction with exact
 *    IMU_XYZ lever-arm compensation (ASSEMBLED mass & 3x3 inertia tensor baked
 *    as const float), exterior CAD surface localization, modality validity
 *    masks, and temperature-calibrated FP32 6-hypothesis softmax.
 *  - Complete ESP32 footprint introspection API (learned params, CAD table,
 *    rigid-body constants, streaming buffer, working scratch, total rodata/RAM).
 *
 * Simulation/disarmed profiling and sensing target only; host CPU timing is
 * NOT an ESP32 LX6 measurement.
 */
#ifndef OPENMBOT_IMPACT_H0_FP32_H
#define OPENMBOT_IMPACT_H0_FP32_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Sampling & rolling ring buffer: 200 ms at 200 Hz */
#define IMPACT_H0_SAMPLE_RATE_HZ         200.0f
#define IMPACT_H0_DT_S                   0.005f
#define IMPACT_H0_RING_LEN               40u
#define IMPACT_H0_ACOUSTIC_BANDS         4u    /* [low, mid, high, broadband_energy] */
#define IMPACT_H0_IMPACT_WINDOW_SAMPLES  4u    /* 20 ms impact window at 200 Hz */

/* Model & surface table dimensions */
#define IMPACT_H0_PHYS_FEAT_DIM          13u
#define IMPACT_H0_SURFACE_FEAT_DIM       7u
#define IMPACT_H0_NUM_HYPOTHESES         6u
#define IMPACT_H0_NUM_EXTERIOR_SECTORS   9u
#define IMPACT_H0_MAX_SURFACE_NODES      128u
#define IMPACT_H0_DEFAULT_SURFACE_COUNT  121u
#define IMPACT_H0_MAX_SLAM_OBSTACLES     32u

/* H0.4 compact temporal residual MLP dimensions (total weights = 1,812 B <= 2 KiB) */
#define IMPACT_H04_TEMPORAL_DIM          14u
#define IMPACT_H04_HIDDEN_DIM            10u
#define IMPACT_H04_SUST_DIM              6u
#define IMPACT_H04_SUST_WINDOW_SAMPLES   20u   /* 100 ms sustained window at 200 Hz */

/* Complete ESP32 footprint budgets (rodata & state RAM, not just learned params) */
#define IMPACT_H0_BUDGET_RODATA_BYTES    16384u
#define IMPACT_H0_BUDGET_STATE_RAM_BYTES 8192u

/* 6-hypothesis classification labels (matching openmbot.impact_6d.HYPOTHESES) */
typedef enum {
    IMPACT_HYP_STATIONARY_OBSTACLE = 0,
    IMPACT_HYP_MOVING_EXTERNAL_OBJECT = 1,
    IMPACT_HYP_SUSTAINED_EXTERNAL_PUSH = 2,
    IMPACT_HYP_GROUND_DISTURBANCE = 3,
    IMPACT_HYP_INTERNAL_DISTURBANCE = 4,
    IMPACT_HYP_UNKNOWN = 5
} impact_h0_hypothesis_t;

/* Downstream SLAM policy action */
typedef enum {
    IMPACT_SLAM_NONE = 0,
    IMPACT_SLAM_INFLATE_UNCERTAINTY = 1,
    IMPACT_SLAM_UPDATE_MAP_AND_UNCERTAINTY = 2
} impact_h0_slam_action_t;

/* Exterior CAD chassis sector IDs (matching openmbot.impact_6d.SECTORS) */
typedef enum {
    IMPACT_SECTOR_FRONT = 0,
    IMPACT_SECTOR_FRONT_LEFT = 1,
    IMPACT_SECTOR_LEFT = 2,
    IMPACT_SECTOR_REAR_LEFT = 3,
    IMPACT_SECTOR_REAR = 4,
    IMPACT_SECTOR_REAR_RIGHT = 5,
    IMPACT_SECTOR_RIGHT = 6,
    IMPACT_SECTOR_FRONT_RIGHT = 7,
    IMPACT_SECTOR_TOP = 8,
    IMPACT_SECTOR_BOTTOM = 9,
    IMPACT_SECTOR_NONE = 255
} impact_h0_sector_t;

/* Virtual-bumper contact height band (height above ground: z_body + wheel_radius_m) */
typedef enum {
    IMPACT_HEIGHT_NONE = 0,
    IMPACT_HEIGHT_LOW = 1,  /* z_ground < 0.035 m (curb / lower chassis) */
    IMPACT_HEIGHT_MID = 2,  /* 0.035 m <= z_ground <= 0.068 m (bumper / sonar / mid chassis) */
    IMPACT_HEIGHT_TOP = 3   /* z_ground > 0.068 m (shield top / CyberPi / overhead strike) */
} impact_h0_height_band_t;

/* Dual event trigger reason */
typedef enum {
    IMPACT_TRIGGER_NONE = 0,
    IMPACT_TRIGGER_IMPULSIVE = 1,
    IMPACT_TRIGGER_SUSTAINED_MOMENTUM = 2,
    IMPACT_TRIGGER_BOTH = 3,
    IMPACT_TRIGGER_INVALID = 255
} impact_h0_trigger_reason_t;

/* Baked const rigid-body inertial & sensor extrinsic parameters (ASSEMBLED + IMU_XYZ) */
typedef struct {
    float mass_kg;
    float com_m[3];
    float imu_xyz_m[3];
    float imu_lever_arm_m[3];
    float mic_xyz_m[3];
    float inertia[3][3];
    float inv_inertia[3][3];
    float wheel_radius_m;
    float body_radius_m;
    float gravity_mps2;
} impact_h0_body_const_t;

extern const impact_h0_body_const_t IMPACT_H0_MBOT2_BODY;

/* Compact exterior CAD surface candidate node (28 bytes in .rodata) */
typedef struct {
    float x;
    float y;
    float z;
    float nx;
    float ny;
    float nz;
    uint8_t sector_id;
    uint8_t pad[3];
} impact_h0_surface_node_t;

extern const impact_h0_surface_node_t IMPACT_H0_DEFAULT_SURFACE_NODES[IMPACT_H0_DEFAULT_SURFACE_COUNT];

/* Learned FP32 H0 calibration weights (468 B) + scalar temperature (4 B) = 472 B */
typedef struct {
    float p_mean[IMPACT_H0_PHYS_FEAT_DIM];
    float p_std[IMPACT_H0_PHYS_FEAT_DIM];
    float w_hyp[IMPACT_H0_NUM_HYPOTHESES][IMPACT_H0_PHYS_FEAT_DIM];
    float b_hyp[IMPACT_H0_NUM_HYPOTHESES];
    float w_surface[IMPACT_H0_SURFACE_FEAT_DIM];
    float temperature; /* Strictly > 0.0f for calibrated softmax probabilities */
} impact_h0_weights_t;

/* Immutable model descriptor (points to const .rodata weights and CAD surface table) */
typedef struct {
    const impact_h0_weights_t *weights;
    const impact_h0_surface_node_t *surface_nodes;
    uint16_t num_surface_nodes;
    uint16_t pad;
} impact_h0_model_t;

/* Learned FP32 H0.4 temporal-residual weights (1,804 B learned + 8 B thresholds = 1,812 B) */
typedef struct {
    impact_h0_weights_t base;                                            /* 472 B */
    float w_sust[IMPACT_H04_SUST_DIM];                                   /*  24 B */
    float b_sust;                                                        /*   4 B */
    float w_rel[4];                                                      /*  16 B: [imu, enc, mic, map] */
    float alpha_unc;                                                     /*   4 B */
    float t_mean[IMPACT_H04_TEMPORAL_DIM];                               /*  56 B */
    float t_std[IMPACT_H04_TEMPORAL_DIM];                                /*  56 B */
    float t_w1[IMPACT_H04_TEMPORAL_DIM][IMPACT_H04_HIDDEN_DIM];          /* 560 B */
    float t_b1[IMPACT_H04_HIDDEN_DIM];                                   /*  40 B */
    float t_w2_hyp[IMPACT_H04_HIDDEN_DIM][IMPACT_H0_NUM_HYPOTHESES];     /* 240 B */
    float t_b2_hyp[IMPACT_H0_NUM_HYPOTHESES];                            /*  24 B */
    float t_w2_surf[IMPACT_H04_HIDDEN_DIM][IMPACT_H0_SURFACE_FEAT_DIM];  /* 280 B */
    float t_b2_surf[IMPACT_H0_SURFACE_FEAT_DIM];                         /*  28 B */
    float contact_threshold;                                             /*   4 B (val-calibrated, default 0.5f) */
    float sust_threshold;                                                /*   4 B (val-calibrated, default 0.5f) */
} impact_h04_weights_t;

/* Immutable H0.4 model descriptor */
typedef struct {
    const impact_h04_weights_t *weights;
    const impact_h0_surface_node_t *surface_nodes;
    uint16_t num_surface_nodes;
    uint16_t pad;
} impact_h04_model_t;

/* Explicit modality validity mask */
typedef struct {
    uint8_t imu_valid;
    uint8_t encoder_valid;
    uint8_t mic_valid;
    uint8_t map_valid;
} impact_h0_modality_mask_t;

/* Single 200 Hz streaming sensor frame (72 bytes; 40 frames = 2,880 B) */
typedef struct {
    float accel_imu[3];                           /* Body-frame IMU specific force (m/s^2, incl. gravity) */
    float gyro[3];                                /* Body-frame angular rate (rad/s) */
    float up[3];                                  /* Body-frame unit up vector (zeros -> default (0,0,1)) */
    float cmd_v_mps;                              /* Commanded linear velocity (m/s) */
    float cmd_w_rads;                             /* Commanded yaw rate (rad/s) */
    float wheel_v_mps;                            /* Encoder-measured linear velocity (m/s) */
    float wheel_w_rads;                           /* Encoder-measured yaw rate (rad/s) */
    float acoustic_bands[IMPACT_H0_ACOUSTIC_BANDS]; /* Streaming 4-band energies [low, mid, high, total] */
    uint8_t imu_valid;
    uint8_t encoder_valid;
    uint8_t mic_valid;
    uint8_t map_valid;
} impact_h0_sample_t;

/* Dual event trigger thresholds */
typedef struct {
    float accel_impulse_thresh_mps2;  /* Sharp linear residual trigger (default 3.2 m/s^2) */
    float gyro_impulse_thresh_rads;   /* Sharp gyro rate trigger (default 1.5 rad/s) */
    float alpha_impulse_thresh_rads2; /* Sharp angular accel residual trigger (default 25.0 rad/s^2) */
    float momentum_int_thresh_ns;     /* Sustained momentum residual integral trigger (default 0.038 N*s) */
    float momentum_decay;             /* Leaky integrator decay per 5 ms tick (default 0.96) */
} impact_h0_trigger_config_t;

/* Optional 2D body-frame SLAM obstacle coordinate (m) */
typedef struct {
    float x;
    float y;
} impact_h0_slam_obstacle_t;

/* Fixed working scratch kept inside state struct (zero heap, minimal FreeRTOS stack) */
typedef struct {
    float a_pred[IMPACT_H0_RING_LEN][3];
    float alpha_pred[IMPACT_H0_RING_LEN][3];
    float a_res[IMPACT_H0_RING_LEN][3];
    float alpha_res[IMPACT_H0_RING_LEN][3];
    float a_mag[IMPACT_H0_RING_LEN];
    float score[IMPACT_H0_RING_LEN];
    float sort_tmp[IMPACT_H0_RING_LEN];
    float surface_logits[IMPACT_H0_MAX_SURFACE_NODES];
} impact_h0_scratch_t;

/* Complete mutable runtime state (streaming ring + trigger integrator + working scratch) */
typedef struct {
    impact_h0_sample_t ring[IMPACT_H0_RING_LEN];
    impact_h0_scratch_t scratch;
    float momentum_res_int[3];
    float prev_gyro[3];
    float last_impulse_res_mps2;
    float last_momentum_int_ns;
    uint16_t head;
    uint16_t filled;
    uint8_t has_prev;
    uint8_t fault;
    uint8_t pad[2];
} impact_h0_state_t;

/* Full H0 / H0.4 event-triggered estimation output (with virtual bumper fields) */
typedef struct {
    float surface_probs[IMPACT_H0_MAX_SURFACE_NODES];
    float sector_probs[IMPACT_H0_NUM_EXTERIOR_SECTORS];
    float contact_point_m[3];
    float contact_normal[3];
    float contact_normal_xy[2]; /* Outward unit normal XY opposing horizontal impulse or along bearing */
    float impulse_6d[6]; /* [Jx, Jy, Jz, Lx, Ly, Lz] */
    float hypothesis_probs[IMPACT_H0_NUM_HYPOTHESES];
    float phys_features[IMPACT_H0_PHYS_FEAT_DIM];
    float surface_entropy_nats;
    float localization_confidence;
    float line_miss_m;
    float energy_ratio_rho;
    float contact_probability;
    uint16_t num_surface_probs;
    uint8_t impact_sector;  /* impact_h0_sector_t */
    uint8_t bumper_zone;    /* impact_h0_sector_t (0..8 or IMPACT_SECTOR_NONE) */
    uint8_t height_band;    /* impact_h0_height_band_t */
    uint8_t top_hypothesis; /* impact_h0_hypothesis_t */
    uint8_t slam_action;    /* impact_h0_slam_action_t */
    bool is_contact;
    bool valid;
} impact_h0_estimate_out_t;

typedef impact_h0_estimate_out_t impact_h0_result_t;

/* Complete ESP32 memory footprint breakdown (every component reported separately) */
typedef struct {
    size_t learned_param_bytes;      /* Learned H0 weights (~468 B) + scalar temperature (4 B) */
    size_t cad_surface_table_bytes;  /* Const exterior CAD surface node table */
    size_t rigid_body_const_bytes;   /* Const ASSEMBLED rigid-body & sensor extrinsic parameters */
    size_t streaming_buffer_bytes;   /* 200 ms @ 200 Hz IMU + encoder/cmd + 4-band streaming acoustic ring */
    size_t working_scratch_bytes;    /* State working scratch + trigger temporaries */
    size_t total_const_rodata_bytes; /* learned_param + cad_surface_table + rigid_body_const */
    size_t total_state_ram_bytes;    /* streaming_buffer + working_scratch == sizeof(impact_h0_state_t) */
} impact_h0_footprint_t;

void impact_h0_reset(impact_h0_state_t *state);
void impact_h0_default_model(impact_h0_model_t *out_model);
const impact_h0_weights_t *impact_h0_default_weights(void);
const impact_h0_surface_node_t *impact_h0_default_surface_nodes(uint16_t *out_count);
void impact_h0_default_trigger_config(impact_h0_trigger_config_t *out_cfg);

/* Lightweight O(1) streaming push + dual event trigger.
 * Fires on EITHER a sharp impulsive residual OR sustained momentum-residual
 * integration. Weak or missing acoustics NEVER veto the trigger.
 * Returns false and sets fault/IMPACT_TRIGGER_INVALID on NaN/Inf inputs.
 */
bool impact_h0_check_trigger(
    impact_h0_state_t *state,
    const impact_h0_sample_t *sample,
    const impact_h0_trigger_config_t *cfg,
    impact_h0_trigger_reason_t *out_reason
);

/* Full event-triggered H0 6D impact localization & calibrated classification.
 * Strictly fail-closed: zeros *out, sets valid=false and slam_action=IMPACT_SLAM_NONE
 * on any NaN/Inf input, invalid weights (including temperature <= 0), or bad state.
 */
bool impact_h0_estimate(
    impact_h0_state_t *state,
    const impact_h0_model_t *model,
    const impact_h0_modality_mask_t *modality_override,
    const impact_h0_slam_obstacle_t *slam_obstacles_xy,
    uint16_t num_slam_obstacles,
    impact_h0_estimate_out_t *out
);

/* Report complete ESP32 memory footprint across all rodata and RAM components. */
bool impact_h0_get_footprint(
    const impact_h0_model_t *model,
    impact_h0_footprint_t *out_fp
);

/* Full event-triggered H0.4 bounded temporal-residual 6D impact & virtual-bumper estimator.
 * Strictly fail-closed on NaN/Inf inputs, invalid weights, or faulted state.
 */
bool impact_h04_estimate(
    impact_h0_state_t *state,
    const impact_h04_model_t *model,
    const float (*slam_obstacles_body)[2],
    size_t num_slam_obstacles,
    impact_h0_result_t *out
);

/* Extended H0.4 entry point with optional modality reliability override. */
bool impact_h04_estimate_ex(
    impact_h0_state_t *state,
    const impact_h04_model_t *model,
    const impact_h0_modality_mask_t *modality_override,
    const float (*slam_obstacles_body)[2],
    size_t num_slam_obstacles,
    impact_h0_result_t *out
);

/* Report complete ESP32 memory footprint for H0.4 (Flash RODATA <= 16 KiB, state RAM <= 8 KiB). */
bool impact_h04_get_footprint(
    const impact_h04_model_t *model,
    impact_h0_footprint_t *out_fp
);

#ifdef __cplusplus
}
#endif

#endif /* OPENMBOT_IMPACT_H0_FP32_H */
