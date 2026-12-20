// Producer side of the opt-in SLAM test release (docs/SLAM.md, "Firmware test release"). Portable C11 (host tests compile it unchanged).
//
// One true producer (the estimator task tick) calls slam_feed_pose() with every fused 6D pose and slam_feed_sonar() with every sonar sample;
// neither takes a lock, allocates, logs or blocks. A sonar sample is stamped with its own device-clock time and paired with the linear
// interpolation of the two fused poses that bracket it (gap <= SLAM_FEED_BRACKET_US, else rejected and counted). Records go into a
// single-producer / single-consumer ring (release/acquire publication, DROP-NEW when full, counted), so the producer never rewrites a record
// the worker may be reading. The single consumer is the SLAM worker (slam_svc.c), which owns all SLAM state.
//
// Control (enable, disable, reset, sweep begin/end) comes from the MAVLink command task through slam_ctl_request(); the producer turns it
// into ordered ring records, so sweep markers stay in sequence with the samples and nothing but the producer writes the ring.
#ifndef SLAM_FEED_H
#define SLAM_FEED_H

#include <stdint.h>

#define SLAM_FEED_RING 128                 // power of two
#define SLAM_FEED_RESERVE 8                // ring slots only control records may use
#define SLAM_FEED_BRACKET_US 150000        // largest pose gap a sonar sample may be interpolated across
#define SLAM_FEED_SESSION_GAP_US 2000000   // no pose for this long (or time going backwards): new session, new map generation

#ifndef SLAM_IMPACT_ENUM_DEFINED
#define SLAM_IMPACT_ENUM_DEFINED
enum {
    SLAM_IMPACT_NONE = 0,
    SLAM_IMPACT_INFLATE_ONLY = 1,  // external strike / sustained push: inflate pose covariance + sweep; NEVER add obstacle
    SLAM_IMPACT_ADD_OBSTACLE = 2   // static obstacle hit: mild covariance inflate + deduplicated tactile obstacle
};
#endif

typedef enum { SLAM_FREC_SONAR = 0, SLAM_FREC_BEGIN, SLAM_FREC_END, SLAM_FREC_RESET, SLAM_FREC_IMPACT } slam_feed_type_t;
typedef struct {
    uint64_t t_us;                         // device clock of the sonar/impact sample
    float x, y, z, q[4], range_m;          // SONAR: pose + range_m; IMPACT: contact_xyz_m, q[0..1]=normal_xy, range_m=confidence
    uint16_t gen;                          // map generation (SLAM_FREC_RESET)
    uint8_t type;
    uint8_t impact_action, bumper_zone, height_band;  // SLAM_FREC_IMPACT payload
} slam_feed_rec_t;

enum { SLAM_ACT_ENABLE = 1, SLAM_ACT_DISABLE = 2, SLAM_ACT_RESET = 3, SLAM_ACT_SWEEP_BEGIN = 4, SLAM_ACT_SWEEP_END = 5 };
// slam_ctl_request() results (they travel in COMMAND_ACK.result_param2; 0, 2 and 20 are ACCEPTED, 2 is DENIED).
enum { SLAM_CTL_OK = 0, SLAM_CTL_BAD_PARAMS = 2, SLAM_CTL_BUSY = 3, SLAM_CTL_NOT_ENABLED = 17, SLAM_CTL_GENERATION = 19, SLAM_CTL_DUPLICATE = 20 };

// ---- command side (one task) ----
int slam_ctl_request(int action, unsigned generation_guard);     // returns an SLAM_CTL_* code; only queues, nothing is applied yet
int slam_ctl_enabled(void);
uint16_t slam_ctl_generation(void);                              // requested map generation, never 0

// ---- producer side (the estimator tick; wait-free) ----
void slam_feed_init(void);                                       // boot only, before any other call; disabled
void slam_feed_pose(int64_t t_us, float x, float y, float z, const float q[4]);
void slam_feed_sonar(int64_t t_us, float range_m);
void slam_feed_impact(int64_t t_us, uint8_t impact_action, uint8_t bumper_zone, uint8_t height_band,
                      float confidence, const float contact_xyz_m[3], const float normal_xy[2]);

// ---- consumer side (the SLAM worker) ----
int slam_feed_pop(slam_feed_rec_t *out);                         // 1 = record returned
uint32_t slam_feed_drops(void);                                  // records dropped because the ring was full
uint32_t slam_feed_bracket_rejects(void);                        // sonar samples without a bracketing pose
uint32_t slam_feed_session_resets(void);                         // automatic generation bumps (pose gap, time going backwards)
uint32_t slam_feed_pending(void);                                // records waiting in the ring

#endif
