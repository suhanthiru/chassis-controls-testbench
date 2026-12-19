#ifndef CHASSIS_H
#define CHASSIS_H

#include <stdbool.h>
#include <stdint.h>

enum { CC_WHEELS = 4, CC_ALL_WHEELS = 15 };
enum { CC_PASSTHROUGH, CC_SLIP, CC_COORDINATED };
enum { CC_WAITING, CC_ACTIVE, CC_DEGRADED };
enum { CC_MISSING = 1, CC_AGE = 2, CC_ORDER = 4, CC_VALUE = 8 };

/* Wheels are front left, front right, rear left, rear right. */
typedef struct {
    double sample_period_s;
    double radius_m;
    double track_m;
    double front_axle_m;
    double rear_axle_m;
    double slip_speed_floor_mps;
    double max_wheel_torque_nm;
    double torque_slew_nmps;
    double slip_target;
    double slip_p_nm;
    double slip_i_nmps;
    double yaw_gain_nm_per_radps;
    double yaw_moment_limit_nm;
    double reference_mu;
    double understeer_factor_s2_m2;
    double max_age_s;
    uint32_t recovery_frames;
} CCConfig;

typedef struct {
    double captured_s;
    double vx_mps;
    double vy_mps;
    double yaw_radps;
    double steer_rad;
    double demand_nm;
    double wheel_radps[CC_WHEELS];
    uint32_t sequence;
    uint32_t wheel_valid_mask;
} CCFrame;

typedef struct {
    double torque_nm[CC_WHEELS];
    double slip[CC_WHEELS];
    double yaw_reference_radps;
    uint32_t health;
    uint32_t reject_flags;
} CCOutput;

typedef struct {
    CCConfig calibration;
    double integral[CC_WHEELS];
    double prior_torque_nm[CC_WHEELS];
    double last_sample_s;
    uint32_t last_sequence;
    uint32_t healthy_frames;
    uint32_t has_sample;
    uint32_t health;
    int strategy;
    int last_demand_direction;
} CCController;

bool cc_init(CCController *controller, const CCConfig *calibration, int strategy);
double cc_longitudinal_slip(double wheel_mps, double local_mps, double floor_mps);
double cc_yaw_reference(const CCConfig *calibration, double vx_mps, double steer_rad);
void cc_step(CCController *controller, const CCFrame *frame, double now_s, CCOutput *output);

#endif
