#ifndef CHASSIS_FIXTURE_H
#define CHASSIS_FIXTURE_H

#include "chassis.h"

static CCConfig fixture_config(void) {
    return (CCConfig){
        .sample_period_s = 0.01, .radius_m = 0.327, .track_m = 1.6,
        .front_axle_m = 1.26, .rear_axle_m = 1.54, .slip_speed_floor_mps = 2.0,
        .max_wheel_torque_nm = 1250.0, .torque_slew_nmps = 9500.0,
        .slip_target = 0.095, .slip_p_nm = 2800.0, .slip_i_nmps = 7000.0,
        .yaw_gain_nm_per_radps = 2600.0, .yaw_moment_limit_nm = 850.0,
        .reference_mu = 0.68, .understeer_factor_s2_m2 = 0.0025,
        .max_age_s = 0.035, .recovery_frames = 5,
    };
}

#endif
