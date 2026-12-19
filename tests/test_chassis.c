#include "chassis.h"
#include "fixture.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static CCFrame frame_at(uint32_t sequence, double time_s) {
    const double wheel = 10.0 / 0.327;
    return (CCFrame){
        .captured_s = time_s, .vx_mps = 10.0, .demand_nm = 1400.0,
        .wheel_radps = {wheel, wheel, wheel, wheel},
        .sequence = sequence, .wheel_valid_mask = CC_ALL_WHEELS,
    };
}

static void assert_zero(const CCOutput *out) {
    for (int wheel = 0; wheel < CC_WHEELS; wheel++) {
        assert(out->torque_nm[wheel] == 0.0);
    }
}

static void test_calibration_and_slip(void) {
    CCController state;
    CCConfig config = fixture_config();
    assert(cc_init(&state, &config, CC_COORDINATED));
    config.slip_speed_floor_mps = NAN;
    assert(!cc_init(&state, &config, CC_COORDINATED));
    config = fixture_config();
    config.recovery_frames = 0;
    assert(!cc_init(&state, &config, CC_SLIP));
    assert(cc_longitudinal_slip(0.0, 0.0, 2.0) == 0.0);
    assert(fabs(cc_longitudinal_slip(0.1, 0.0, 2.0) - 0.05) < 1e-12);
    assert(fabs(cc_longitudinal_slip(12.0, 8.0, 2.0) - 1.0 / 3.0) < 1e-12);
    assert(fabs(cc_longitudinal_slip(2.0, 8.0, 2.0) + 0.75) < 1e-12);
}

static void test_invalid_observations_and_recovery(void) {
    CCController state;
    CCConfig config = fixture_config();
    CCOutput out;
    assert(cc_init(&state, &config, CC_COORDINATED));
    for (uint32_t i = 0; i < 5; i++) {
        const double now = 0.01 * (double)i;
        const CCFrame frame = frame_at(i, now);
        cc_step(&state, &frame, now, &out);
        if (i < 4) {
            assert(out.health == CC_WAITING);
            assert_zero(&out);
        }
    }
    assert(out.health == CC_ACTIVE);
    assert(out.torque_nm[0] > 0.0);

    CCFrame frame = frame_at(5, 0.049);
    frame.wheel_valid_mask &= ~UINT32_C(1);
    cc_step(&state, &frame, 0.05, &out);
    assert(out.health == CC_DEGRADED && out.reject_flags == CC_MISSING);
    assert_zero(&out);
    for (uint32_t i = 6; i < 11; i++) {
        const double now = 0.01 * (double)i;
        frame = frame_at(i, now);
        cc_step(&state, &frame, now, &out);
        if (i < 10) {
            assert(out.health == CC_DEGRADED);
            assert_zero(&out);
        }
    }
    assert(out.health == CC_ACTIVE);
    assert(out.torque_nm[0] <= config.torque_slew_nmps * config.sample_period_s);

    frame = frame_at(11, 0.075);
    cc_step(&state, &frame, 0.12, &out);
    assert((out.reject_flags & CC_AGE) != 0);
    assert_zero(&out);
    frame = frame_at(12, 0.14);
    cc_step(&state, &frame, 0.13, &out);
    assert((out.reject_flags & CC_AGE) != 0);
    frame = frame_at(13, 0.14);
    frame.wheel_radps[3] = INFINITY;
    cc_step(&state, &frame, 0.14, &out);
    assert(out.reject_flags == CC_VALUE);
    assert_zero(&out);
}

static void test_counter_order(void) {
    CCController state;
    CCConfig config = fixture_config();
    config.recovery_frames = 1;
    CCOutput out;
    assert(cc_init(&state, &config, CC_SLIP));
    CCFrame frame = frame_at(UINT32_MAX, 1.0);
    cc_step(&state, &frame, 1.0, &out);
    assert(out.reject_flags == 0);
    frame = frame_at(0, 1.01);
    cc_step(&state, &frame, 1.01, &out);
    assert(out.reject_flags == 0);
    cc_step(&state, &frame, 1.02, &out);
    assert(out.reject_flags == CC_ORDER);
    frame = frame_at(UINT32_MAX - 1, 1.023);
    cc_step(&state, &frame, 1.023, &out);
    assert(out.reject_flags == CC_ORDER);
    frame = frame_at(2, 1.03);
    cc_step(&state, &frame, 1.03, &out);
    assert(out.health == CC_ACTIVE);
}

static void test_torque_arbitration(void) {
    CCController state;
    CCConfig config = fixture_config();
    config.recovery_frames = 1;
    config.torque_slew_nmps = 200000.0;
    CCOutput out;
    assert(cc_init(&state, &config, CC_COORDINATED));
    CCFrame frame = frame_at(1, 1.0);
    frame.steer_rad = 0.10;
    cc_step(&state, &frame, 1.0, &out);
    assert(out.yaw_reference_radps > 0.0);
    assert(fabs(cc_yaw_reference(&config, 40.0, 0.55)) <= config.reference_mu * 9.81 / 40.0);
    assert(out.torque_nm[1] > out.torque_nm[0] && out.torque_nm[3] > out.torque_nm[2]);
    double total = 0.0;
    for (int wheel = 0; wheel < CC_WHEELS; wheel++) {
        assert(out.torque_nm[wheel] >= 0.0 && out.torque_nm[wheel] <= config.max_wheel_torque_nm);
        total += out.torque_nm[wheel];
    }
    assert(total <= frame.demand_nm + 1e-9);

    frame = frame_at(2, 1.01);
    frame.wheel_radps[0] *= 2.0;
    cc_step(&state, &frame, 1.01, &out);
    assert(out.torque_nm[0] < out.torque_nm[1]);
    assert(out.slip[0] > config.slip_target);

    frame = frame_at(3, 1.02);
    frame.demand_nm = -1400.0;
    frame.steer_rad = 0.10;
    cc_step(&state, &frame, 1.02, &out);
    assert(out.torque_nm[0] < out.torque_nm[1] && out.torque_nm[2] < out.torque_nm[3]);
    frame = frame_at(4, 1.03);
    frame.demand_nm = 0.0;
    cc_step(&state, &frame, 1.03, &out);
    assert_zero(&out);
}

int main(void) {
    test_calibration_and_slip();
    test_invalid_observations_and_recovery();
    test_counter_order();
    test_torque_arbitration();
    puts("Four C test groups passed");
    return 0;
}
