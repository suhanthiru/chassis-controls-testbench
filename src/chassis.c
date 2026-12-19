#include "chassis.h"

#include <math.h>
#include <string.h>

static double clamp(double value, double low, double high) {
    return fmax(low, fmin(value, high));
}

static bool between(double value, double low, double high) {
    return isfinite(value) && value >= low && value <= high;
}

bool cc_init(CCController *controller, const CCConfig *c, int strategy) {
    if (strategy < CC_PASSTHROUGH || strategy > CC_COORDINATED ||
        !between(c->sample_period_s, 0.001, 0.05) ||
        !between(c->radius_m, 0.15, 0.6) ||
        !between(c->track_m, 0.8, 3.0) ||
        !between(c->front_axle_m, 0.4, 3.0) || !between(c->rear_axle_m, 0.4, 3.0) ||
        !between(c->slip_speed_floor_mps, 0.25, 5.0) ||
        !between(c->max_wheel_torque_nm, 10.0, 2500.0) ||
        !between(c->torque_slew_nmps, 10.0, 200000.0) ||
        !between(c->slip_target, 0.02, 0.3) ||
        !between(c->slip_p_nm, 0.0, 12000.0) ||
        !between(c->slip_i_nmps, 0.0, 40000.0) ||
        !between(c->yaw_gain_nm_per_radps, 0.0, 30000.0) ||
        !between(c->yaw_moment_limit_nm, 0.0, 5000.0) ||
        !between(c->reference_mu, 0.05, 1.5) ||
        !between(c->understeer_factor_s2_m2, 0.0, 0.1) ||
        !between(c->max_age_s, c->sample_period_s, 0.5) ||
        c->recovery_frames < 1 || c->recovery_frames > 100) {
        return false;
    }
    memset(controller, 0, sizeof(*controller));
    controller->calibration = *c;
    controller->strategy = strategy;
    return true;
}

double cc_longitudinal_slip(double wheel_mps, double local_mps, double floor_mps) {
    return (wheel_mps - local_mps) / fmax(floor_mps, fmax(fabs(local_mps), fabs(wheel_mps)));
}

double cc_yaw_reference(const CCConfig *c, double vx_mps, double steer_rad) {
    const double denominator =
        (c->front_axle_m + c->rear_axle_m) *
        (1.0 + c->understeer_factor_s2_m2 * vx_mps * vx_mps);
    const double reference = vx_mps * tan(steer_rad) / denominator;
    const double friction_limit = c->reference_mu * 9.81 / fmax(fabs(vx_mps), 3.0);
    return clamp(reference, -friction_limit, friction_limit);
}

static uint32_t reject_flags(const CCController *controller, const CCFrame *frame, double now_s) {
    uint32_t flags = 0;
    if ((frame->wheel_valid_mask & CC_ALL_WHEELS) != CC_ALL_WHEELS) {
        flags |= CC_MISSING;
    }
    if (!isfinite(now_s) || !between(frame->captured_s, 0.0, now_s) ||
        now_s - frame->captured_s > controller->calibration.max_age_s) {
        flags |= CC_AGE;
    }
    if (controller->has_sample) {
        const uint32_t distance = frame->sequence - controller->last_sequence;
        if (distance == 0 || distance >= UINT32_C(0x80000000) ||
            frame->captured_s <= controller->last_sample_s) {
            flags |= CC_ORDER;
        }
    }
    if (!between(frame->vx_mps, -5.0, 90.0) || !between(frame->vy_mps, -35.0, 35.0) ||
        !between(frame->yaw_radps, -10.0, 10.0) || !between(frame->steer_rad, -0.65, 0.65) ||
        !between(frame->demand_nm, -20000.0, 20000.0)) {
        flags |= CC_VALUE;
    }
    for (int wheel = 0; wheel < CC_WHEELS; wheel++) {
        if (!between(frame->wheel_radps[wheel], -400.0, 400.0)) {
            flags |= CC_VALUE;
        }
    }
    return flags;
}

static void reset_torque_state(CCController *controller) {
    memset(controller->integral, 0, sizeof(controller->integral));
    memset(controller->prior_torque_nm, 0, sizeof(controller->prior_torque_nm));
    controller->last_demand_direction = 0;
}

static double observed_slip(const CCConfig *c, const CCFrame *frame, int wheel) {
    const double x = wheel < 2 ? c->front_axle_m : -c->rear_axle_m;
    const double y = wheel % 2 == 0 ? 0.5 * c->track_m : -0.5 * c->track_m;
    const double delta = wheel < 2 ? frame->steer_rad : 0.0;
    const double local_x = frame->vx_mps - frame->yaw_radps * y;
    const double local_y = frame->vy_mps + frame->yaw_radps * x;
    const double local_mps = cos(delta) * local_x + sin(delta) * local_y;
    return cc_longitudinal_slip(c->radius_m * frame->wheel_radps[wheel], local_mps,
                                c->slip_speed_floor_mps);
}

static double slip_limited_torque(CCController *s, int wheel, double baseline, double error) {
    const CCConfig *c = &s->calibration;
    const double proportional = fmax(0.0, c->slip_p_nm * error);
    const double integral_max = fmax(0.0, baseline - proportional);
    const double next = s->integral[wheel] + c->slip_i_nmps * error * c->sample_period_s;
    s->integral[wheel] = clamp(next, 0.0, integral_max);
    return fmax(0.0, baseline - proportional - s->integral[wheel]);
}

static void allocate_yaw(const CCController *s, double moment_nm, int direction,
                         const double slip[CC_WHEELS], double torque[CC_WHEELS]) {
    const CCConfig *c = &s->calibration;
    /* For equal redistribution on both axles, M_z = 2 * track * shift / radius. */
    const double signed_shift = (double)direction * moment_nm * c->radius_m / (2.0 * c->track_m);
    for (int left = 0; left < CC_WHEELS; left += 2) {
        const int donor = signed_shift >= 0.0 ? left : left + 1;
        const int receiver = signed_shift >= 0.0 ? left + 1 : left;
        const double transfer = fmin(fabs(signed_shift), torque[donor]);
        const double projected_slip = (double)direction * slip[receiver];
        const double reserve_fraction =
            clamp((0.85 * c->slip_target - projected_slip) / c->slip_target, 0.0, 1.0);
        const double reserve = fmax(0.0, c->max_wheel_torque_nm - torque[receiver]) *
                               reserve_fraction;
        torque[donor] -= transfer;
        torque[receiver] += fmin(transfer, reserve);
    }
}

void cc_step(CCController *s, const CCFrame *frame, double now_s, CCOutput *out) {
    const CCConfig *c = &s->calibration;
    memset(out, 0, sizeof(*out));
    out->reject_flags = reject_flags(s, frame, now_s);
    if (out->reject_flags != 0) {
        s->health = CC_DEGRADED;
        s->healthy_frames = 0;
        reset_torque_state(s);
        out->health = s->health;
        return;
    }

    s->has_sample = 1;
    s->last_sequence = frame->sequence;
    s->last_sample_s = frame->captured_s;
    if (s->healthy_frames < c->recovery_frames) {
        s->healthy_frames++;
    }
    if (s->healthy_frames < c->recovery_frames) {
        out->health = s->health;
        return;
    }
    s->health = CC_ACTIVE;
    out->health = s->health;
    out->yaw_reference_radps = cc_yaw_reference(c, frame->vx_mps, frame->steer_rad);

    const int direction = (frame->demand_nm > 0.0) - (frame->demand_nm < 0.0);
    if (direction != s->last_demand_direction || direction == 0) {
        reset_torque_state(s);
        s->last_demand_direction = direction;
    }
    const double baseline = fmin(fabs(frame->demand_nm) / (double)CC_WHEELS,
                                 c->max_wheel_torque_nm);
    double magnitude[CC_WHEELS];
    for (int wheel = 0; wheel < CC_WHEELS; wheel++) {
        out->slip[wheel] = observed_slip(c, frame, wheel);
        const double error = (double)direction * out->slip[wheel] - c->slip_target;
        magnitude[wheel] = s->strategy == CC_PASSTHROUGH ? baseline :
                            slip_limited_torque(s, wheel, baseline, error);
    }

    if (s->strategy == CC_COORDINATED && direction != 0) {
        const double error = out->yaw_reference_radps - frame->yaw_radps;
        const double moment = clamp(c->yaw_gain_nm_per_radps * error,
                                    -c->yaw_moment_limit_nm, c->yaw_moment_limit_nm);
        allocate_yaw(s, moment, direction, out->slip, magnitude);
    }
    const double max_step = c->sample_period_s * c->torque_slew_nmps;
    double total = 0.0;
    for (int wheel = 0; wheel < CC_WHEELS; wheel++) {
        magnitude[wheel] = clamp(magnitude[wheel], fabs(s->prior_torque_nm[wheel]) - max_step,
                                 fabs(s->prior_torque_nm[wheel]) + max_step);
        magnitude[wheel] = clamp(magnitude[wheel], 0.0, c->max_wheel_torque_nm);
        total += magnitude[wheel];
    }
    /* Reducing a request can override the nominal slew limit. */
    const double scale = total > fabs(frame->demand_nm) ? fabs(frame->demand_nm) / total : 1.0;
    for (int wheel = 0; wheel < CC_WHEELS; wheel++) {
        out->torque_nm[wheel] = (double)direction * magnitude[wheel] * scale;
        s->prior_torque_nm[wheel] = out->torque_nm[wheel];
    }
}
