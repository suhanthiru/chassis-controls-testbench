#define _POSIX_C_SOURCE 200809L

#include "fixture.h"
#include "sil_gateway.h"

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

enum { WARMUP = 10000, TRIALS = 100000 };

static uint64_t now_ns(void) {
    struct timespec value;
    if (clock_gettime(CLOCK_MONOTONIC, &value) != 0) {
        perror("clock_gettime");
        exit(EXIT_FAILURE);
    }
    return (uint64_t)value.tv_sec * UINT64_C(1000000000) + (uint64_t)value.tv_nsec;
}

static int compare_ns(const void *lhs, const void *rhs) {
    const uint64_t a = *(const uint64_t *)lhs, b = *(const uint64_t *)rhs;
    return (a > b) - (a < b);
}

int main(void) {
    CCConfig calibration = fixture_config();
    calibration.yaw_gain_nm_per_radps = 6500.0;
    calibration.yaw_moment_limit_nm = 1800.0;
    CCController controller;
    if (!cc_init(&controller, &calibration, CC_COORDINATED)) {
        return EXIT_FAILURE;
    }
    SILGateway gateway;
    sil_gateway_init(&gateway);
    uint64_t *samples = malloc(sizeof(*samples) * TRIALS);
    if (!samples) {
        return EXIT_FAILURE;
    }
    int error_count = 0;
    double checksum = 0.0;
    for (uint32_t i = 0; i < WARMUP + TRIALS; i++) {
        const uint64_t ms = (uint64_t)i * 10U + UINT64_C(65510);
        const double speed = 8.0 + (double)(i % 200U) * 0.04;
        const double wheel = speed / calibration.radius_m;
        const CCFrame sample = {
            .vx_mps = speed, .vy_mps = 0.1, .yaw_radps = (double)(i % 37U) * 0.007,
            .steer_rad = 0.075, .demand_nm = 1200.0 + (double)(i % 100U),
            .wheel_radps = {wheel * 1.15, wheel * 1.09, wheel * 1.1, wheel * 1.03},
            .wheel_valid_mask = CC_ALL_WHEELS,
        };
        SILFrame inputs[3], output_frame;
        CCFrame decoded_sample;
        CCOutput command, decoded_command;
        uint8_t counter = 0;
        const uint64_t start = now_ns();
        bool ok = sil_encode_sample(&sample, ms - 1, (uint8_t)i, inputs);
        for (unsigned packet = 0; packet < SIL_SAMPLE_FRAMES && ok; packet++) {
            ok = sil_gateway_receive(&gateway, &inputs[packet], ms);
        }
        if (ok) {
            ok = sil_gateway_take(&gateway, ms, &decoded_sample);
        }
        if (ok) {
            cc_step(&controller, &decoded_sample, (double)ms / 1000, &command);
            ok = sil_encode_torque(&command, (uint8_t)i, &output_frame) &&
                 sil_decode_torque(&output_frame, &counter, &decoded_command);
        }
        const uint64_t elapsed = now_ns() - start;
        if (ok && command.reject_flags == 0 && counter == (uint8_t)i) {
            checksum += decoded_command.torque_nm[0];
        } else {
            error_count++;
        }
        if (i >= WARMUP) {
            samples[i - WARMUP] = elapsed;
        }
    }
    qsort(samples, TRIALS, sizeof(*samples), compare_ns);
    printf("{\"samples\":%u,\"warmup\":%u,\"p50_ns\":%" PRIu64
           ",\"p95_ns\":%" PRIu64 ",\"p99_ns\":%" PRIu64 ",\"failures\":%d,\"checksum\":%.3f}\n",
           (unsigned)TRIALS, (unsigned)WARMUP, samples[TRIALS / 2 - 1], samples[TRIALS * 95 / 100 - 1],
           samples[TRIALS * 99 / 100 - 1], error_count, checksum);
    free(samples);
    return error_count == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
