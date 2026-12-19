#define _POSIX_C_SOURCE 200809L

#include "chassis.h"
#include "fixture.h"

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

int main(int argc, char **argv) {
    if (argc != 3) {
        fprintf(stderr, "Usage: %s yaw_gain yaw_moment_limit\n", argv[0]);
        return EXIT_FAILURE;
    }
    CCConfig config = fixture_config();
    config.yaw_gain_nm_per_radps = strtod(argv[1], NULL);
    config.yaw_moment_limit_nm = strtod(argv[2], NULL);
    CCController controller;
    CCOutput output;
    if (!cc_init(&controller, &config, CC_COORDINATED)) {
        fputs("Invalid calibration\n", stderr);
        return EXIT_FAILURE;
    }
    uint64_t *samples = malloc(sizeof(*samples) * TRIALS);
    uint64_t *timer_samples = malloc(sizeof(*timer_samples) * TRIALS);
    if (!samples || !timer_samples) {
        free(samples);
        free(timer_samples);
        return EXIT_FAILURE;
    }
    double checksum = 0.0;
    for (uint32_t i = 0; i < WARMUP + TRIALS; i++) {
        const double time_s = config.sample_period_s * (double)i;
        const double speed = 8.0 + (double)(i % 200U) * 0.04;
        const double wheel = speed / config.radius_m;
        CCFrame frame = {
            .captured_s = time_s, .vx_mps = speed, .vy_mps = 0.1,
            .yaw_radps = (double)(i % 37U) * 0.007, .steer_rad = 0.075,
            .demand_nm = 1200.0 + (double)(i % 100U), .sequence = i,
            .wheel_valid_mask = CC_ALL_WHEELS,
            .wheel_radps = {wheel * 1.15, wheel * 1.09, wheel * 1.1, wheel * 1.03},
        };
        const uint64_t start = now_ns();
        cc_step(&controller, &frame, time_s, &output);
        const uint64_t elapsed = now_ns() - start;
        checksum += output.torque_nm[0];
        if (i >= WARMUP) {
            samples[i - WARMUP] = elapsed;
            const uint64_t timer_start = now_ns();
            timer_samples[i - WARMUP] = now_ns() - timer_start;
        }
    }
    qsort(samples, TRIALS, sizeof(*samples), compare_ns);
    qsort(timer_samples, TRIALS, sizeof(*timer_samples), compare_ns);
    printf("{\"samples\":%u,\"warmup\":%u,\"p50_ns\":%" PRIu64
           ",\"p95_ns\":%" PRIu64 ",\"p99_ns\":%" PRIu64 ",\"timer_p50_ns\":%" PRIu64
           ",\"checksum\":%.6f}\n", (unsigned)TRIALS, (unsigned)WARMUP,
           samples[TRIALS * 50 / 100 - 1], samples[TRIALS * 95 / 100 - 1],
           samples[TRIALS * 99 / 100 - 1], timer_samples[TRIALS / 2 - 1], checksum);
    free(samples);
    free(timer_samples);
    return EXIT_SUCCESS;
}
