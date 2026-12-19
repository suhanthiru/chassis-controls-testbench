#include "sil_gateway.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static CCFrame fixture(double vx, double demand) {
    return (CCFrame){
        .vx_mps = vx, .vy_mps = -1.12, .yaw_radps = 0.17, .steer_rad = -0.052,
        .demand_nm = demand, .wheel_radps = {-0.25, 42.25, 220.75, 254.75},
        .wheel_valid_mask = CC_ALL_WHEELS,
    };
}

static void accept_group(SILGateway *gateway, const SILFrame packets[3], uint64_t receive_ms) {
    assert(sil_gateway_receive(gateway, &packets[2], receive_ms));
    assert(sil_gateway_receive(gateway, &packets[0], receive_ms));
    assert(sil_gateway_receive(gateway, &packets[1], receive_ms));
}

static void test_quantization_and_rollover(void) {
    SILGateway gateway;
    SILFrame packets[3];
    CCFrame original = fixture(11.124, -1502.0), sampled;
    sil_gateway_init(&gateway);
    assert(sil_encode_sample(&original, 65534, 255, packets));
    assert(packets[0].id == SIL_MOTION_ID && packets[0].dlc == 8);
    assert(packets[0].data[5] == 255 && packets[0].data[6] == 254 && packets[0].data[7] == 255);
    accept_group(&gateway, packets, 65535);
    assert(sil_gateway_take(&gateway, 65535, &sampled));
    assert(sampled.sequence == 0 && sampled.captured_s == 65.534);
    assert(fabs(sampled.vx_mps - original.vx_mps) < 1e-12);
    assert(fabs(sampled.vy_mps - original.vy_mps) < 1e-12);
    assert(fabs(sampled.yaw_radps - original.yaw_radps) < 1e-12);
    assert(fabs(sampled.steer_rad - original.steer_rad) < 1e-12);
    assert(sampled.demand_nm == original.demand_nm && sampled.wheel_valid_mask == CC_ALL_WHEELS);
    for (unsigned wheel = 0; wheel < CC_WHEELS; wheel++) {
        assert(sampled.wheel_radps[wheel] == original.wheel_radps[wheel]);
    }
    assert(sil_encode_sample(&original, 65544, 0, packets));
    accept_group(&gateway, packets, 65545);
    assert(sil_gateway_take(&gateway, 65545, &sampled));
    assert(sampled.sequence == 1 && sampled.captured_s == 65.544);
}

static void test_multipart_and_duplicates(void) {
    SILGateway gateway;
    SILFrame earlier[3], later[3];
    CCFrame a = fixture(7.0, 500), b = fixture(11.0, 1510), sampled;
    sil_gateway_init(&gateway);
    assert(sil_encode_sample(&a, 200, 17, earlier));
    assert(sil_encode_sample(&b, 210, 18, later));
    assert(sil_gateway_receive(&gateway, &earlier[0], 213));
    assert(sil_gateway_receive(&gateway, &later[1], 213));
    assert(sil_gateway_receive(&gateway, &later[2], 213));
    assert(!sil_gateway_receive(&gateway, &later[1], 213));
    assert(!sil_gateway_take(&gateway, 213, &sampled));
    SILFrame wrong_counter = later[0];
    wrong_counter.data[5] = 19;
    assert(!sil_gateway_receive(&gateway, &wrong_counter, 213));
    assert(sil_gateway_receive(&gateway, &later[0], 213));
    assert(sil_gateway_take(&gateway, 213, &sampled));
    assert(sampled.vx_mps == 11.0 && sampled.demand_nm == 1510.0);
    assert(sil_gateway_receive(&gateway, &earlier[1], 214) == false);
    assert(!sil_gateway_take(&gateway, 214, &sampled));
    assert(gateway.stats.duplicates == 2 && gateway.stats.incomplete_polls == 2);
    assert(gateway.stats.malformed == 1 && gateway.stats.published == 1);
}

static void test_expiry_and_invalid_frames(void) {
    SILGateway gateway;
    SILFrame packets[3];
    CCFrame original = fixture(5.0, 800), sampled;
    sil_gateway_init(&gateway);
    assert(sil_encode_sample(&original, 500, 19, packets));
    assert(sil_gateway_receive(&gateway, &packets[0], 502));
    assert(!sil_gateway_take(&gateway, 536, &sampled));
    assert(!sil_gateway_receive(&gateway, &packets[1], 540));
    assert(!sil_gateway_receive(&gateway, &packets[2], 498));
    assert(gateway.stats.expired_slots == 1 && gateway.stats.stale == 2);
    packets[1].dlc = 7;
    assert(!sil_gateway_receive(&gateway, &packets[1], 540));
    packets[2].data[4] |= UINT8_C(0x80);
    assert(!sil_gateway_receive(&gateway, &packets[2], 540));
    packets[0].id = 7;
    assert(!sil_gateway_receive(&gateway, &packets[0], 540));
    assert(gateway.stats.malformed == 3);
    original.yaw_radps = INFINITY;
    assert(!sil_encode_sample(&original, 540, 20, packets));
}

static void test_signed_command(void) {
    CCOutput output = {
        .torque_nm = {100.999, -100.999, 2047.25, -2048.4},
        .health = CC_DEGRADED, .reject_flags = CC_ORDER | CC_AGE,
    };
    SILFrame frame;
    CCOutput decoded = {0};
    uint8_t counter = 0;
    assert(sil_encode_torque(&output, 239, &frame));
    assert(sil_decode_torque(&frame, &counter, &decoded));
    assert(counter == 239 && decoded.health == CC_DEGRADED && decoded.reject_flags == (CC_ORDER | CC_AGE));
    assert(decoded.torque_nm[0] == 100 && decoded.torque_nm[1] == -100);
    assert(decoded.torque_nm[2] == 2047 && decoded.torque_nm[3] == -2048);
    frame.data[6] |= UINT8_C(0x80);
    assert(!sil_decode_torque(&frame, &counter, &decoded));
}

int main(void) {
    test_quantization_and_rollover();
    test_multipart_and_duplicates();
    test_expiry_and_invalid_frames();
    test_signed_command();
    puts("Four SIL C test groups passed");
    return 0;
}
