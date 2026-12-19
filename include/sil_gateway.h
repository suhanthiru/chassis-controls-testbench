#ifndef SIL_GATEWAY_H
#define SIL_GATEWAY_H

#include "chassis.h"

enum {
    SIL_MOTION_ID = 0x461, SIL_WHEELS_ID = 0x462, SIL_REQUEST_ID = 0x463, SIL_TORQUE_ID = 0x464,
    SIL_SAMPLE_FRAMES = 3, SIL_PAYLOAD_SIZE = 8, SIL_SLOTS = 4, SIL_MAX_AGE_MS = 35,
};

typedef struct {
    uint16_t id;
    uint8_t dlc;
    uint8_t data[SIL_PAYLOAD_SIZE];
} SILFrame;

typedef struct {
    CCFrame sample;
    uint64_t captured_ms;
    uint8_t counter;
    uint8_t seen;
} SILSlot;

typedef struct {
    uint32_t received;
    uint32_t duplicates;
    uint32_t stale;
    uint32_t malformed;
    uint32_t expired_slots;
    uint32_t evicted_slots;
    uint32_t published;
    uint32_t incomplete_polls;
} SILStats;

typedef struct {
    SILSlot slots[SIL_SLOTS];
    uint64_t last_capture_ms;
    uint32_t next_sequence;
    bool has_published;
    SILStats stats;
} SILGateway;

void sil_gateway_init(SILGateway *gateway);
bool sil_encode_sample(const CCFrame *sample, uint64_t captured_ms, uint8_t counter,
                       SILFrame frames[SIL_SAMPLE_FRAMES]);
bool sil_gateway_receive(SILGateway *gateway, const SILFrame *frame, uint64_t now_ms);
bool sil_gateway_take(SILGateway *gateway, uint64_t now_ms, CCFrame *sample);
bool sil_encode_torque(const CCOutput *output, uint8_t counter, SILFrame *frame);
bool sil_decode_torque(const SILFrame *frame, uint8_t *counter, CCOutput *output);

#endif
