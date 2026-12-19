#include "sil_gateway.h"

#include <math.h>
#include <string.h>

enum { MOTION = 1, WHEELS = 2, REQUEST = 4, COMPLETE = 7 };

static uint64_t mask(unsigned width) {
    return (UINT64_C(1) << width) - UINT64_C(1);
}

static uint64_t field(uint64_t bits, unsigned start, unsigned width) {
    return (bits >> start) & mask(width);
}

static double signed_value(uint64_t bits, unsigned start, unsigned width, double factor) {
    const uint64_t raw = field(bits, start, width);
    const int64_t extension = raw >= (UINT64_C(1) << (width - 1)) ?
                              (int64_t)(UINT64_C(1) << width) : INT64_C(0);
    return (double)((int64_t)raw - extension) * factor;
}

static bool put_value(uint64_t *bits, double value, double factor, double offset,
                      unsigned start, unsigned width, bool is_signed, bool truncate) {
    if (!isfinite(value)) {
        return false;
    }
    const double scaled = (value - offset) / factor;
    const double raw = truncate ? trunc(scaled) : round(scaled);
    const int64_t minimum = is_signed ? -(INT64_C(1) << (width - 1)) : INT64_C(0);
    const int64_t maximum = is_signed ? (INT64_C(1) << (width - 1)) - 1 : (int64_t)mask(width);
    if (raw < (double)minimum || raw > (double)maximum) {
        return false;
    }
    *bits |= ((uint64_t)(int64_t)raw & mask(width)) << start;
    return true;
}

static void write_frame(SILFrame *frame, uint16_t id, uint64_t bits) {
    frame->id = id;
    frame->dlc = SIL_PAYLOAD_SIZE;
    for (unsigned byte = 0; byte < SIL_PAYLOAD_SIZE; byte++) {
        frame->data[byte] = (uint8_t)(bits >> (8 * byte));
    }
}

static uint64_t read_frame(const SILFrame *frame) {
    uint64_t bits = 0;
    for (unsigned byte = 0; byte < SIL_PAYLOAD_SIZE; byte++) {
        bits |= (uint64_t)frame->data[byte] << (8 * byte);
    }
    return bits;
}

bool sil_encode_sample(const CCFrame *sample, uint64_t captured_ms, uint8_t counter,
                       SILFrame frames[SIL_SAMPLE_FRAMES]) {
    const uint64_t stamp = (uint64_t)counter << 40 | (captured_ms & mask(16)) << 48;
    uint64_t motion = stamp, wheels = stamp, request = stamp;
    if (sample->wheel_valid_mask > CC_ALL_WHEELS ||
        !put_value(&motion, sample->vx_mps, 0.004, 0, 0, 16, true, false) ||
        !put_value(&motion, sample->vy_mps, 0.02, 0, 16, 12, true, false) ||
        !put_value(&motion, sample->yaw_radps, 0.005, 0, 28, 12, true, false) ||
        !put_value(&request, sample->steer_rad, 0.0001, 0, 0, 16, true, false) ||
        !put_value(&request, sample->demand_nm, 1.0, 0, 16, 16, true, false)) {
        return false;
    }
    for (unsigned wheel = 0; wheel < CC_WHEELS; wheel++) {
        if (!put_value(&wheels, sample->wheel_radps[wheel], 0.25, -1.0, 10 * wheel, 10, false, false)) {
            return false;
        }
    }
    request |= (uint64_t)sample->wheel_valid_mask << 32;
    write_frame(&frames[0], SIL_MOTION_ID, motion);
    write_frame(&frames[1], SIL_WHEELS_ID, wheels);
    write_frame(&frames[2], SIL_REQUEST_ID, request);
    return true;
}

void sil_gateway_init(SILGateway *gateway) {
    memset(gateway, 0, sizeof(*gateway));
}

static void expire_slots(SILGateway *gateway, uint64_t now_ms) {
    for (unsigned i = 0; i < SIL_SLOTS; i++) {
        SILSlot *slot = &gateway->slots[i];
        if (slot->seen && now_ms >= slot->captured_ms && now_ms - slot->captured_ms > SIL_MAX_AGE_MS) {
            slot->seen = 0;
            gateway->stats.expired_slots++;
        }
    }
}

static SILSlot *find_slot(SILGateway *gateway, uint64_t captured_ms, uint8_t counter) {
    SILSlot *available = NULL;
    SILSlot *oldest = NULL;
    for (unsigned i = 0; i < SIL_SLOTS; i++) {
        SILSlot *slot = &gateway->slots[i];
        if (slot->seen && slot->captured_ms == captured_ms) {
            if (slot->counter != counter) {
                return NULL;
            }
            return slot;
        }
        if (!slot->seen) {
            available = slot;
        } else if (!oldest || slot->captured_ms < oldest->captured_ms) {
            oldest = slot;
        }
    }
    if (!available) {
        if (captured_ms <= oldest->captured_ms) {
            return NULL;
        }
        available = oldest;
        gateway->stats.evicted_slots++;
    }
    memset(available, 0, sizeof(*available));
    available->captured_ms = captured_ms;
    available->counter = counter;
    return available;
}

static void unpack(SILSlot *slot, uint8_t kind, uint64_t bits) {
    if (kind == MOTION) {
        slot->sample.vx_mps = signed_value(bits, 0, 16, 0.004);
        slot->sample.vy_mps = signed_value(bits, 16, 12, 0.02);
        slot->sample.yaw_radps = signed_value(bits, 28, 12, 0.005);
    } else if (kind == WHEELS) {
        for (unsigned wheel = 0; wheel < CC_WHEELS; wheel++) {
            slot->sample.wheel_radps[wheel] = -1.0 + 0.25 * (double)field(bits, 10 * wheel, 10);
        }
    } else {
        slot->sample.steer_rad = signed_value(bits, 0, 16, 0.0001);
        slot->sample.demand_nm = signed_value(bits, 16, 16, 1.0);
        slot->sample.wheel_valid_mask = (uint32_t)field(bits, 32, 4);
    }
}

bool sil_gateway_receive(SILGateway *gateway, const SILFrame *frame, uint64_t now_ms) {
    gateway->stats.received++;
    uint8_t kind;
    switch (frame->id) {
    case SIL_MOTION_ID: kind = MOTION; break;
    case SIL_WHEELS_ID: kind = WHEELS; break;
    case SIL_REQUEST_ID: kind = REQUEST; break;
    default:
        gateway->stats.malformed++;
        return false;
    }
    if (frame->dlc != SIL_PAYLOAD_SIZE) {
        gateway->stats.malformed++;
        return false;
    }
    const uint64_t bits = read_frame(frame);
    if (kind == REQUEST && field(bits, 36, 4) != 0) {
        gateway->stats.malformed++;
        return false;
    }
    const uint16_t age = (uint16_t)((uint16_t)now_ms - (uint16_t)field(bits, 48, 16));
    if (age > SIL_MAX_AGE_MS || age > now_ms) {
        gateway->stats.stale++;
        return false;
    }
    const uint64_t captured_ms = now_ms - age;
    if (gateway->has_published && captured_ms <= gateway->last_capture_ms) {
        gateway->stats.duplicates++;
        return false;
    }
    expire_slots(gateway, now_ms);
    SILSlot *slot = find_slot(gateway, captured_ms, (uint8_t)field(bits, 40, 8));
    if (!slot) {
        gateway->stats.malformed++;
        return false;
    }
    if (slot->seen & kind) {
        gateway->stats.duplicates++;
        return false;
    }
    unpack(slot, kind, bits);
    slot->seen |= kind;
    return true;
}

bool sil_gateway_take(SILGateway *gateway, uint64_t now_ms, CCFrame *sample) {
    expire_slots(gateway, now_ms);
    SILSlot *latest = NULL;
    for (unsigned i = 0; i < SIL_SLOTS; i++) {
        SILSlot *slot = &gateway->slots[i];
        if (slot->seen == COMPLETE && slot->captured_ms <= now_ms &&
            (!gateway->has_published || slot->captured_ms > gateway->last_capture_ms) &&
            (!latest || slot->captured_ms > latest->captured_ms)) {
            latest = slot;
        }
    }
    if (!latest) {
        gateway->stats.incomplete_polls++;
        return false;
    }
    *sample = latest->sample;
    sample->captured_s = (double)latest->captured_ms / 1000.0;
    sample->sequence = gateway->next_sequence++;
    gateway->last_capture_ms = latest->captured_ms;
    gateway->has_published = true;
    gateway->stats.published++;
    for (unsigned i = 0; i < SIL_SLOTS; i++) {
        if (gateway->slots[i].captured_ms <= gateway->last_capture_ms) {
            gateway->slots[i].seen = 0;
        }
    }
    return true;
}

bool sil_encode_torque(const CCOutput *output, uint8_t counter, SILFrame *frame) {
    if (output->health > CC_DEGRADED || output->reject_flags > 15) {
        return false;
    }
    uint64_t bits = (uint64_t)output->health << 48 | (uint64_t)output->reject_flags << 50 |
                    (uint64_t)counter << 56;
    for (unsigned wheel = 0; wheel < CC_WHEELS; wheel++) {
        if (!put_value(&bits, output->torque_nm[wheel], 1.0, 0, 12 * wheel, 12, true, true)) {
            return false;
        }
    }
    write_frame(frame, SIL_TORQUE_ID, bits);
    return true;
}

bool sil_decode_torque(const SILFrame *frame, uint8_t *counter, CCOutput *output) {
    if (frame->id != SIL_TORQUE_ID || frame->dlc != SIL_PAYLOAD_SIZE) {
        return false;
    }
    const uint64_t bits = read_frame(frame);
    if (field(bits, 54, 2) != 0 || field(bits, 48, 2) > CC_DEGRADED) {
        return false;
    }
    for (unsigned wheel = 0; wheel < CC_WHEELS; wheel++) {
        output->torque_nm[wheel] = signed_value(bits, 12 * wheel, 12, 1.0);
    }
    output->health = (uint32_t)field(bits, 48, 2);
    output->reject_flags = (uint32_t)field(bits, 50, 4);
    *counter = (uint8_t)field(bits, 56, 8);
    return true;
}
