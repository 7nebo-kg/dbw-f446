#include "dbw.h"

static uint8_t crc_byte(uint8_t crc, uint8_t value)
{
    crc ^= value;
    for (unsigned bit = 0; bit < 8; ++bit) {
        crc = (uint8_t)((crc << 1) ^ ((crc & 0x80u) ? 0x1du : 0u));
    }
    return crc;
}

uint8_t dbw_can_crc(uint16_t id, const uint8_t bytes[7])
{
    uint8_t crc = crc_byte(crc_byte(0xff, (uint8_t)(id >> 8)), (uint8_t)id);
    for (unsigned i = 0; i < 7; ++i) {
        crc = crc_byte(crc, bytes[i]);
    }
    return (uint8_t)(crc ^ 0xffu);
}

bool dbw_can_command(DbwCan *can, const uint8_t bytes[8], uint32_t now)
{
    uint16_t target = dbw_get16(bytes + 4);
    bool recent = can->good != 0 && now - can->received < DBW_CAN_TIMEOUT;
    if (bytes[0] != 1 || bytes[2] > 1 || bytes[3] != 0 || bytes[6] != 0 ||
        target > DBW_SCALE || (!bytes[2] && target != 0) ||
        bytes[7] != dbw_can_crc(DBW_CAN_CMD, bytes) ||
        (recent && (bytes[1] != (uint8_t)(can->counter + 1u) ||
                    now - can->received < 3u))) {
        can->good = 0;
        can->enabled = false;
        return false;
    }
    can->good = (uint8_t)(recent ? (can->good < 3 ? can->good + 1u : 3u) : 1u);
    can->counter = bytes[1];
    can->received = now;
    can->enabled = bytes[2] != 0;
    can->target = target;
    return true;
}

bool dbw_can_ready(const DbwCan *can, uint32_t now)
{
    return can->good == 3 && can->enabled && now - can->received < DBW_CAN_TIMEOUT;
}

void dbw_can_feedback(const Dbw *dbw, uint8_t counter, uint8_t state[8], uint8_t diag[8])
{
    state[0] = 1;
    state[1] = counter;
    state[2] = (uint8_t)dbw->state;
    dbw_put16(state + 3, dbw->target);
    dbw_put16(state + 5, dbw->throttle);
    state[7] = dbw_can_crc(DBW_CAN_STATE, state);
    diag[0] = 1;
    diag[1] = counter;
    dbw_put32(diag + 2, dbw->fault);
    diag[6] = (uint8_t)(dbw->calibration | (dbw->dirty ? 4u : 0u) |
                        (dbw->committed ? 8u : 0u) | (dbw->actual_power ? 16u : 0u) |
                        (dbw->motor_image ? 32u : 0u));
    diag[7] = dbw_can_crc(DBW_CAN_DIAG, diag);
}
