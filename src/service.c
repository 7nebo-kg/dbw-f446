#include "service.h"
#include <string.h>

enum { OK = 0, BURN_OK = 4, BAD_CRC = 0x82, BAD_CMD = 0x83, BAD_RANGE = 0x84,
       BUSY = 0x85, FLASH_ERROR = 0x86 };
static const char signature[] = "DBW F446 Bench 001";
static const char firmware_version[] = "DBW F446 0.1.0";

static uint32_t read_be32(const uint8_t data[4])
{
    return ((uint32_t)data[0] << 24) | ((uint32_t)data[1] << 16) |
           ((uint32_t)data[2] << 8) | data[3];
}

static void write_be32(uint8_t data[4], uint32_t value)
{
    data[0] = (uint8_t)(value >> 24);
    data[1] = (uint8_t)(value >> 16);
    data[2] = (uint8_t)(value >> 8);
    data[3] = (uint8_t)value;
}

void dbw_service_sync(DbwService *service, const Dbw *dbw)
{
    dbw_pack_config(&dbw->cfg, service->page);
    service->flags = dbw->calibration;
    service->have_app_zero = false;
}

void dbw_service_reset_rx(DbwService *service)
{
    service->used = 0;
    service->expected = 0;
}

static void live_data(const DbwService *s, const Dbw *dbw, const DbwInputs *in,
                      uint32_t now, uint8_t *data)
{
    dbw_put32(data, now / 1000u);
    for (unsigned i = 0; i < 4; ++i) {
        dbw_put16(data + 4 + 2 * i, in->raw[i]);
        dbw_put16(data + 12 + 2 * i, dbw->position[i]);
    }
    dbw_put16(data + 20, dbw->target);
    dbw_put16(data + 22, dbw->throttle);
    dbw_put16(data + 24, (uint16_t)dbw->duty);
    dbw_put16(data + 26, in->current);
    dbw_put16(data + 28, in->reference[0]);
    data[30] = (uint8_t)dbw->state;
    data[31] = (uint8_t)((in->run ? 1u : 0u) | (in->bench ? 2u : 0u) |
                         (in->permit ? 4u : 0u) | (in->brake_released ? 8u : 0u) |
                         (dbw->dirty ? 16u : 0u) | (dbw->actual_power ? 32u : 0u) |
                         (dbw_can_ready(&dbw->can, now) ? 64u : 0u) |
                         (dbw->committed ? 128u : 0u));
    dbw_put16(data + 32, (uint16_t)dbw->fault);
    dbw_put16(data + 34, (uint16_t)dbw->observed);
    data[36] = dbw->calibration;
    data[37] = s->result;
    dbw_put16(data + 38, dbw->pedal);
    dbw_put16(data + 40, in->reference[1]);
    data[42] = dbw->motor_image ? 1 : 0;
    data[43] = s->flags;
}

static bool safe_to_edit(const Dbw *dbw, const DbwInputs *in)
{
    return !in->run && !dbw->powered && (dbw->state == DBW_OFF || dbw->state == DBW_FAULT);
}

static uint8_t burn(DbwService *s, Dbw *dbw, const DbwInputs *in, DbwStore *store)
{
    if (!safe_to_edit(dbw, in) || s->have_app_zero) {
        return BUSY;
    }
    if (!dbw->dirty && dbw->committed && !(dbw->fault & DBW_F_STORAGE)) {
        return BURN_OK;
    }
    DbwConfig config;
    dbw_unpack_config(&config, s->page);
    if (!dbw_config_valid(&config)) {
        return BAD_RANGE;
    }
    if (!dbw_save(store, &config, s->flags)) {
        dbw_trip(dbw, DBW_F_STORAGE);
        return FLASH_ERROR;
    }
    dbw->fault &= ~((uint32_t)DBW_F_STORAGE);
    dbw_install(dbw, &config, s->flags);
    return BURN_OK;
}

static uint8_t service_command(DbwService *s, Dbw *dbw, const DbwInputs *in, uint8_t command)
{
    if (command == 4) {
        if (!safe_to_edit(dbw, in) || in->bench || (dbw->fault & DBW_F_STORAGE)) {
            return BUSY;
        }
        dbw->fault = 0;
        dbw->state = DBW_OFF;
        dbw->healthy_ms = 0;
        dbw->saw_off = false;
        return OK;
    }
    if (command == 5) {
        if (!safe_to_edit(dbw, in)) {
            return BUSY;
        }
        dbw_service_sync(s, dbw);
        dbw->dirty = false;
        return OK;
    }
    if (command == 3) {
        return dbw_start_calibration(dbw, in) ? OK : BUSY;
    }
    if (command != 1 && command != 2) {
        return BAD_CMD;
    }
    if (!dbw_capture_allowed(dbw, in)) {
        return BUSY;
    }
    if (command == 1) {
        s->app_zero[0] = in->raw[0];
        s->app_zero[1] = in->raw[1];
        s->have_app_zero = true;
        dbw->dirty = true;
        return OK;
    }
    if (!s->have_app_zero) {
        return BUSY;
    }
    DbwTrack tracks[2] = {{s->app_zero[0], in->raw[0]}, {s->app_zero[1], in->raw[1]}};
    if (!dbw_tracks_valid(tracks)) {
        return BAD_RANGE;
    }
    for (unsigned i = 0; i < 2; ++i) {
        dbw_put16(s->page + 4 * i, tracks[i].zero);
        dbw_put16(s->page + 4 * i + 2, tracks[i].full);
    }
    s->have_app_zero = false;
    s->flags |= DBW_CAL_APP;
    return OK;
}

static size_t dispatch(DbwService *s, Dbw *dbw, const DbwInputs *in, DbwStore *store,
                       uint32_t now, const uint8_t *msg, size_t n, uint8_t *out)
{
    out[0] = OK;
    if (n == 1 && (msg[0] == 'Q' || msg[0] == 'S')) {
        const char *value = msg[0] == 'Q' ? signature : firmware_version;
        size_t size = strlen(value);
        memcpy(out + 1, value, size);
        return size + 1;
    }
    if (n == 1 && msg[0] == 'A') {
        live_data(s, dbw, in, now, out + 1);
        return DBW_LIVE_BYTES + 1;
    }
    if (n == 1 && msg[0] == 'F') {
        memcpy(out + 1, "002", 3);
        return 4;
    }
    if (n == 3 && msg[1] == 0 && msg[2] == 1 && msg[0] == 'b') {
        s->result = out[0] = burn(s, dbw, in, store);
        return 1;
    }
    if (n == 3 && msg[1] == 0 && msg[0] == 'E') {
        s->result = out[0] = service_command(s, dbw, in, msg[2]);
        return 1;
    }
    if (n >= 7 && msg[1] == 0 && msg[2] == 1 && (msg[0] == 'r' || msg[0] == 'w')) {
        size_t offset = dbw_get16(msg + 3);
        size_t count = dbw_get16(msg + 5);
        if (offset >= DBW_PAGE_BYTES || count == 0 || count > DBW_PAGE_BYTES - offset) {
            out[0] = BAD_RANGE;
        } else if (msg[0] == 'r' && n == 7) {
            memcpy(out + 1, s->page + offset, count);
            return count + 1;
        } else if (msg[0] == 'w' && n == 7 + count) {
            if (!safe_to_edit(dbw, in) || s->have_app_zero) {
                out[0] = BUSY;
            } else if (memcmp(s->page + offset, msg + 7, count) != 0) {
                for (size_t i = offset; i < offset + count; ++i) {
                    if (s->page[i] == msg[7 + i - offset]) {
                        continue;
                    }
                    if (i < 8) {
                        s->flags &= (uint8_t)~DBW_CAL_APP;
                    } else if (i < 16 || i == 47 || i == 44 || i == 45) {
                        s->flags &= (uint8_t)~DBW_CAL_TPS;
                    }
                }
                memcpy(s->page + offset, msg + 7, count);
                dbw->dirty = true;
            }
            s->result = out[0];
        } else {
            out[0] = BAD_CMD;
        }
        return 1;
    }
    out[0] = BAD_CMD;
    return 1;
}

size_t dbw_service_byte(DbwService *s, Dbw *dbw, const DbwInputs *in, DbwStore *store,
                        uint32_t now, uint8_t byte, uint8_t reply[DBW_SERIAL_FRAME])
{
    if (dbw->cal_result) {
        dbw_pack_config(&dbw->calibrated, s->page);
        s->flags |= DBW_CAL_TPS;
        dbw->cal_result = false;
    }
    if (s->used && now - s->last_byte >= 30) {
        dbw_service_reset_rx(s);
    }
    s->last_byte = now;
    if (s->used == 0 && (byte == 'Q' || byte == 'S' || byte == 'F')) {
        const char *value = byte == 'Q' ? signature : (byte == 'S' ? firmware_version : "002");
        size_t size = strlen(value);
        memcpy(reply, value, size);
        return size;
    }
    s->rx[s->used++] = byte;
    if (s->used == 2) {
        if (s->rx[0] != 0 || s->rx[1] == 0 || s->rx[1] > DBW_SERIAL_MAX) {
            dbw_service_reset_rx(s);
            return 0;
        }
        s->expected = (uint16_t)(s->rx[1] + 6u);
    }
    if (s->expected == 0 || s->used < s->expected) {
        return 0;
    }
    size_t n = s->rx[1];
    const uint8_t *payload = s->rx + 2;
    size_t response = 1;
    if (dbw_crc32(payload, n) == read_be32(payload + n)) {
        response = dispatch(s, dbw, in, store, now, payload, n, reply + 2);
    } else {
        reply[2] = BAD_CRC;
    }
    dbw_service_reset_rx(s);
    reply[0] = 0;
    reply[1] = (uint8_t)response;
    write_be32(reply + 2 + response, dbw_crc32(reply + 2, response));
    return response + 6;
}
