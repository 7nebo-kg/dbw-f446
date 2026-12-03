#include "dbw.h"

uint16_t dbw_get16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

uint32_t dbw_get32(const uint8_t *p)
{
    return (uint32_t)dbw_get16(p) | ((uint32_t)dbw_get16(p + 2) << 16);
}

void dbw_put16(uint8_t *p, uint16_t value)
{
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
}

void dbw_put32(uint8_t *p, uint32_t value)
{
    dbw_put16(p, (uint16_t)value);
    dbw_put16(p + 2, (uint16_t)(value >> 16));
}

uint32_t dbw_crc32(const uint8_t *p, size_t length)
{
    uint32_t crc = UINT32_MAX;
    while (length-- != 0u) {
        crc ^= *p++;
        for (unsigned bit = 0; bit < 8; ++bit) {
            crc = (crc >> 1) ^ ((crc & 1u) ? UINT32_C(0xedb88320) : 0u);
        }
    }
    return ~crc;
}

void dbw_defaults(DbwConfig *cfg)
{
    *cfg = (DbwConfig){
        .curve = {0, 45, 90, 160, 250, 380, 530, 690, 850},
        .kp = 1024, .ki = 40, .kd = 0, .duty_limit = 350,
        .target_limit = 850,
    };
}

bool dbw_tracks_valid(const DbwTrack tracks[2])
{
    for (unsigned i = 0; i < 2; ++i) {
        int span = (int)tracks[i].full - tracks[i].zero;
        if (tracks[i].zero < 180 || tracks[i].zero > 3915 ||
            tracks[i].full < 180 || tracks[i].full > 3915 ||
            (span > -450 && span < 450)) {
            return false;
        }
    }
    return true;
}

bool dbw_config_valid(const DbwConfig *cfg)
{
    if (!dbw_tracks_valid(cfg->sensor) || !dbw_tracks_valid(cfg->sensor + 2) ||
        cfg->kp < 128 || cfg->kp > 4096 || cfg->ki > 1024 || cfg->kd > 4096 ||
        cfg->duty_limit < 80 || cfg->duty_limit > 700 ||
        cfg->target_limit < 100 || cfg->target_limit > 950 ||
        cfg->current_limit < 200 || cfg->current_limit > 3800 ||
        cfg->curve[0] != 0 || cfg->mode > 1 || cfg->reverse > 1) {
        return false;
    }
    for (unsigned i = 1; i < DBW_POINTS; ++i) {
        if (cfg->curve[i] < cfg->curve[i - 1] || cfg->curve[i] > cfg->target_limit) {
            return false;
        }
    }
    return true;
}

void dbw_pack_config(const DbwConfig *cfg, uint8_t page[DBW_PAGE_BYTES])
{
    for (unsigned i = 0; i < 4; ++i) {
        dbw_put16(page + 4 * i, cfg->sensor[i].zero);
        dbw_put16(page + 4 * i + 2, cfg->sensor[i].full);
    }
    for (unsigned i = 0; i < DBW_POINTS; ++i) {
        dbw_put16(page + 16 + 2 * i, cfg->curve[i]);
    }
    dbw_put16(page + 34, cfg->kp);
    dbw_put16(page + 36, cfg->ki);
    dbw_put16(page + 38, cfg->kd);
    dbw_put16(page + 40, cfg->duty_limit);
    dbw_put16(page + 42, cfg->target_limit);
    dbw_put16(page + 44, cfg->current_limit);
    page[46] = cfg->mode;
    page[47] = cfg->reverse;
}

void dbw_unpack_config(DbwConfig *cfg, const uint8_t page[DBW_PAGE_BYTES])
{
    for (unsigned i = 0; i < 4; ++i) {
        cfg->sensor[i].zero = dbw_get16(page + 4 * i);
        cfg->sensor[i].full = dbw_get16(page + 4 * i + 2);
    }
    for (unsigned i = 0; i < DBW_POINTS; ++i) {
        cfg->curve[i] = dbw_get16(page + 16 + 2 * i);
    }
    cfg->kp = dbw_get16(page + 34);
    cfg->ki = dbw_get16(page + 36);
    cfg->kd = dbw_get16(page + 38);
    cfg->duty_limit = dbw_get16(page + 40);
    cfg->target_limit = dbw_get16(page + 42);
    cfg->current_limit = dbw_get16(page + 44);
    cfg->mode = page[46];
    cfg->reverse = page[47];
}

uint16_t dbw_curve(const DbwConfig *cfg, uint16_t pedal)
{
    if (pedal >= DBW_SCALE) {
        return cfg->curve[DBW_POINTS - 1];
    }
    unsigned bin = pedal / 125u;
    unsigned portion = pedal % 125u;
    return (uint16_t)((cfg->curve[bin] * (125u - portion) +
                       cfg->curve[bin + 1] * portion + 62u) / 125u);
}
