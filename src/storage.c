#include "storage.h"
#include <string.h>

enum { SLOT_SIZE = 128, CRC_AT = 60, COMMIT_AT = 64, RECORD_SIZE = 68 };
static const uint32_t format = UINT32_C(0x31574244);
static const uint32_t committed = UINT32_C(0xe8256dc3);

static bool decode(const uint8_t record[RECORD_SIZE], DbwConfig *cfg, uint8_t *flags)
{
    if (dbw_get32(record) != format || dbw_get32(record + COMMIT_AT) != committed ||
        dbw_get32(record + CRC_AT) != dbw_crc32(record, CRC_AT) ||
        dbw_get32(record + 8) > (DBW_CAL_APP | DBW_CAL_TPS)) {
        return false;
    }
    *flags = record[8];
    dbw_unpack_config(cfg, record + 12);
    return dbw_config_valid(cfg);
}

static bool empty(const uint8_t data[RECORD_SIZE])
{
    for (unsigned i = 1; i < RECORD_SIZE; ++i) {
        if (data[i] != data[0]) {
            return false;
        }
    }
    return data[0] == 0 || data[0] == 255;
}

DbwStoreResult dbw_load(DbwStore *store, DbwConfig *config, uint8_t *flags)
{
    uint8_t data[2][RECORD_SIZE], decoded_flags[2];
    DbwConfig decoded[2];
    store->valid = false;
    store->conflict = false;
    if (!store->read(store->context, 0, data[0], RECORD_SIZE) ||
        !store->read(store->context, SLOT_SIZE, data[1], RECORD_SIZE)) {
        return DBW_STORE_ERROR;
    }
    bool a = decode(data[0], &decoded[0], &decoded_flags[0]);
    bool b = decode(data[1], &decoded[1], &decoded_flags[1]);
    if (!a && !b) {
        return empty(data[0]) && empty(data[1]) ? DBW_STORE_EMPTY : DBW_STORE_ERROR;
    }
    uint32_t distance = dbw_get32(data[1] + 4) - dbw_get32(data[0] + 4);
    if (a && b && (distance != 1u && distance != UINT32_MAX)) {
        store->conflict = true;
        return DBW_STORE_ERROR;
    }
    unsigned selected = b && (!a || distance == 1u) ? 1u : 0u;
    store->slot = (uint8_t)selected;
    store->sequence = dbw_get32(data[selected] + 4);
    store->valid = true;
    *config = decoded[selected];
    *flags = decoded_flags[selected];
    return DBW_STORE_VALID;
}

bool dbw_save(DbwStore *store, const DbwConfig *config, uint8_t flags)
{
    if (store->conflict || !dbw_config_valid(config) || flags > (DBW_CAL_APP | DBW_CAL_TPS)) {
        return false;
    }
    uint8_t slot = store->valid ? (uint8_t)(store->slot ^ 1u) : 0;
    uint32_t next = store->valid ? store->sequence + 1u : 1u;
    uint16_t base = (uint16_t)(slot * SLOT_SIZE);
    uint8_t record[RECORD_SIZE], readback[RECORD_SIZE], invalid[4] = {0};
    dbw_put32(record, format);
    dbw_put32(record + 4, next);
    dbw_put32(record + 8, flags);
    dbw_pack_config(config, record + 12);
    dbw_put32(record + CRC_AT, dbw_crc32(record, CRC_AT));
    dbw_put32(record + COMMIT_AT, committed);
    if (!store->write(store->context, base + COMMIT_AT, invalid, sizeof invalid) ||
        !store->read(store->context, base + COMMIT_AT, readback, sizeof invalid) ||
        memcmp(readback, invalid, sizeof invalid) != 0 ||
        !store->write(store->context, base, record, COMMIT_AT) ||
        !store->read(store->context, base, readback, COMMIT_AT) ||
        memcmp(readback, record, COMMIT_AT) != 0 ||
        !store->write(store->context, base + COMMIT_AT, record + COMMIT_AT, 4) ||
        !store->read(store->context, base, readback, RECORD_SIZE) ||
        memcmp(readback, record, RECORD_SIZE) != 0) {
        return false;
    }
    store->slot = slot;
    store->sequence = next;
    store->valid = true;
    return true;
}
