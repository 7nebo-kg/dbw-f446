#ifndef STORAGE_H
#define STORAGE_H

#include "dbw.h"

typedef bool (*DbwRead)(void *context, uint16_t address, uint8_t *data, size_t length);
typedef bool (*DbwWrite)(void *context, uint16_t address, const uint8_t *data, size_t length);

typedef struct {
    DbwRead read;
    DbwWrite write;
    void *context;
    uint32_t sequence;
    uint8_t slot;
    bool valid, conflict;
} DbwStore;

typedef enum { DBW_STORE_EMPTY, DBW_STORE_VALID, DBW_STORE_ERROR } DbwStoreResult;

DbwStoreResult dbw_load(DbwStore *store, DbwConfig *config, uint8_t *flags);
bool dbw_save(DbwStore *store, const DbwConfig *config, uint8_t flags);

#endif
