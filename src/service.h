#ifndef SERVICE_H
#define SERVICE_H

#include "storage.h"

enum { DBW_SERIAL_MAX = 64, DBW_SERIAL_FRAME = DBW_SERIAL_MAX + 6 };

typedef struct {
    uint8_t rx[DBW_SERIAL_FRAME];
    uint16_t used, expected;
    uint32_t last_byte;
    uint8_t page[DBW_PAGE_BYTES], flags, result;
    uint16_t app_zero[2];
    bool have_app_zero;
} DbwService;

void dbw_service_sync(DbwService *service, const Dbw *dbw);
void dbw_service_reset_rx(DbwService *service);
size_t dbw_service_byte(DbwService *service, Dbw *dbw, const DbwInputs *in,
                        DbwStore *store, uint32_t now, uint8_t byte,
                        uint8_t reply[DBW_SERIAL_FRAME]);

#endif
