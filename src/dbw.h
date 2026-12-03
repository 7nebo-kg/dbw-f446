#ifndef DBW_H
#define DBW_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
    DBW_SCALE = 1000,
    DBW_POINTS = 9,
    DBW_PAGE_BYTES = 48,
    DBW_LIVE_BYTES = 44,
    DBW_CAN_CMD = 0x620,
    DBW_CAN_STATE = 0x621,
    DBW_CAN_DIAG = 0x622,
    DBW_CAN_TIMEOUT = 60,
    DBW_CAL_APP = 1,
    DBW_CAL_TPS = 2,
};

typedef enum {
    DBW_OFF, DBW_RUN, DBW_CAL_CLOSE, DBW_CAL_OPEN, DBW_FAULT
} DbwState;

enum {
    DBW_F_ADC       = 1u << 0,
    DBW_F_APP_RANGE = 1u << 1,
    DBW_F_APP_PAIR  = 1u << 2,
    DBW_F_TPS_RANGE = 1u << 3,
    DBW_F_TPS_PAIR  = 1u << 4,
    DBW_F_REF       = 1u << 5,
    DBW_F_CURRENT   = 1u << 6,
    DBW_F_DRIVER    = 1u << 7,
    DBW_F_PERMIT    = 1u << 8,
    DBW_F_CAN       = 1u << 9,
    DBW_F_TRACK     = 1u << 10,
    DBW_F_CAL       = 1u << 11,
    DBW_F_DEADLINE  = 1u << 12,
    DBW_F_WATCHDOG  = 1u << 13,
    DBW_F_STORAGE   = 1u << 14,
};

typedef struct {
    uint16_t zero, full;
} DbwTrack;

typedef struct {
    DbwTrack sensor[4]; /* APP1, APP2, TPS1, TPS2. */
    uint16_t curve[DBW_POINTS];
    uint16_t kp, ki, kd;
    uint16_t duty_limit, target_limit, current_limit;
    uint8_t mode, reverse;
} DbwConfig;

typedef struct {
    uint16_t raw[4], current, reference[2];
    bool adc_ok, permit, run, bench, brake_released, bridge_fault, can_fault;
} DbwInputs;

typedef struct {
    uint16_t target;
    uint32_t received;
    uint8_t counter, good;
    bool enabled;
} DbwCan;

typedef struct {
    DbwConfig cfg, calibrated;
    DbwCan can;
    DbwState state;
    uint32_t fault, observed;
    uint16_t position[4], pedal, throttle, target;
    uint16_t stable[4], stable_ms, track_ms, healthy_ms;
    uint16_t cal_raw[2], cal_age, cal_stable, cal_origin;
    int16_t duty, previous_tps;
    int32_t integral, velocity;
    uint8_t calibration;
    bool saw_off, committed, dirty, cal_result, powered, actual_power, motor_image;
} Dbw;

void dbw_defaults(DbwConfig *cfg);
bool dbw_config_valid(const DbwConfig *cfg);
bool dbw_tracks_valid(const DbwTrack tracks[2]);
void dbw_pack_config(const DbwConfig *cfg, uint8_t page[DBW_PAGE_BYTES]);
void dbw_unpack_config(DbwConfig *cfg, const uint8_t page[DBW_PAGE_BYTES]);
uint16_t dbw_curve(const DbwConfig *cfg, uint16_t pedal);
uint32_t dbw_crc32(const uint8_t *p, size_t length);
uint16_t dbw_get16(const uint8_t *p);
uint32_t dbw_get32(const uint8_t *p);
void dbw_put16(uint8_t *p, uint16_t value);
void dbw_put32(uint8_t *p, uint32_t value);
uint8_t dbw_can_crc(uint16_t id, const uint8_t bytes[7]);
bool dbw_can_command(DbwCan *can, const uint8_t bytes[8], uint32_t now);
bool dbw_can_ready(const DbwCan *can, uint32_t now);
void dbw_can_feedback(const Dbw *dbw, uint8_t counter, uint8_t state[8], uint8_t diag[8]);
void dbw_install(Dbw *dbw, const DbwConfig *cfg, uint8_t flags);
void dbw_trip(Dbw *dbw, uint32_t fault);
void dbw_tick(Dbw *dbw, const DbwInputs *in, uint32_t now);
bool dbw_start_calibration(Dbw *dbw, const DbwInputs *in);
bool dbw_capture_allowed(const Dbw *dbw, const DbwInputs *in);

#endif
