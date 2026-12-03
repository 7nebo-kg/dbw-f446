#include "f446.h"

static Dbw dbw;
static DbwService service;
static DbwInputs inputs;
static DbwStore store = {.read = board_fram_read, .write = board_fram_write};

static void service_uart(uint32_t now)
{
    if (board_uart_error()) {
        dbw_service_reset_rx(&service);
    }
    for (unsigned i = 0; i < 24; ++i) {
        uint8_t byte, reply[DBW_SERIAL_FRAME];
        if (!board_uart_read(&byte)) {
            return;
        }
        size_t length = dbw_service_byte(&service, &dbw, &inputs, &store, now, byte, reply);
        if (length != 0) {
            /* A congested tuning link must never hold the control loop. */
            (void)board_uart_send(reply, length);
            return;
        }
    }
}

int main(void)
{
    if (!board_init()) {
        board_motor_stop();
        for (;;) {
            board_wait(board_time());
        }
    }
    bool watchdog_reset = board_watchdog_reset();
    board_watchdog_start();
    dbw.motor_image = DBW_ENABLE_MOTOR != 0;
    dbw_defaults(&dbw.cfg);
    uint32_t start = board_time();
    while (board_time() - start < 2u) {
        board_wait(board_time());
    }
    DbwConfig config;
    uint8_t flags;
    DbwStoreResult loaded = board_fram_detect() ? dbw_load(&store, &config, &flags) : DBW_STORE_ERROR;
    if (loaded == DBW_STORE_VALID) {
        dbw_install(&dbw, &config, flags);
    } else if (loaded == DBW_STORE_ERROR) {
        dbw_trip(&dbw, DBW_F_STORAGE);
    }
    if (watchdog_reset) {
        dbw_trip(&dbw, DBW_F_WATCHDOG);
    }
    dbw_service_sync(&service, &dbw);
    uint32_t last = board_time(), last_can = last;
    uint8_t counter = 0;
    for (;;) {
        board_wait(last);
        uint32_t now = board_time();
        if (now == last) {
            continue;
        }
        bool was_active = dbw.powered || dbw.state == DBW_CAL_CLOSE || dbw.state == DBW_CAL_OPEN;
        if (now - last != 1u) {
            board_motor_stop();
            dbw.saw_off = false;
            dbw.healthy_ms = 0;
            if (was_active) {
                dbw_trip(&dbw, DBW_F_DEADLINE);
            }
        }
        last = now;
        board_inputs(&inputs);
        inputs.can_fault = !board_can_receive(&dbw.can, now);
        dbw_tick(&dbw, &inputs, now);
        int16_t duty = dbw.cfg.reverse ? (int16_t)-dbw.duty : dbw.duty;
        dbw.actual_power = board_motor(dbw.powered, duty);
        if (now - last_can >= 20u) {
            board_can_send(&dbw, counter++);
            last_can = now;
        }
        service_uart(now);
        if (board_time() != now && (was_active || dbw.powered)) {
            board_motor_stop();
            dbw.actual_power = false;
            dbw_trip(&dbw, DBW_F_DEADLINE);
        }
        board_heartbeat(!(dbw.fault & DBW_F_DEADLINE));
    }
}
