#ifndef F446_BOARD_H
#define F446_BOARD_H

#include "service.h"

bool board_init(void);
bool board_watchdog_reset(void);
void board_watchdog_start(void);
void board_heartbeat(bool feed);
uint32_t board_time(void);
void board_wait(uint32_t previous);
void board_inputs(DbwInputs *in);
bool board_motor(bool enabled, int16_t duty);
void board_motor_stop(void);
bool board_can_receive(DbwCan *can, uint32_t now);
void board_can_send(const Dbw *dbw, uint8_t counter);
bool board_fram_read(void *context, uint16_t address, uint8_t *data, size_t length);
bool board_fram_write(void *context, uint16_t address, const uint8_t *data, size_t length);
bool board_fram_detect(void);
bool board_uart_read(uint8_t *byte);
bool board_uart_error(void);
bool board_uart_send(const uint8_t *data, size_t length);

#endif
