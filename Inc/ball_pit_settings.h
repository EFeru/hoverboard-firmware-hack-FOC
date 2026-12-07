#ifndef BALL_PIT_SETTINGS_H
#define BALL_PIT_SETTINGS_H

#include <stdbool.h>
#include <stdint.h>

// GD32F103RC, EFeru 4f141cb single-pair USART image. Offsets are bytes from flash base.
enum {
  BALL_PIT_FLASH_KIB = 256, BALL_PIT_PAGE_BYTES = 2048,
  BALL_PIT_PAGE0 = 0x10000, BALL_PIT_LEGACY_ERASE1 = 0x18000,
  BALL_PIT_HEADER1 = 0x20000, BALL_PIT_JOURNAL1 = 0x30000,
  BALL_PIT_UART_TYPE = 2, BALL_PIT_UART_MAX = 1000
};
#define BALL_PIT_UART_AXIS BALL_PIT_UART_TYPE, -BALL_PIT_UART_MAX, 0, BALL_PIT_UART_MAX, 0

typedef struct {
  int16_t current_q4, speed_q4;
} BallPitSettings;

typedef struct {
  uint16_t key, allow_empty;
} BallPitPolicy;

// Supply compiled ceilings. Replace them only after the entire store has been accepted.
bool ball_pit_read_settings(const volatile uint16_t *flash, unsigned flash_kib,
                            const BallPitPolicy *policy, BallPitSettings *limits);
#endif
