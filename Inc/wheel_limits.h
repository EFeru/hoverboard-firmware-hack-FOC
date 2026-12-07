#ifndef WHEEL_LIMITS_H
#define WHEEL_LIMITS_H

#include <stdbool.h>
#include <stdint.h>

#define BALL_PIT_MAX_RPM        10
#define BALL_PIT_RAMP_RPM_PER_S  5

typedef struct {
  int16_t left_command;
  int16_t right_command;
  uint16_t left_gain;
  uint16_t right_gain;
  uint32_t period_ms;
  uint32_t last_step_ms;
  bool driving;
} WheelLimits;

// Use the two FOC controllers' installed n_max values (sixteenths of an RPM).
bool wheel_limits_init(WheelLimits *limits, int16_t left_scale_q4, int16_t right_scale_q4);

// Requests and outputs are signed motor commands, after mixing and direction inversion.
void wheel_limits_update(WheelLimits *limits, uint32_t now_ms, bool drive,
                         int16_t left_request, int16_t right_request);

#endif
