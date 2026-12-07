#include "wheel_limits.h"

#define FULL_COMMAND 1000
#define SPEED_CAP_Q4 (16 * BALL_PIT_MAX_RPM)
#define RATE_Q4_PER_S (16 * BALL_PIT_RAMP_RPM_PER_S)

_Static_assert(BALL_PIT_MAX_RPM > 0 && BALL_PIT_MAX_RPM <= 2047, "RPM cap must fit signed Q4");
_Static_assert(BALL_PIT_RAMP_RPM_PER_S > 0 && BALL_PIT_RAMP_RPM_PER_S <= 2047, "invalid ramp rate");

// Same signed rounding as the generated FOC speed conversion (BLDC_controller.c).
static int target_q4(int command, uint16_t gain) {
  return (command * gain) >> 8;
}

bool wheel_limits_init(WheelLimits *limits, int16_t left_scale_q4, int16_t right_scale_q4) {
  *limits = (WheelLimits){0};
  if (left_scale_q4 <= 0 || right_scale_q4 <= 0) return false;
  limits->left_gain = (left_scale_q4 * 32) / 125;
  limits->right_gain = (right_scale_q4 * 32) / 125;
  if (!limits->left_gain || !limits->right_gain) return false;

  // Adjacent commands differ by at most ceil(gain / 256) units of 1/16 RPM.
  unsigned max_gain = limits->left_gain > limits->right_gain ? limits->left_gain : limits->right_gain;
  unsigned gap_q4 = (max_gain + 255) / 256;
  if (gap_q4 > SPEED_CAP_Q4) return false;
  limits->period_ms = (gap_q4 * 1000 + RATE_Q4_PER_S - 1) / RATE_Q4_PER_S;
  return true;
}

static int16_t advance_wheel(int previous, int request, uint16_t gain, int budget_q4) {
  if (request > FULL_COMMAND) request = FULL_COMMAND;
  if (request < -FULL_COMMAND) request = -FULL_COMMAND;
  if (previous * request < 0) request = 0;  // publish neutral on every normal reversal

  int direction = request < previous ? -1 : 1;
  int bound_q4 = direction * target_q4(previous, gain) + budget_q4;
  if (bound_q4 > SPEED_CAP_Q4) bound_q4 = SPEED_CAP_Q4;

  // Find the farthest encoded command toward the request within both RPM bounds.
  // The conversion is monotone, including its plateaus and unequal step sizes.
  int low = 0;
  int high = direction * (request - previous);
  while (low < high) {
    int step = (low + high + 1) / 2;
    int candidate = previous + direction * step;
    if (direction * target_q4(candidate, gain) <= bound_q4) {
      low = step;
    } else {
      high = step - 1;
    }
  }
  int command = previous + direction * low;
  return target_q4(command, gain) == 0 ? 0 : command;
}

void wheel_limits_update(WheelLimits *limits, uint32_t now_ms, bool drive,
                         int16_t left_request, int16_t right_request) {
  if (!drive || !limits->period_ms || !limits->driving) {
    limits->left_command = 0;
    limits->right_command = 0;
    limits->last_step_ms = now_ms;
    limits->driving = drive && limits->period_ms != 0;
    return;
  }
  if (now_ms - limits->last_step_ms < limits->period_ms) return;

  // Spend one period, even after a late loop. Discard elapsed time while parked.
  int budget_q4 = limits->period_ms * RATE_Q4_PER_S / 1000;
  limits->left_command = advance_wheel(limits->left_command, left_request, limits->left_gain, budget_q4);
  limits->right_command = advance_wheel(limits->right_command, right_request, limits->right_gain, budget_q4);
  limits->last_step_ms = now_ms;
}
