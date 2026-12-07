#include "wheel_limits.h"

#include <assert.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>

// Independent oracle: the signed speed-mode conversion in BLDC_controller_step.
static int target_q4(int command, int scale_q4) {
  int gain = (scale_q4 * 32) / 125;
  return (gain * (command * 16)) >> 12;
}

static int reachable_target(int request, int scale_q4) {
  int command = request > 1000 ? 1000 : request < -1000 ? -1000 : request;
  while (abs(target_q4(command, scale_q4)) > BALL_PIT_MAX_RPM * 16) {
    command += command > 0 ? -1 : 1;
  }
  return target_q4(command, scale_q4);
}

static void check_step(int before, int after, int goal, uint32_t elapsed_ms) {
  assert(abs(after) <= BALL_PIT_MAX_RPM * 16);
  assert((unsigned)abs(after - before) * 1000 <= BALL_PIT_RAMP_RPM_PER_S * 16 * elapsed_ms);
  assert(before * after >= 0);
  if (before != goal) {
    assert(abs(after - goal) < abs(before - goal));
  } else {
    assert(after == before);
  }
}

static void drive_sequence(int left_scale, int right_scale) {
  WheelLimits limits;
  assert(wheel_limits_init(&limits, left_scale, right_scale));
  // Signed motor requests for straight travel, each pivot, reversal, and neutral.
  const int requests[][2] = {{1000,-1000}, {1000,1000}, {-1000,-1000},
                             {INT16_MIN,INT16_MAX}, {191,-73}, {0,0}};
  uint32_t now = UINT32_MAX - 5;
  wheel_limits_update(&limits, now, true, 1000, -1000);
  assert(limits.left_command == 0 && limits.right_command == 0);
  for (unsigned phase = 0; phase < sizeof requests / sizeof requests[0]; ++phase) {
    int left = requests[phase][0], right = requests[phase][1];
    int goal_l = reachable_target(left, left_scale), goal_r = reachable_target(right, right_scale);
    // At least one Q4 unit of progress per due tick across the entire signed range.
    for (int step = 0; step <= 2 * BALL_PIT_MAX_RPM * 16; ++step) {
      int before_l = target_q4(limits.left_command, left_scale);
      int before_r = target_q4(limits.right_command, right_scale);
      // Duplicated and bunched updates must not buy another ramp step.
      for (uint32_t dt = 0; dt < limits.period_ms; ++dt) {
        wheel_limits_update(&limits, now + dt, true, left, right);
        assert(target_q4(limits.left_command, left_scale) == before_l);
        assert(target_q4(limits.right_command, right_scale) == before_r);
      }
      // A late tick gets at most one period of acceleration, including across wrap.
      now += limits.period_ms + (step == 2 ? 60000u : 0u);
      wheel_limits_update(&limits, now, true, left, right);
      int after_l = target_q4(limits.left_command, left_scale);
      int after_r = target_q4(limits.right_command, right_scale);
      check_step(before_l, after_l, goal_l, limits.period_ms);
      check_step(before_r, after_r, goal_r, limits.period_ms);
      assert(after_l != 0 || limits.left_command == 0);
      assert(after_r != 0 || limits.right_command == 0);
      assert(abs(limits.left_command) <= 1000 && abs(limits.right_command) <= 1000);
    }
    assert(target_q4(limits.left_command, left_scale) == goal_l);
    assert(target_q4(limits.right_command, right_scale) == goal_r);
  }
}

int main(void) {
  WheelLimits limits;
  assert(target_q4(1, 1600) == 1 && target_q4(2, 1600) == 3 && target_q4(-1, 1600) == -2);
  drive_sequence(160, 160);        // 10 RPM in Q4
  drive_sequence(1600, 80);        // unequal target steps and a tighter right wheel
  drive_sequence(7, INT16_MAX);    // coarsest/finer command scales, capped in both signs
  assert(wheel_limits_init(&limits, 1600, 80));
  unsigned rate_q4_per_s = 16 * BALL_PIT_RAMP_RPM_PER_S;
  assert(limits.period_ms == (2000 + rate_q4_per_s - 1) / rate_q4_per_s);
  assert(wheel_limits_init(&limits, 160, 160));
  assert(limits.period_ms == (1000 + rate_q4_per_s - 1) / rate_q4_per_s);
  wheel_limits_update(&limits, 100, true, 1000, -1000);
  wheel_limits_update(&limits, 100 + limits.period_ms, true, 1000, -1000);
  assert(limits.left_command > 0 && limits.right_command < 0);
  wheel_limits_update(&limits, 101 + limits.period_ms, false, 1000, -1000);
  assert(limits.left_command == 0 && limits.right_command == 0);
  wheel_limits_update(&limits, 99000, true, 1000, -1000);
  wheel_limits_update(&limits, 99000 + limits.period_ms - 1, true, 1000, -1000);
  assert(limits.left_command == 0 && limits.right_command == 0);
  wheel_limits_update(&limits, 99000 + limits.period_ms, true, 1000, -1000);
  assert(limits.left_command > 0 && limits.right_command < 0);
  assert(!wheel_limits_init(&limits, 0, 160));
  assert(!wheel_limits_init(&limits, 160, -1));
  assert(!wheel_limits_init(&limits, 160, 3)); // gain rounds to zero
  wheel_limits_update(&limits, 0, true, 1000, 1000);
  wheel_limits_update(&limits, 99999, true, 1000, 1000);
  assert(limits.left_command == 0 && limits.right_command == 0);
  puts("Wheel ramp, reachable targets, cap, reversals, timing and reset passed.");
  return 0;
}
