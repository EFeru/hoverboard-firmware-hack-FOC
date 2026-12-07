#ifndef WHEEL_LIMITS_H
#define WHEEL_LIMITS_H

#include <stdbool.h>
#include <stdint.h>

// Track is a lower bound on the centre-to-centre distance of the two driven tyres.
// The proposed outboard hubs straddle a 1 m deck. Override for a narrower layout.
#ifndef BALL_PIT_TRACK_MM
#define BALL_PIT_TRACK_MM 1000
#endif
#define BALL_PIT_TYRE_MM 254
#define BALL_PIT_FORWARD_KMH 2.5
#define BALL_PIT_REVERSE_KMH 0.5
#define BALL_PIT_TURN_DEG_S 3.8
#define BALL_PIT_ACCEL_RPM_S 5
#define BALL_PIT_NORMAL_DECEL 0.40   // m/s²
#define BALL_PIT_HARD_DECEL   0.60   // m/s²
// Both profiles reach peak braking in 0.8 s: 0.50 and 0.75 m/s³ respectively.
enum { WHEEL_TICK_MS = 25, BRAKE_RISE_MS = 800, BRAKE_SAMPLES = BRAKE_RISE_MS / WHEEL_TICK_MS };
#define WHEEL_MPS_PER_RPM (3.141592653589793 * BALL_PIT_TYRE_MM / 60000.0)
#define BALL_PIT_FORWARD_Q4 ((int)(BALL_PIT_FORWARD_KMH * 16 / (3.6 * WHEEL_MPS_PER_RPM)))

typedef struct {
  int32_t history[BRAKE_SAMPLES][2], sum[2], retired[2];
  unsigned head;
  bool hard_stop;
} WheelRamp;

typedef struct {
  WheelRamp ramp;
  uint16_t gain[2];
  int16_t forward_q4, reverse_q4, pivot_q4;
  int16_t request_q4[2], output_q4[2];  // left, right; positive moves the vehicle forward
  uint32_t last_step_ms;
  bool driving;
} WheelLimits;

bool wheel_limits_init(WheelLimits *limits, int16_t left_scale_q4, int16_t right_scale_q4);
void wheel_limits_update(WheelLimits *limits, uint32_t now_ms, bool drive,
                         int16_t steer, int16_t speed, bool hard_stop);
// Encode an exact signed Q4 speed for the generated FOC controller, after motor polarity.
int16_t wheel_motor_command(int target_q4, unsigned gain);

#endif
