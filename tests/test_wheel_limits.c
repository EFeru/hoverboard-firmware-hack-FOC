#include "wheel_limits.h"

#include <assert.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

// Numerical oracle uses SI units and the actual generated FOC input conversion.
static const double metres_per_rpm = 3.141592653589793 * 0.254 / 60.0;
static const double dt = 0.025;
static int foc(int command, int nmax) { return ((nmax * 32 / 125) * command * 16) >> 12; }

typedef struct {
  WheelLimits l;
  uint32_t now;
  double prev[2], rate[2];
  int scale[2];
} Rig;

static Rig rig(int left, int right) {
  Rig m = {.now = UINT32_MAX - 100, .scale = {left, right}};
  assert(wheel_limits_init(&m.l, left, right));
  wheel_limits_update(&m.l, m.now, true, 0, 0, false);
  return m;
}

static void tick(Rig *m, int steer, int speed, bool hard) {
  bool urgent = hard || m->l.ramp.hard_stop;
  m->now += 25;
  wheel_limits_update(&m->l, m->now, true, steer, speed, hard);
  double left = m->l.output_q4[0] / 16.0, right = m->l.output_q4[1] / 16.0;
  assert(fabs(left - right) * 3.0 * 254 / BALL_PIT_TRACK_MM <= 3.8);
  for (int w = 0; w < 2; ++w) {
    double rpm = m->l.ramp.sum[w] / (32.0 * 16000);
    int q4 = m->l.output_q4[w];
    double kmh = q4 / 16.0 * metres_per_rpm * 3.6;
    assert(kmh >= -0.5 && kmh <= 2.5);
    int polarity = w ? -1 : 1;
    int command = wheel_motor_command(q4 * polarity, m->l.gain[w]);
    assert(abs(command) <= 1000 && foc(command, m->scale[w]) == polarity * q4);
    assert(fabs(q4 / 16.0 - rpm) < 1 / 16.0 && (q4 || !command));
    assert(fabs(rpm) - fabs(m->prev[w]) <= 5 * dt + 1e-8);
    double rate = (rpm - m->prev[w]) * metres_per_rpm / dt;
    assert(fabs(rate) <= (urgent ? 0.60 : 0.40) + 1e-8);
    assert(fabs(rate - m->rate[w]) / dt <= (urgent ? 0.75 : 0.50) + 1e-8);
    m->prev[w] = rpm;
    m->rate[w] = rate;
  }
}

static void hold(Rig *m, int steer, int speed, int ticks) {
  while (ticks--) tick(m, steer, speed, false);
}

static void limits_and_transitions(void) {
  Rig m = rig(835, 835);
  hold(&m, 0, INT16_MAX, 520);
  assert(m.l.output_q4[0] == m.l.output_q4[1] && m.l.output_q4[0] >= 52*16);
  hold(&m, 0, INT16_MIN, 360);
  assert(m.l.output_q4[0] == m.l.output_q4[1] && m.l.output_q4[0] == -167);
  hold(&m, 0, -250, 160);  // Half of the existing remote's reverse range.
  assert(m.l.output_q4[0] == -83 && m.l.output_q4[1] == -83);
  hold(&m, 0, -500, 160);
  assert(m.l.output_q4[0] == -167 && m.l.output_q4[1] == -167);
  hold(&m, 1000, 0, 180);
  assert(m.l.output_q4[0] == -m.l.output_q4[1] && m.l.output_q4[0] == m.l.pivot_q4);
  assert(m.l.pivot_q4 == (int)(16 * 3.8 * BALL_PIT_TRACK_MM / (6 * 254)));
  hold(&m, -1000, 0, 180);
  assert(m.l.output_q4[0] == -m.l.pivot_q4 && m.l.output_q4[1] == m.l.pivot_q4);
  hold(&m, 1000, 1000, 600);
  assert(m.l.output_q4[0] == m.l.forward_q4 && m.l.output_q4[1] < m.l.output_q4[0]);
  hold(&m, -1000, -1000, 500);
  assert(m.l.output_q4[0] == -m.l.reverse_q4);
  hold(&m, 0, 0, 160);
  assert(!m.l.output_q4[0] && !m.l.output_q4[1]);

  m = rig(160, 80);  // Tighter donor and unequal native controller scales.
  hold(&m, 0, 1000, 160);
  assert(m.l.output_q4[0] == m.l.output_q4[1] && m.l.output_q4[0] <= 80);
  assert(m.l.output_q4[0] > 64);
}

static void stopping_profile(bool hard) {
  Rig m = rig(835, 835);
  hold(&m, 0, 1000, 520);
  double previous = m.l.output_q4[0] * metres_per_rpm / 16;
  double distance = 0, peak = 0, elapsed = 0;
  for (int n = 0; n < 180; ++n) {
    // Even an immediate subsequent live drive request cannot downgrade an urgent stop in flight.
    tick(&m, 0, hard && n ? 1000 : 0, hard && n == 0);
    double current = m.l.output_q4[0] * metres_per_rpm / 16;
    assert(current <= previous && current >= 0);
    distance += dt * (current + previous) / 2;
    elapsed += dt;
    peak = fmax(peak, -m.rate[0]);
    previous = current;
    if (!m.l.ramp.sum[0]) break;
  }
  assert(!m.l.ramp.sum[0] && !m.l.ramp.sum[1]);
  assert(fabs(peak - (hard ? 0.60 : 0.40)) < 0.002);
  assert(fabs(distance - (hard ? 0.68 : 0.88)) < 0.025);
  assert(fabs(elapsed - (hard ? 1.96 : 2.54)) < 0.06);
  printf("%s stop at full forward command: %.3f m, %.3f s, peak %.3f m/s²\n",
         hard ? "Hard" : "Normal", distance, elapsed, peak);
}

static void timing_and_faults(void) {
  Rig m = rig(835, 835);
  hold(&m, 0, 1000, 230);
  WheelLimits on_time = m.l;
  // Duplicate updates and a delayed control loop cannot earn extra command movement.
  wheel_limits_update(&m.l, m.now + 24, true, 0, 1000, false);
  assert(m.l.ramp.head == on_time.ramp.head);
  wheel_limits_update(&m.l, m.now + 60000, true, 0, 1000, false);
  wheel_limits_update(&on_time, m.now + 25, true, 0, 1000, false);
  assert(m.l.ramp.sum[0] == on_time.ramp.sum[0]);
  // Disable while braking bypasses both profiles. No filtered history on restart.
  wheel_limits_update(&m.l, m.now + 60025, true, 0, 0, true);
  wheel_limits_update(&m.l, m.now + 60026, false, 0, 1000, true);
  assert(!m.l.driving && !m.l.output_q4[0] && !m.l.output_q4[1] && !m.l.ramp.sum[0]);
  wheel_limits_update(&m.l, m.now + 90000, true, 0, 1000, false);
  assert(!m.l.output_q4[0] && !m.l.ramp.hard_stop);
  for (int i = 0; i < 2; ++i) {
    WheelLimits bad;
    assert(!wheel_limits_init(&bad, i ? 836 : 3, 835));
    wheel_limits_update(&bad, 0, true, 1000, 1000, false);
    assert(!bad.driving && !bad.output_q4[0]);
  }
}

static void changing_targets(void) {
  Rig m = rig(835, 835);
  unsigned random = 341;
  // Overlapping and repeated commands, acceleration into braking, signed changes and near-zero targets.
  for (int n = 0; n < 2500; ++n) {
    random = random * 1664525u + 1013904223u;
    int speed = (int)(random % 2001) - 1000;
    int steer = (int)(random >> 16) % 2001 - 1000;
    for (unsigned i = 0; i <= (random >> 24) % 70; ++i)
      tick(&m, steer, speed, n % 23 == 0 && i < 8);
  }
  hold(&m, 0, 1000, 650);
  hold(&m, 0, 0, 16);
  for (int n = 0; n < 120; ++n) tick(&m, 0, 0, true); // escalate midway without restarting the ramp
  assert(!m.l.output_q4[0] && !m.l.output_q4[1]);
}

int main(void) {
  limits_and_transitions();
  stopping_profile(false);
  stopping_profile(true);
  timing_and_faults();
  changing_targets();
  puts("Forward, reverse, yaw, acceleration, jerk, UART-stop latch and reset checks passed.");
  return 0;
}
