#include "wheel_limits.h"

#include <stdlib.h>
#include <string.h>

// The controller accepts sixteenths of an RPM. Retain three decimal places below that
// resolution while shaping the trajectory so small jerk steps accumulate at low speeds.
enum { SUB_Q4 = 1000, UNITS_PER_RPM = 16 * SUB_Q4, FULL = 1000, REMOTE_REVERSE = 500 };
_Static_assert(BALL_PIT_TRACK_MM > 0 && BALL_PIT_TRACK_MM <= 65535, "invalid drive track");
_Static_assert(BRAKE_SAMPLES * WHEEL_TICK_MS == BRAKE_RISE_MS, "non-integral braking window");

static int min_int(int a, int b) { return a < b ? a : b; }
static int clamp(int x, int lo, int hi) { return x < lo ? lo : x > hi ? hi : x; }

bool wheel_limits_init(WheelLimits *l, int16_t left, int16_t right) {
  *l = (WheelLimits){0};
  if (left <= 0 || right <= 0 || left > BALL_PIT_FORWARD_Q4 || right > BALL_PIT_FORWARD_Q4) return false;
  l->gain[0] = left * 32 / 125;
  l->gain[1] = right * 32 / 125;
  // With these scales every Q4 speed through this symmetric ceiling is encodable on both motors.
  int gain = min_int(l->gain[0], l->gain[1]);
  l->forward_q4 = FULL * gain / 256;
  l->reverse_q4 = min_int(l->forward_q4, (int)(BALL_PIT_REVERSE_KMH * 16 / (3.6 * WHEEL_MPS_PER_RPM)));
  // Half of the differential wheel RPM = yaw (deg/s) × track / (6 × tyre diameter).
  l->pivot_q4 = min_int(l->reverse_q4, (int)(16 * BALL_PIT_TURN_DEG_S * BALL_PIT_TRACK_MM / (6 * BALL_PIT_TYRE_MM)));
  return l->forward_q4 > 0;
}

int16_t wheel_motor_command(int target_q4, unsigned gain) {
  if (!target_q4 || !gain) return 0;
  // ceil(target × 256 / gain) inverts the controller's signed arithmetic right shift.
  return (target_q4 * 256 + (target_q4 > 0 ? (int)gain - 1 : 0)) / (int)gain;
}

static void mix_targets(WheelLimits *l, int steer, int speed) {
  int yaw = clamp(steer, -FULL, FULL) * l->pivot_q4 / FULL;
  // The existing ESP32 sends -500 at full reverse. Preserve proportional throttle below it.
  int straight = speed < 0 ? clamp(speed, -REMOTE_REVERSE, 0) * l->reverse_q4 / REMOTE_REVERSE
                           : clamp(speed, 0, FULL) * l->forward_q4 / FULL;
  straight = clamp(straight, -l->reverse_q4 + abs(yaw), l->forward_q4 - abs(yaw));
  l->request_q4[0] = straight + yaw;
  l->request_q4[1] = straight - yaw;
}

void wheel_limits_update(WheelLimits *l, uint32_t now, bool drive,
                         int16_t steer, int16_t speed, bool hard_stop) {
  if (!drive || !l->forward_q4) {
    if (l->driving) memset(&l->ramp, 0, sizeof l->ramp);
    l->driving = false;
    l->request_q4[0] = l->request_q4[1] = l->output_q4[0] = l->output_q4[1] = 0;
    return;
  }
  WheelRamp *r = &l->ramp;
  if (hard_stop) r->hard_stop = true;
  mix_targets(l, steer, speed);
  // Bring both wheels to rest before reversing an occupied wheel's direction.
  if (r->hard_stop || (int64_t)l->request_q4[0] * r->sum[0] < 0 ||
                      (int64_t)l->request_q4[1] * r->sum[1] < 0)
    l->request_q4[0] = l->request_q4[1] = 0;
  if (!l->driving) {
    l->driving = true;
    l->last_step_ms = now;
    return;
  }
  if (now - l->last_step_ms < WHEEL_TICK_MS) return;
  l->last_step_ms = now;  // A missed tick cannot buy a larger jump.

  const int accel = BALL_PIT_ACCEL_RPM_S * UNITS_PER_RPM * WHEEL_TICK_MS / 1000;
  const int normal = (int)(BALL_PIT_NORMAL_DECEL / WHEEL_MPS_PER_RPM * UNITS_PER_RPM * WHEEL_TICK_MS / 1000);
  const int hard = (int)(BALL_PIT_HARD_DECEL / WHEEL_MPS_PER_RPM * UNITS_PER_RPM * WHEEL_TICK_MS / 1000);
  int brake = r->hard_stop ? hard : normal;
  unsigned previous = (r->head + BRAKE_SAMPLES - 1) % BRAKE_SAMPLES;
  int delta[2], numerator = 1, denominator = 1;
  for (unsigned w = 0; w < 2; ++w) {
    int raw = r->history[previous][w];
    delta[w] = l->request_q4[w] * SUB_Q4 - raw;
    if (!delta[w]) continue;
    int direction = delta[w] > 0 ? 1 : -1;
    int budget = direction * raw < 0 ? brake : accel;
    // The change in slope of a moving average is (new step - departing step) / N.
    // Bound that difference even across throttle changes and a normal-to-hard escalation.
    int old_step = r->history[r->head][w] - r->retired[w];
    budget = clamp(brake + direction * old_step, 0, budget);
    // One fraction for the pair keeps every intermediate point inside the yaw envelope.
    if ((int64_t)budget * denominator < (int64_t)numerator * abs(delta[w])) {
      numerator = budget;
      denominator = abs(delta[w]);
    }
  }
  for (unsigned w = 0; w < 2; ++w) {
    int next = r->history[previous][w] + (int64_t)delta[w] * numerator / denominator;
    r->retired[w] = r->history[r->head][w];
    r->history[r->head][w] = next;
    r->sum[w] += next - r->retired[w];
    l->output_q4[w] = r->sum[w] / (BRAKE_SAMPLES * SUB_Q4);
  }
  r->head = (r->head + 1) % BRAKE_SAMPLES;
  // Keep the hard envelope through the final change of slope back to standstill.
  if (!r->sum[0] && !r->sum[1] && !r->retired[0] && !r->retired[1] && !hard_stop)
    r->hard_stop = false;
}
