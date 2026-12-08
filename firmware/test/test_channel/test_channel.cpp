// Channel core + sim plant at 1 kHz (PLAN-phase-3.md, Step 1, P3-T2 acceptance).
#include <unity.h>

#include <cmath>
#include <cstdio>

#include "channel/Channel.h"
#include "channel/PidController.h"
#include "channel/Trajectory.h"
#include "sim/SimAxis.h"

using namespace robosim;

namespace {

constexpr float kDt = 0.001f;  // 1 kHz control loop
constexpr float kVel = 6.0f;   // default limits (FakeDevice's)
constexpr float kAcc = 30.0f;

void run(SimAxis& a, float seconds) {
  const int n = static_cast<int>(std::lround(seconds / kDt));
  for (int i = 0; i < n; ++i) {
    a.tick(kDt);
  }
}

void enableAt(SimAxis& a) {
  a.channel.begin();
  TEST_ASSERT_EQUAL(Result::Ok, a.channel.enable());
}

/// Run until the trajectory is at the given speed (velocity mode), up to 2 s.
void runUntilSpeed(SimAxis& a, float v) {
  for (int i = 0; i < 2000 && std::fabs(a.channel.setpointVelocity() - v) > 1e-4f; ++i) {
    a.tick(kDt);
  }
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, v, a.channel.setpointVelocity());
}

/// Settling time of a rest-to-rest move to `target` within `band`: the time
/// after which |measured − target| stays within band, over `horizon` seconds.
float settleTime(SimAxis& a, float target, float band, float horizon, float* max_speed) {
  const int n = static_cast<int>(std::lround(horizon / kDt));
  float last_out = 0.0f;
  float vmax = 0.0f;
  for (int i = 1; i <= n; ++i) {
    a.tick(kDt);
    if (std::fabs(a.channel.position() - target) > band) {
      last_out = i * kDt;
    }
    vmax = std::fmax(vmax, std::fabs(a.channel.velocity()));
  }
  if (max_speed) {
    *max_speed = vmax;
  }
  return last_out;
}

}  // namespace

void setUp() {}
void tearDown() {}

// ---------------------------------------------------------------------------
// Acceptance: step response and velocity limit

void checkStep(float from, float to) {
  SimAxis a(SimMotor::kDefaultMaxOutput, from);
  enableAt(a);
  TEST_ASSERT_EQUAL(Result::Ok, a.channel.setPosition(to));
  const float predicted = Trajectory::moveTime(to - from, kVel, kAcc);
  float vmax = 0.0f;
  const float settled = settleTime(a, to, 0.02f * std::fabs(to - from), predicted + 1.0f, &vmax);
  std::printf("step %.2f -> %.2f rad: settled (2 %%) in %.4f s, trapezoid %.4f s (+10 %% = %.4f), "
              "max |vel| %.4f rad/s (limit %.1f)\n",
              from, to, settled, predicted, 1.1f * predicted, vmax, kVel);
  TEST_ASSERT_TRUE(settled <= 1.1f * predicted);
  TEST_ASSERT_TRUE(vmax <= 1.01f * kVel);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, to, a.channel.position());
  TEST_ASSERT_EQUAL(Fault::None, a.channel.fault());
}

void test_step_1rad_settles_in_trapezoid_time() { checkStep(0.0f, 1.0f); }
void test_step_long_move_with_cruise_settles() { checkStep(0.5f, -3.0f); }

void test_velocity_never_exceeds_limit() {
  SimAxis a;
  enableAt(a);
  float vmax = 0.0f;
  float sp_vmax = 0.0f;
  float amax = 0.0f;
  TEST_ASSERT_EQUAL(Result::Ok, a.channel.setPosition(6.0f));
  for (int i = 0; i < 2500; ++i) {
    a.tick(kDt);
    if (i == 400) {  // retarget mid-move, the other way
      TEST_ASSERT_EQUAL(Result::Ok, a.channel.setPosition(-5.0f));
    }
    vmax = std::fmax(vmax, std::fabs(a.channel.velocity()));
    sp_vmax = std::fmax(sp_vmax, std::fabs(a.channel.setpointVelocity()));
  }
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -5.0f, a.channel.position());
  std::printf("6 -> -5 rad retarget: max |vel| %.4f measured, %.4f setpoint (limit %.1f)\n", vmax,
              sp_vmax, kVel);
  TEST_ASSERT_TRUE(vmax <= 1.01f * kVel);
  TEST_ASSERT_TRUE(sp_vmax <= kVel);

  // vel_max caps one move
  TEST_ASSERT_EQUAL(Result::Ok, a.channel.setPosition(0.0f, 2.0f));
  vmax = 0.0f;
  for (int i = 0; i < 4000; ++i) {
    a.tick(kDt);
    vmax = std::fmax(vmax, std::fabs(a.channel.velocity()));
    amax = std::fmax(amax, std::fabs(a.channel.setpointVelocity()));
  }
  TEST_ASSERT_TRUE(vmax <= 1.01f * 2.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, a.channel.position());

  // velocity mode
  TEST_ASSERT_EQUAL(Result::Ok, a.channel.setVelocity(-kVel));
  vmax = 0.0f;
  for (int i = 0; i < 600; ++i) {
    a.tick(kDt);
    vmax = std::fmax(vmax, std::fabs(a.channel.velocity()));
  }
  TEST_ASSERT_TRUE(vmax <= 1.01f * kVel);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -kVel, a.channel.velocity());
}

void test_trajectory_respects_acceleration() {
  Trajectory t;
  t.reset(0.0f);
  t.moveTo(2.0f);
  float amax = 0.0f;
  float arrival = 0.0f;
  for (int i = 0; i < 1500; ++i) {
    const float before = t.velocity();
    t.step(kDt, kVel, kAcc);
    if (i == 300) {
      t.moveTo(-1.0f);
    }
    if (t.velocity() == 0.0f && before != 0.0f && t.position() == t.target()) {
      arrival = std::fmax(arrival, std::fabs(before));  // the last step snaps onto the target
    } else {
      amax = std::fmax(amax, std::fabs(t.acceleration()));
    }
  }
  std::printf("trajectory: max |acc| %.4f (limit %.1f), speed snapped to 0 on arrival %.4f rad/s\n",
              amax, kAcc, arrival);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, -1.0f, t.position());
  TEST_ASSERT_EQUAL(TrajectoryMode::Position, t.mode());
  TEST_ASSERT_EQUAL_FLOAT(0.0f, t.velocity());
  TEST_ASSERT_TRUE(amax <= kAcc * 1.001f);
  TEST_ASSERT_TRUE(arrival <= 2.0f * kAcc * kDt);  // at most two ticks' worth of acc
}

/// The sim plant behaves like FakeDevice's: the same trajectory, followed with
/// a first-order lag of LAG_S. FakeDevice's step() is re-done here in double.
void test_sim_plant_matches_fake_device() {
  SimAxis a;
  enableAt(a);
  a.channel.setPosition(2.0f);
  double sp = 0, sp_vel = 0, pos = 0;
  const double dt = 0.001, lag = 0.02, acc = kAcc, vlim = kVel, target = 2.0;
  double worst = 0;
  for (int i = 0; i < 1000; ++i) {
    // FakeDevice SimChannel.step, position mode
    const double d = target - sp;
    const double want = std::copysign(std::fmin(vlim, std::sqrt(2 * acc * std::fabs(d))), d);
    sp_vel += std::fmax(-acc * dt, std::fmin(acc * dt, want - sp_vel));
    const double step = sp_vel * dt;
    if (std::fabs(d) <= std::fabs(step) + 1e-12 && d * step >= 0) {
      sp = target;
      sp_vel = 0;
    } else {
      sp += step;
    }
    pos += (sp - pos) * (1 - std::exp(-dt / lag));

    a.tick(kDt);
    worst = std::fmax(worst, std::fabs(pos - a.channel.position()));
  }
  std::printf("sim plant vs FakeDevice over a 2 rad move: max |pos diff| %.5f rad\n", worst);
  TEST_ASSERT_TRUE(worst < 5e-3);
}

// ---------------------------------------------------------------------------
// Acceptance: faults

void test_blocked_motor_raises_following_error_and_disables() {
  SimAxis a;
  enableAt(a);
  a.channel.setPosition(3.0f);
  run(a, 0.1f);
  a.motor.setBlocked(true);
  float last_err = 0.0f;
  int ticks = 0;
  while (a.channel.fault() == Fault::None && ticks < 2000) {
    last_err = a.channel.error();
    a.tick(kDt);
    ++ticks;
  }
  std::printf("blocked: FOLLOWING_ERROR after %d ms, last |err| before it %.4f (threshold %.2f)\n",
              ticks, last_err, Channel::kDefaultFollowingErrorLimit);
  TEST_ASSERT_EQUAL(Fault::FollowingError, a.channel.fault());
  TEST_ASSERT_TRUE(std::fabs(last_err) <= Channel::kDefaultFollowingErrorLimit);
  TEST_ASSERT_FALSE(a.channel.enabled());
  TEST_ASSERT_FALSE(a.motor.enabled());
  TEST_ASSERT_EQUAL_FLOAT(0.0f, a.motor.output());
  Fault reported = Fault::None;
  TEST_ASSERT_TRUE(a.channel.takeNewFault(reported));
  TEST_ASSERT_EQUAL(Fault::FollowingError, reported);
  TEST_ASSERT_FALSE(a.channel.takeNewFault(reported));  // reported once
  TEST_ASSERT_EQUAL_STRING("FOLLOWING_ERROR", faultCode(a.channel.fault()));
}

void test_following_error_threshold_is_settable() {
  SimAxis a;
  enableAt(a);
  a.channel.setFollowingErrorLimit(0.05f);
  a.channel.setPosition(1.0f);
  run(a, 0.5f);  // a lag of up to v·LAG_S = 0.12 rad: over 0.05
  TEST_ASSERT_EQUAL(Fault::FollowingError, a.channel.fault());
}

void test_target_outside_limits_refused() {
  SimAxis a;
  enableAt(a);
  Limits lim;
  lim.min = -1.0f;
  lim.max = 2.0f;
  a.channel.disable();
  TEST_ASSERT_EQUAL(Result::Ok, a.channel.configure(lim, StopMode::Decel));
  TEST_ASSERT_EQUAL(Result::Ok, a.channel.enable());
  TEST_ASSERT_EQUAL(Result::Limit, a.channel.setPosition(2.01f));
  TEST_ASSERT_EQUAL(Result::Limit, a.channel.setPosition(-1.5f));
  TEST_ASSERT_EQUAL(Result::Limit, a.channel.setVelocity(kVel + 0.1f));
  TEST_ASSERT_EQUAL(Result::Invalid, a.channel.setPosition(NAN));
  TEST_ASSERT_EQUAL(Result::Invalid, a.channel.setPosition(1.0f, 0.0f));
  TEST_ASSERT_EQUAL(Result::Ok, a.channel.setPosition(2.0f));  // the limit itself is in range
  // A refusal is not a fault: nothing latched, the channel keeps going.
  TEST_ASSERT_EQUAL(Fault::None, a.channel.fault());
  run(a, 1.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 2.0f, a.channel.position());
}

void test_driving_past_a_limit_latches_limit_and_decels() {
  SimAxis a;
  enableAt(a);
  Limits lim;
  lim.min = -1.0f;
  lim.max = 1.0f;
  a.channel.disable();
  a.channel.configure(lim, StopMode::Disable);
  a.channel.enable();
  a.channel.setVelocity(3.0f);
  int ticks = 0;
  while (a.channel.fault() == Fault::None && ticks < 3000) {
    a.tick(kDt);
    ++ticks;
  }
  TEST_ASSERT_EQUAL(Fault::Limit, a.channel.fault());
  TEST_ASSERT_TRUE(a.channel.position() > 1.0f);
  // decel stop (not the configured stop_mode), still enabled
  TEST_ASSERT_TRUE(a.channel.enabled());
  TEST_ASSERT_EQUAL(TrajectoryMode::Decel, a.channel.mode());
  const float sp0 = a.channel.setpoint();
  run(a, 0.5f);
  TEST_ASSERT_EQUAL(TrajectoryMode::Hold, a.channel.mode());
  TEST_ASSERT_TRUE(a.channel.setpoint() - sp0 <= Trajectory::stopDistance(3.0f, kAcc) * 1.01f);
  TEST_ASSERT_EQUAL(Result::Faulted, a.channel.setPosition(0.0f));
  // clear + enable, then the way back is allowed
  a.channel.clearFault();
  TEST_ASSERT_EQUAL(Result::NotEnabled, a.channel.setPosition(0.0f));
  TEST_ASSERT_EQUAL(Result::Ok, a.channel.enable());
  TEST_ASSERT_EQUAL(Result::Ok, a.channel.setPosition(0.0f));
  run(a, 1.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, a.channel.position());
  TEST_ASSERT_EQUAL(Fault::None, a.channel.fault());
}

void test_overspeed_latches_limit() {
  SimAxis a;
  enableAt(a);
  a.motor.setRunaway(kVel * 1.5f);
  run(a, 0.01f);
  TEST_ASSERT_EQUAL(Fault::Limit, a.channel.fault());
}

void test_unhealthy_encoder_latches_encoder_and_disables() {
  SimAxis a;
  enableAt(a);
  a.channel.setPosition(1.0f);
  run(a, 0.1f);
  a.encoder.setHealthy(false);
  a.tick(kDt);
  TEST_ASSERT_EQUAL(Fault::Encoder, a.channel.fault());
  TEST_ASSERT_FALSE(a.channel.enabled());
  TEST_ASSERT_FALSE(a.motor.enabled());
  // stays latched while the encoder is bad, even after a clear
  a.channel.clearFault();
  a.tick(kDt);
  TEST_ASSERT_EQUAL(Fault::Encoder, a.channel.fault());
  TEST_ASSERT_EQUAL(Result::Faulted, a.channel.enable());
  a.encoder.setHealthy(true);
  a.channel.clearFault();
  a.tick(kDt);
  TEST_ASSERT_EQUAL(Result::Ok, a.channel.enable());
}

void test_fault_refuses_motion_until_clear_and_enable() {
  SimAxis a;
  enableAt(a);
  a.channel.setPosition(1.0f);
  run(a, 0.05f);
  a.motor.setBlocked(true);
  run(a, 1.0f);
  TEST_ASSERT_EQUAL(Fault::FollowingError, a.channel.fault());
  a.motor.setBlocked(false);

  TEST_ASSERT_EQUAL(Result::Faulted, a.channel.setPosition(0.5f));
  TEST_ASSERT_EQUAL(Result::Faulted, a.channel.setVelocity(1.0f));
  TEST_ASSERT_EQUAL(Result::Faulted, a.channel.enable());

  a.channel.clearFault();
  TEST_ASSERT_EQUAL(Fault::None, a.channel.fault());
  TEST_ASSERT_TRUE(a.channel.needsEnable());
  TEST_ASSERT_EQUAL(Result::NotEnabled, a.channel.setPosition(0.5f));
  TEST_ASSERT_EQUAL(Result::NotEnabled, a.channel.setVelocity(1.0f));
  run(a, 0.1f);  // nothing moves
  TEST_ASSERT_FALSE(a.motor.enabled());

  TEST_ASSERT_EQUAL(Result::Ok, a.channel.enable());
  TEST_ASSERT_FALSE(a.channel.needsEnable());
  TEST_ASSERT_EQUAL(Result::Ok, a.channel.setPosition(0.5f));
  run(a, 1.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.5f, a.channel.position());
}

void test_raise_fault_actions() {
  // WATCHDOG: the configured stop_mode
  SimAxis a;
  a.channel.begin();
  a.channel.configure(Limits{}, StopMode::Hold);
  a.channel.enable();
  a.channel.setVelocity(2.0f);
  run(a, 0.2f);
  a.channel.raiseFault(Fault::Watchdog);
  TEST_ASSERT_TRUE(a.channel.enabled());
  TEST_ASSERT_EQUAL(TrajectoryMode::Hold, a.channel.mode());
  TEST_ASSERT_EQUAL_STRING("WATCHDOG", faultCode(a.channel.fault()));

  SimAxis b;
  b.channel.begin();
  b.channel.configure(Limits{}, StopMode::Disable);
  b.channel.enable();
  b.channel.raiseFault(Fault::Watchdog);
  TEST_ASSERT_FALSE(b.channel.enabled());

  // a driver fault disables; the first latched code is kept
  SimAxis c;
  enableAt(c);
  c.channel.raiseFault(Fault::Overcurrent);
  c.channel.raiseFault(Fault::Estop);
  TEST_ASSERT_FALSE(c.channel.enabled());
  TEST_ASSERT_EQUAL(Fault::Overcurrent, c.channel.fault());
}

// ---------------------------------------------------------------------------
// Acceptance: stop modes

void test_decel_stop_within_v2_over_2a() {
  SimAxis a;
  enableAt(a);
  a.channel.setVelocity(kVel);
  runUntilSpeed(a, kVel);
  const float sp0 = a.channel.setpoint();
  const float pos0 = a.channel.position();
  a.channel.stop(StopMode::Decel);
  run(a, 1.0f);
  const float dist = a.channel.setpoint() - sp0;
  const float bound = Trajectory::stopDistance(kVel, kAcc);
  std::printf("decel stop from %.1f rad/s: setpoint stopped in %.5f rad, v^2/2a = %.5f rad "
              "(+1 %% = %.5f); the shaft came %.5f rad from where it was\n",
              kVel, dist, bound, bound * 1.01f, a.channel.position() - pos0);
  TEST_ASSERT_TRUE(dist <= bound * 1.01f);
  TEST_ASSERT_TRUE(dist >= bound * 0.95f);  // a real ramp, not a jump
  TEST_ASSERT_EQUAL(TrajectoryMode::Hold, a.channel.mode());
  TEST_ASSERT_TRUE(a.channel.enabled());
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, a.channel.setpoint(), a.channel.position());

  // from the cruise of a position move, the other way
  TEST_ASSERT_EQUAL(Result::Ok, a.channel.setPosition(-6.0f));
  run(a, 0.6f);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -kVel, a.channel.setpointVelocity());
  const float sp1 = a.channel.setpoint();
  a.channel.stop(StopMode::Decel);
  run(a, 1.0f);
  TEST_ASSERT_TRUE(sp1 - a.channel.setpoint() <= bound * 1.01f);
}

void test_hold_stop_freezes_setpoint() {
  SimAxis a;
  enableAt(a);
  a.channel.setVelocity(4.0f);
  runUntilSpeed(a, 4.0f);
  const float sp0 = a.channel.setpoint();
  a.channel.stop(StopMode::Hold);
  run(a, 0.3f);
  TEST_ASSERT_EQUAL_FLOAT(sp0, a.channel.setpoint());
  TEST_ASSERT_EQUAL(TrajectoryMode::Hold, a.channel.mode());
  TEST_ASSERT_TRUE(a.channel.enabled());
  TEST_ASSERT_TRUE(a.motor.enabled());
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, sp0, a.channel.position());  // the motor caught up
  TEST_ASSERT_EQUAL(Result::Ok, a.channel.setPosition(0.0f));    // still movable
}

void test_disable_stop_powers_off() {
  SimAxis a;
  enableAt(a);
  a.channel.setVelocity(4.0f);
  runUntilSpeed(a, 4.0f);
  a.channel.stop(StopMode::Disable);
  TEST_ASSERT_FALSE(a.channel.enabled());
  TEST_ASSERT_FALSE(a.motor.enabled());
  TEST_ASSERT_EQUAL_FLOAT(0.0f, a.channel.output());
  const float pos0 = a.motor.position();
  run(a, 0.2f);
  TEST_ASSERT_EQUAL_FLOAT(pos0, a.motor.position());  // the sim shaft has no inertia
  TEST_ASSERT_EQUAL_FLOAT(a.channel.position(), a.channel.setpoint());
  TEST_ASSERT_EQUAL(Result::NotEnabled, a.channel.setPosition(0.0f));
  a.channel.stop(StopMode::Hold);  // nothing to stop
  TEST_ASSERT_FALSE(a.channel.enabled());
  TEST_ASSERT_EQUAL(Fault::None, a.channel.fault());  // disabling isn't a fault
  // enable holds where the shaft is: no jump
  TEST_ASSERT_EQUAL(Result::Ok, a.channel.enable());
  run(a, 0.1f);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, pos0, a.motor.position());
}

// ---------------------------------------------------------------------------
// Configuration and SET_ZERO

void test_configure() {
  SimAxis a;
  a.channel.begin();
  Limits bad;
  bad.min = 1.0f;
  bad.max = 1.0f;
  TEST_ASSERT_EQUAL(Result::Config, a.channel.configure(bad, StopMode::Decel));
  Limits zero_vel;
  zero_vel.vel = 0.0f;
  TEST_ASSERT_EQUAL(Result::Config, a.channel.configure(zero_vel, StopMode::Decel));
  PidGains neg;
  neg.kp = -1.0f;
  TEST_ASSERT_EQUAL(Result::Config, a.channel.configure(Limits{}, neg, StopMode::Decel));

  PidGains g;
  g.kp = 40.0f;
  g.ki = 2.0f;
  g.i_max = 0.5f;
  TEST_ASSERT_EQUAL(Result::Ok, a.channel.configure(Limits{}, g, StopMode::Hold));
  TEST_ASSERT_EQUAL_FLOAT(40.0f, a.pid.gains().kp);
  TEST_ASSERT_EQUAL_FLOAT(0.5f, a.pid.gains().i_max);
  TEST_ASSERT_EQUAL_FLOAT(SimMotor::kDefaultMaxOutput, a.pid.outputLimit());
  TEST_ASSERT_EQUAL(StopMode::Hold, a.channel.stopMode());
  // without pid: the gains stay
  TEST_ASSERT_EQUAL(Result::Ok, a.channel.configure(Limits{}, StopMode::Decel));
  TEST_ASSERT_EQUAL_FLOAT(40.0f, a.pid.gains().kp);

  a.channel.enable();
  TEST_ASSERT_EQUAL(Result::Config, a.channel.configure(Limits{}, StopMode::Decel));
  TEST_ASSERT_EQUAL_STRING("hold", stopModeName(StopMode::Hold));
}

void test_motion_needs_enable() {
  SimAxis a;
  a.channel.begin();
  TEST_ASSERT_FALSE(a.motor.enabled());  // motors start disabled (SAFETY rule 1)
  TEST_ASSERT_EQUAL(Result::NotEnabled, a.channel.setPosition(1.0f));
  TEST_ASSERT_EQUAL(Result::NotEnabled, a.channel.setVelocity(1.0f));
}

void test_set_zero() {
  SimAxis a(SimMotor::kDefaultMaxOutput, 0.3f);
  enableAt(a);
  a.channel.setPosition(1.0f);
  run(a, 1.0f);
  const float shaft = a.motor.position();
  const float err = a.channel.error();
  TEST_ASSERT_EQUAL(Result::Ok, a.channel.setZero(0.0f));
  TEST_ASSERT_TRUE(a.channel.homed());
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, a.channel.position());
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, err, a.channel.error());
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, a.channel.target());
  run(a, 0.2f);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, shaft, a.motor.position());  // the motor didn't move
  // a move in the new frame
  TEST_ASSERT_EQUAL(Result::Ok, a.channel.setPosition(0.5f));
  run(a, 1.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.5f, a.channel.position());
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, shaft + 0.5f, a.motor.position());
  TEST_ASSERT_EQUAL(Result::Invalid, a.channel.setZero(INFINITY));
  // disabled too
  a.channel.disable();
  TEST_ASSERT_EQUAL(Result::Ok, a.channel.setZero(2.0f));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 2.0f, a.channel.position());
}

void test_telemetry_values() {
  SimAxis a;
  enableAt(a);
  a.channel.setPosition(2.0f);
  run(a, 0.2f);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, a.channel.setpoint() - a.channel.position(), a.channel.error());
  TEST_ASSERT_TRUE(a.channel.error() > 0.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, a.channel.rawOutput() / SimMotor::kDefaultMaxOutput,
                           a.channel.output());
  TEST_ASSERT_TRUE(a.channel.output() > 0.0f && a.channel.output() <= 1.0f);
  TEST_ASSERT_TRUE(a.channel.current() > 0.0f);
}

void test_pid_channel() {
  SimMotor m;
  SimEncoder e(m);
  PidChannel ch(m, e);
  ch.begin();
  ch.enable();
  ch.setPosition(1.0f);
  for (int i = 0; i < 1000; ++i) {
    m.step(kDt);
    ch.update(kDt);
  }
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f, ch.position());
  TEST_ASSERT_EQUAL_FLOAT(50.0f, ch.controller().gains().kp);
}

// ---------------------------------------------------------------------------
// PidController

void test_pid_integral_clamped_to_i_max() {
  PidGains g;
  g.kp = 0.0f;
  g.ki = 10.0f;
  g.i_max = 0.5f;
  PidController pid(g);
  for (int i = 0; i < 1000; ++i) {
    pid.update(1.0f, 0.0f, kDt);
  }
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, pid.iTerm());
  for (int i = 0; i < 2000; ++i) {
    pid.update(-1.0f, 0.0f, kDt);
  }
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.5f, pid.iTerm());
}

void test_pid_no_windup_while_saturated() {
  PidGains g;
  g.kp = 1.0f;
  g.ki = 5.0f;  // no i_max: only saturation stops it
  PidController pid(g, 1.0f);
  // a large error for 2 s: saturated the whole time
  for (int i = 0; i < 2000; ++i) {
    const float u = pid.update(10.0f, 0.0f, kDt);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, u);
  }
  TEST_ASSERT_TRUE(pid.saturated());
  // the integral didn't run away (without anti-windup it would be 5·10·2 = 100)
  TEST_ASSERT_TRUE(pid.iTerm() < 1.0f);
  // the error flips: the output follows within a few ms, not seconds
  int ticks = 0;
  while (pid.update(0.0f, 0.5f, kDt) >= 0.0f && ticks < 1000) {
    ++ticks;
  }
  TEST_ASSERT_TRUE(ticks < 10);
}

void test_pid_integrates_unsaturated() {
  PidGains g;
  g.kp = 0.0f;
  g.ki = 2.0f;
  PidController pid(g, 10.0f);
  for (int i = 0; i < 500; ++i) {
    pid.update(1.0f, 0.0f, kDt);
  }
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f, pid.iTerm());  // 2 · 1 · 0.5 s
}

void test_pid_derivative_on_measurement() {
  PidGains g;
  g.kp = 0.0f;
  g.ki = 0.0f;
  g.kd = 0.1f;
  PidController pid(g);
  // the first update after reset: no derivative
  TEST_ASSERT_EQUAL_FLOAT(0.0f, pid.update(0.0f, 0.0f, kDt));
  // a step in the target: no kick
  TEST_ASSERT_EQUAL_FLOAT(0.0f, pid.update(5.0f, 0.0f, kDt));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, pid.dTerm());
  // the measurement moving up at 2 /s: D = −kd · 2
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, -0.2f, pid.update(5.0f, 0.002f, kDt));
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, -0.2f, pid.update(5.0f, 0.004f, kDt));
  // a shift of the frame (SET_ZERO) isn't motion
  pid.shift(1.0f);
  pid.update(6.0f, 1.006f, kDt);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, -0.2f, pid.dTerm());
  pid.reset();
  TEST_ASSERT_EQUAL_FLOAT(0.0f, pid.update(0.0f, 3.0f, kDt));
}

void test_pid_proportional_and_limit() {
  PidGains g;
  g.kp = 2.0f;
  PidController pid(g, 1.5f);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, pid.update(0.5f, 0.0f, kDt));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.5f, pid.update(5.0f, 0.0f, kDt));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, -1.5f, pid.update(-5.0f, 0.0f, kDt));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, -1.5f, pid.output());
  TEST_ASSERT_EQUAL_FLOAT(-1.5f, pid.update(0.0f, 0.0f, 0.0f));  // dt 0: no update
}

// ---------------------------------------------------------------------------
// SET_GAINS (P5-T9, ADR-0011), the DRIVER fault, and IChannel

void test_set_gains_by_name_all_or_nothing() {
  SimAxis a;
  a.channel.begin();
  PidGains start;
  start.kp = 40.0f;
  start.ki = 1.0f;
  start.kd = 0.5f;
  start.i_max = 2.0f;
  TEST_ASSERT_EQUAL(Result::Ok, a.channel.configure(Limits{}, start, StopMode::Decel));

  // Names not given keep their value.
  const GainSetting two[] = {{"kp", 12.5}, {"i_max", 0.25}};
  TEST_ASSERT_EQUAL(Result::Ok, a.channel.setGains(two, 2));
  TEST_ASSERT_EQUAL_FLOAT(12.5f, a.channel.gains().kp);
  TEST_ASSERT_EQUAL_FLOAT(1.0f, a.channel.gains().ki);
  TEST_ASSERT_EQUAL_FLOAT(0.5f, a.channel.gains().kd);
  TEST_ASSERT_EQUAL_FLOAT(0.25f, a.channel.gains().i_max);
  TEST_ASSERT_EQUAL_FLOAT(12.5f, a.pid.gains().kp);  // the controller has them too

  // One bad entry refuses them all: nothing changes.
  const PidGains before = a.channel.gains();
  const GainSetting unknown[] = {{"kd", 3.0}, {"kq", 1.0}};
  const GainSetting negative[] = {{"kd", 3.0}, {"ki", -0.5}};
  const GainSetting huge[] = {{"kd", 3.0}, {"kp", 1e300}};  // finite, but not as a float
  const GainSetting nan_value[] = {{"kd", static_cast<double>(NAN)}};
  const GainSetting no_name[] = {{nullptr, 1.0}};
  TEST_ASSERT_EQUAL(Result::Invalid, a.channel.setGains(unknown, 2));
  TEST_ASSERT_EQUAL(Result::Invalid, a.channel.setGains(negative, 2));
  TEST_ASSERT_EQUAL(Result::Invalid, a.channel.setGains(huge, 2));
  TEST_ASSERT_EQUAL(Result::Invalid, a.channel.setGains(nan_value, 1));
  TEST_ASSERT_EQUAL(Result::Invalid, a.channel.setGains(no_name, 1));
  TEST_ASSERT_EQUAL_FLOAT(before.kp, a.channel.gains().kp);
  TEST_ASSERT_EQUAL_FLOAT(before.kd, a.channel.gains().kd);
  TEST_ASSERT_EQUAL_FLOAT(before.ki, a.channel.gains().ki);

  // 0 is a valid gain; so is -0.
  const GainSetting zeros[] = {{"ki", 0.0}, {"kd", -0.0}};
  TEST_ASSERT_EQUAL(Result::Ok, a.channel.setGains(zeros, 2));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, a.channel.gains().ki);

  // CONFIGURE_JOINT without `pid` keeps the gains SET_GAINS set (§3); with
  // `pid` it replaces them all.
  const GainSetting kp7[] = {{"kp", 7.0}};
  TEST_ASSERT_EQUAL(Result::Ok, a.channel.setGains(kp7, 1));
  TEST_ASSERT_EQUAL(Result::Ok, a.channel.configure(Limits{}, StopMode::Decel));
  TEST_ASSERT_EQUAL_FLOAT(7.0f, a.channel.gains().kp);
  TEST_ASSERT_EQUAL(Result::Ok, a.channel.configure(Limits{}, nullptr, StopMode::Decel));
  TEST_ASSERT_EQUAL_FLOAT(7.0f, a.channel.gains().kp);
  TEST_ASSERT_EQUAL_FLOAT(7.0f, a.pid.gains().kp);
  TEST_ASSERT_EQUAL(Result::Ok, a.channel.configure(Limits{}, start, StopMode::Decel));
  TEST_ASSERT_EQUAL_FLOAT(40.0f, a.channel.gains().kp);

  // The names the channel offers are exactly the ones it takes.
  TEST_ASSERT_EQUAL(4, Channel::kGainCount);
  for (uint8_t i = 0; i < Channel::kGainCount; ++i) {
    const GainSetting one[] = {{Channel::kGainNames[i], 1.0}};
    TEST_ASSERT_EQUAL(Result::Ok, a.channel.setGains(one, 1));
  }
}

void test_set_gains_while_enabled_keeps_target_and_fault_state() {
  SimAxis a;
  enableAt(a);
  TEST_ASSERT_EQUAL(Result::Ok, a.channel.setPosition(1.0));
  run(a, 0.1f);  // mid-move
  const float target = a.channel.target();
  const float setpoint = a.channel.setpoint();
  const TrajectoryMode mode = a.channel.mode();
  const GainSetting soft[] = {{"kp", 25.0}};
  TEST_ASSERT_EQUAL(Result::Ok, a.channel.setGains(soft, 1));
  // Nothing about the motion changed: same target, setpoint, mode; still enabled.
  TEST_ASSERT_EQUAL_FLOAT(target, a.channel.target());
  TEST_ASSERT_EQUAL_FLOAT(setpoint, a.channel.setpoint());
  TEST_ASSERT_EQUAL(mode, a.channel.mode());
  TEST_ASSERT_TRUE(a.channel.enabled());
  TEST_ASSERT_TRUE(a.channel.canMove());
  // ...and the move still finishes, without a fault, under the new gain.
  float err_before = a.channel.error();
  float max_jump = 0.0f;
  for (int i = 0; i < 1500; ++i) {
    a.tick(kDt);
    max_jump = std::fmax(max_jump, std::fabs(a.channel.error() - err_before));
    err_before = a.channel.error();
  }
  TEST_ASSERT_EQUAL(Fault::None, a.channel.fault());
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 1.0f, a.channel.position());
  TEST_ASSERT_TRUE(max_jump < 0.02f);  // err stays continuous (gains_checks.py's bound)

  // A latched fault stays latched: SET_GAINS doesn't clear it.
  a.channel.raiseFault(Fault::FollowingError);
  TEST_ASSERT_EQUAL(Result::Ok, a.channel.setGains(soft, 1));
  TEST_ASSERT_EQUAL(Fault::FollowingError, a.channel.fault());
  TEST_ASSERT_FALSE(a.channel.enabled());
}

void test_pid_set_gains_keeps_the_integrator_clamped() {
  PidGains g;
  g.kp = 0.0f;
  g.ki = 10.0f;
  g.i_max = 1.0f;
  PidController pid(g);
  for (int i = 0; i < 200; ++i) pid.update(1.0f, 0.0f, kDt);  // I = 10·1·0.2 → clamped at 1
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, pid.iTerm());

  PidGains wider = g;
  wider.i_max = 5.0f;  // a looser bound keeps the integral as it is
  pid.setGains(wider);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, pid.iTerm());

  PidGains tighter = g;
  tighter.i_max = 0.25f;  // a tighter one clamps it at once, before the next update
  pid.setGains(tighter);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.25f, pid.iTerm());
  TEST_ASSERT_EQUAL_FLOAT(0.25f, pid.gains().i_max);

  // Negative side too.
  for (int i = 0; i < 200; ++i) pid.update(-1.0f, 0.0f, kDt);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.25f, pid.iTerm());
  tighter.i_max = 0.1f;
  pid.setGains(tighter);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.1f, pid.iTerm());
}

void test_driver_fault_disables_and_latches() {
  TEST_ASSERT_EQUAL_STRING("DRIVER", faultCode(Fault::Driver));
  SimAxis a;
  enableAt(a);
  a.channel.setVelocity(1.0);
  run(a, 0.1f);
  a.channel.raiseFault(Fault::Driver);
  TEST_ASSERT_FALSE(a.channel.enabled());
  TEST_ASSERT_FALSE(a.motor.enabled());
  TEST_ASSERT_EQUAL(Fault::Driver, a.channel.fault());
  TEST_ASSERT_EQUAL(Result::Faulted, a.channel.enable());
  a.channel.clearFault();
  TEST_ASSERT_EQUAL(Result::NotEnabled, a.channel.setPosition(0.0));
  TEST_ASSERT_EQUAL(Result::Ok, a.channel.enable());
}

void test_channel_through_ichannel() {
  SimAxis a;
  IChannel& c = a.channel;  // what RoboSimDevice holds
  TEST_ASSERT_TRUE(c.begin());
  Limits limits;
  limits.min = -1.0;
  limits.max = 1.0;
  PidGains pid;
  pid.kp = 30.0f;
  TEST_ASSERT_EQUAL(Result::Ok, c.configure(limits, &pid, StopMode::Hold));
  TEST_ASSERT_EQUAL_FLOAT(30.0f, a.channel.gains().kp);
  TEST_ASSERT_EQUAL(Result::Ok, c.configure(limits, nullptr, StopMode::Hold));  // keeps them
  TEST_ASSERT_EQUAL_FLOAT(30.0f, a.channel.gains().kp);
  TEST_ASSERT_EQUAL(StopMode::Hold, a.channel.stopMode());

  TEST_ASSERT_EQUAL(Result::NotEnabled, c.setPosition(0.5, INFINITY));
  TEST_ASSERT_EQUAL(Result::Ok, c.enable());
  TEST_ASSERT_EQUAL(Result::Config, c.configure(limits, nullptr, StopMode::Hold));  // enabled
  TEST_ASSERT_EQUAL(Result::Limit, c.setPosition(1.5, INFINITY));
  TEST_ASSERT_EQUAL(Result::Ok, c.setPosition(0.5, INFINITY));
  for (int i = 0; i < 1000; ++i) {
    a.motor.step(kDt);
    c.update(kDt);
  }
  ChannelState st = c.state();
  TEST_ASSERT_TRUE(st.enabled);
  TEST_ASSERT_FALSE(st.homed);
  TEST_ASSERT_EQUAL(Fault::None, st.fault);
  TEST_ASSERT_EQUAL_FLOAT(a.channel.position(), c.telemetry(Signal::Position));
  TEST_ASSERT_EQUAL_FLOAT(a.channel.velocity(), c.telemetry(Signal::Velocity));
  TEST_ASSERT_EQUAL_FLOAT(a.channel.current(), c.telemetry(Signal::Current));
  TEST_ASSERT_EQUAL_FLOAT(a.channel.error(), c.telemetry(Signal::Error));
  TEST_ASSERT_EQUAL_FLOAT(a.channel.output(), c.telemetry(Signal::Output));
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.5f, c.telemetry(Signal::Position));

  TEST_ASSERT_EQUAL(Result::Ok, c.setVelocity(0.5));
  c.stop(StopMode::Hold);
  TEST_ASSERT_EQUAL(TrajectoryMode::Hold, a.channel.mode());
  TEST_ASSERT_EQUAL(Result::Ok, c.setZero(0.0f));
  TEST_ASSERT_TRUE(c.state().homed);

  c.raiseFault(Fault::Driver);
  Fault code = Fault::None;
  TEST_ASSERT_TRUE(c.takeNewFault(code));
  TEST_ASSERT_EQUAL(Fault::Driver, code);
  TEST_ASSERT_FALSE(c.takeNewFault(code));  // once per fault
  st = c.state();
  TEST_ASSERT_FALSE(st.enabled);
  TEST_ASSERT_EQUAL(Fault::Driver, st.fault);
  c.clearFault();
  TEST_ASSERT_EQUAL(Fault::None, c.state().fault);
  TEST_ASSERT_EQUAL(Result::Ok, c.enable());
  c.stop(StopMode::Disable);
  TEST_ASSERT_FALSE(c.state().enabled);

  const GainSetting g[] = {{"kd", 0.5}};
  TEST_ASSERT_EQUAL(Result::Ok, c.setGains(g, 1));
  TEST_ASSERT_EQUAL_FLOAT(0.5f, a.channel.gains().kd);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_step_1rad_settles_in_trapezoid_time);
  RUN_TEST(test_step_long_move_with_cruise_settles);
  RUN_TEST(test_velocity_never_exceeds_limit);
  RUN_TEST(test_trajectory_respects_acceleration);
  RUN_TEST(test_sim_plant_matches_fake_device);
  RUN_TEST(test_blocked_motor_raises_following_error_and_disables);
  RUN_TEST(test_following_error_threshold_is_settable);
  RUN_TEST(test_target_outside_limits_refused);
  RUN_TEST(test_driving_past_a_limit_latches_limit_and_decels);
  RUN_TEST(test_overspeed_latches_limit);
  RUN_TEST(test_unhealthy_encoder_latches_encoder_and_disables);
  RUN_TEST(test_fault_refuses_motion_until_clear_and_enable);
  RUN_TEST(test_raise_fault_actions);
  RUN_TEST(test_decel_stop_within_v2_over_2a);
  RUN_TEST(test_hold_stop_freezes_setpoint);
  RUN_TEST(test_disable_stop_powers_off);
  RUN_TEST(test_configure);
  RUN_TEST(test_motion_needs_enable);
  RUN_TEST(test_set_zero);
  RUN_TEST(test_telemetry_values);
  RUN_TEST(test_pid_channel);
  RUN_TEST(test_pid_integral_clamped_to_i_max);
  RUN_TEST(test_pid_no_windup_while_saturated);
  RUN_TEST(test_pid_integrates_unsaturated);
  RUN_TEST(test_pid_derivative_on_measurement);
  RUN_TEST(test_pid_proportional_and_limit);
  RUN_TEST(test_set_gains_by_name_all_or_nothing);
  RUN_TEST(test_set_gains_while_enabled_keeps_target_and_fault_state);
  RUN_TEST(test_pid_set_gains_keeps_the_integrator_clamped);
  RUN_TEST(test_driver_fault_disables_and_latches);
  RUN_TEST(test_channel_through_ichannel);
  return UNITY_END();
}
