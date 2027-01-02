// Real controller, arm and motor driver with virtual time and IO.
#include "control/angle_controller.h"
#include "control/event_log.h"
#include "motion/robot_arm.h"
#include "safety/safety_monitor.h"
#include "system/system_init.h"
#include <cassert>
#include <cmath>
#include <cstring>

SystemStateManager systemState;
SafetyMonitor safetyMonitor;
EventLog eventLog;
static uint32_t nowMs = 100;
uint32_t millis() { return nowMs; }
void pinMode(uint8_t, uint8_t) {}
void digitalWrite(uint8_t, uint8_t) {}
uint32_t ledcSetup(uint8_t, uint32_t, uint8_t) { return 1000; }
void ledcAttachPin(uint8_t, uint8_t) {}
void ledcWrite(uint8_t, uint32_t duty) { assert(duty <= 255); }

using Reason = AngleControllerStopReason;
struct Rig {
  MotorControl motor;
  RobotArm arm{&motor};
  AngleController controller;
  SensorSnapshot sample;

  Rig() {
    systemState.state = SystemState::IDLE;
    assert(motor.init());
    systemState.state = SystemState::ARMED;
    sample.gyroZPresent = true;
    sample.connected = sample.imuOk = sample.rangeOk = true;
    controller.init(&systemState, &arm, &safetyMonitor);
  }
  void start(float target, MotionDirection direction = MotionDirection::LEFT) {
    char message[120];
    assert(controller.startRelative(direction, target, 40, message, sizeof(message)));
    sample.lastUpdateMs = nowMs;
  }
  void tick(uint32_t stamp, float rate, uint32_t elapsed = 20) {
    nowMs += elapsed;
    sample.lastUpdateMs = nowMs;
    sample.sourceTimestampMs = stamp;
    sample.gyroZ = rate;
    controller.update(sample);
    motor.update();
  }
  void stopped(Reason reason) {
    assert(!controller.isActive() && controller.getLastStopReason() == reason);
    assert(motor.getSpeed(5) == 0 && !motor.hasPendingOutput());
    assert((eventLog.entries.back().code == "BASE_ANGLE_TARGET_REACHED") ==
           (reason == Reason::TARGET_REACHED));
  }
};

static void minimum() {
  for (auto dir : {MotionDirection::LEFT, MotionDirection::RIGHT}) {
    Rig r;
    r.start(3, dir);
    for (unsigned i = 1; i <= 75; ++i) r.tick(i * 20, 0);
    r.stopped(Reason::NO_ROTATION_FEEDBACK);
    r.start(3, dir);
    const float sign = dir == MotionDirection::LEFT ? 1 : -1;
    r.tick(2000, 0);
    r.tick(2020, -sign * 100);
    r.tick(2040, sign * 105);
    assert(r.controller.isActive());  // 0.1 degree net
    r.tick(2060, sign * 75);
    r.stopped(Reason::TARGET_REACHED);
  }
}

static void badTime() {
  for (uint32_t stamp : {1980u, 2900u, 3001u}) {
    Rig r;
    r.start(20);
    r.tick(2000, 1);
    r.tick(stamp, 20);
    r.stopped(Reason::SENSOR_BLOCK);
    assert(r.controller.getAccumulatedDegrees() == 0);
    r.start(20);
    r.tick(10, 100);
    r.tick(170, 100, 160);
    assert(r.controller.isActive());
    r.tick(190, 100);
    r.stopped(Reason::TARGET_REACHED);
  }
}

static void wrapAndDuplicate() {
  Rig r;
  r.start(20);
  r.sample.lastUpdateMs = nowMs - 1;
  r.sample.sourceTimestampMs = 1000;
  r.controller.update(r.sample);
  r.tick(UINT32_MAX - 19, 1);
  r.tick(0, 1);
  r.tick(0, 100);
  r.tick(20, 1);
  assert(r.controller.getProcessedSamples() == 2);
  assert(std::fabs(r.controller.getAccumulatedDegrees() - .04f) < 1e-6f);
  r.tick(20, 100, 1001);
  r.stopped(Reason::SENSOR_BLOCK);
}

static void invalidFeedback() {
  Rig r;
  r.start(20);
  r.tick(2000, 0);
  r.tick(2020, 100);
  r.sample.gyroZPresent = false;
  r.tick(2040, 0);
  r.stopped(Reason::SENSOR_BLOCK);

  r.sample.gyroZPresent = true;
  r.start(20);
  r.tick(3000, 0);
  r.tick(3035, 10);
  assert(r.controller.isActive());
  r.tick(3070, 10);  // Each step leads by only 15 ms, but the total leads by 30.
  r.stopped(Reason::SENSOR_BLOCK);

  r.start(20);
  r.tick(4000, 0);
  r.tick(4020, 100);
  assert(r.controller.cancel(Reason::MANUAL_STOP));
  r.stopped(Reason::MANUAL_STOP);
}

static void clocks() {
  Rig r;
  r.start(20);
  r.sample.clock = SensorClock::RECEIPT;
  r.tick(0, 10);
  r.tick(0, 10);
  assert(std::fabs(r.controller.getAccumulatedDegrees() - .2f) < 1e-6f);
  r.sample.clock = SensorClock::TELEOP;
  r.tick(nowMs + 20, 10);
  r.stopped(Reason::SENSOR_BLOCK);
  r.start(20);
  r.tick(2000, 10);
  r.tick(2020, NAN);
  r.stopped(Reason::SENSOR_BLOCK);
}

int main(int argc, char** argv) {
  assert(argc == 2);
  if (!std::strcmp(argv[1], "minimum")) minimum();
  else if (!std::strcmp(argv[1], "bad_time")) badTime();
  else if (!std::strcmp(argv[1], "wrap")) wrapAndDuplicate();
  else if (!std::strcmp(argv[1], "clocks")) clocks();
  else if (!std::strcmp(argv[1], "invalid")) invalidFeedback();
  else return 1;
}
