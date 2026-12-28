// Production shoulder + bounded service/executor + driver + ESP deadline.
// Sensor values are scripted or generated from an explicit synthetic plant,
// never fitted physical dynamics.
#include "control/bounded_action_service.h"
#include "control/m4_motion_trace.h"
#include "control/shoulder_angle_controller.h"
#include "control/command.h"
#include "control/command_bus.h"
#include "control/event_log.h"
#include "control/safety_gate.h"
#include "control/angle_controller.h"
#include "input/teleop_adapter.h"
#include "motion/motion_sequence.h"
#include "motion/robot_arm.h"
#include "network/web_server.h"
#include "peripheral/shoulder_angle_sensor.h"
#include "safety/safety_monitor.h"
#include <esp_timer.h>
#include <soc/gpio_struct.h>
#include <soc/gpio_sig_map.h>
#include <soc/gpio_periph.h>
#include <soc/ledc_struct.h>
#include <cassert>
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <vector>

MotorControl motorControl;
SystemStateManager systemState;
SafetyMonitor safetyMonitor;
SafetyGate safetyGate;
AngleController angleController;
ShoulderAngleController shoulderAngleController;
ShoulderAngleSensor shoulderAngleSensor;
RobotArm robotArm(&motorControl);
EventLog eventLog;
MotionSequence motionSequence;
TeleopAdapter teleopAdapter;
MotionBrainWebServer webServer;
CommandBus commandBus;
static uint32_t nowMs = 100;
static uint8_t pins[40]{};
static uint32_t duty[5]{};
static unsigned baseWriteDelayMs = 0;
static unsigned gripWriteDelayMs = 0;
static unsigned directionDelayMs = 0;
static bool stuckDuty = false, staleDuty = false;
static bool locked = false;
static FakeTimer timer{};
struct Write { uint32_t at; uint8_t motor; int pwm; };
static std::vector<Write> writes;

uint32_t millis() { return nowMs; }
void delayMicroseconds(uint32_t us) {
  assert(!locked && us == 1100);
  ++nowMs;
  if (staleDuty) duty[2] = 0;
}
void pinMode(uint8_t, uint8_t) {}
FakeGPIO GPIO{};
uint32_t GPIO_PIN_MUX_REG[40]{};
FakeLEDC LEDC{};
void digitalWrite(uint8_t p, uint8_t v) {
  assert(p < 40);
  if (p == 16 && v) nowMs += directionDelayMs;
  pins[p] = v;
  auto& out = p < 32 ? GPIO.out : GPIO.out1.val;
  if (v) out |= 1u << (p % 32);
  else out &= ~(1u << (p % 32));
}
uint32_t ledcRead(uint8_t channel) { return duty[channel] == 255 ? 256 : duty[channel]; }
uint32_t ledcSetup(uint8_t, uint32_t, uint8_t) { return 1000; }
void ledcAttachPin(uint8_t pin, uint8_t channel) {
  GPIO.func_out_sel_cfg[pin].func_sel = LEDC_HS_SIG_OUT0_IDX + channel;
}
void ledcWrite(uint8_t channel, uint32_t value) {
  assert(channel < 5 && value <= 255);
  if (channel == 4 && value == 40) nowMs += baseWriteDelayMs;
  if (channel == 0 && value == 40) nowMs += gripWriteDelayMs;
  if (channel != 2 || value || (!stuckDuty && !staleDuty)) duty[channel] = value;
  const int signedPwm = channel == 3 && !pins[27] ? -int(value) : int(value);
  writes.push_back({nowMs, uint8_t(channel + 1), signedPwm});
}
SemaphoreHandle_t xSemaphoreCreateMutex() { return &locked; }
void xSemaphoreTake(SemaphoreHandle_t m, int) { assert(!*m); *m = true; }
void xSemaphoreGive(SemaphoreHandle_t m) { assert(*m); *m = false; }
int esp_timer_create(const esp_timer_create_args_t* cfg, esp_timer_handle_t* handle) {
  timer.callback = cfg->callback; *handle = &timer; return ESP_OK;
}
int esp_timer_start_periodic(esp_timer_handle_t t, uint64_t period) {
  assert(t == &timer && period == 1000); return ESP_OK;
}
void esp_timer_delete(esp_timer_handle_t) {}

static unsigned corrections() {
  unsigned n = 0;
  for (const auto& entry : eventLog.entries) if (entry.code == "SHOULDER_ANGLE_CORRECTION") ++n;
  return n;
}
static bool named(const char* mode, const char* value) { return !std::strcmp(mode, value); }

#if MOTIONBRAIN_M4_MOTION_TRACE
// Exercise the passive recorder without changing any driver or controller inputs.
static void captureBoundaries() {
  bounded::Record r;
  std::strcpy(r.request.bootId, "test");
  std::strcpy(r.request.commandId, "boundary");
  r.ordinal = 1;
  r.startedAtMs = 100;
  char page[m4_trace::PAGE_BYTES];
  auto snapshot = [&]() { return m4_trace::snapshot("test", "boundary", 0, page, sizeof(page)); };
  auto sample = [&](unsigned t) {
    nowMs = r.startedAtMs + t;
    shoulderAngleSensor.sampleAt = nowMs;
    m4_trace::sample(shoulderAngleSensor);
  };
  for (unsigned trial = 0; trial < 7; ++trial) {
    r.state = bounded::State::Running;
    r.outputOff = false;
    m4_trace::begin(r);
    assert(!snapshot());
    if (trial != 0) m4_trace::written(1, 4, 10, 110, false);
    sample(20);
    if (trial == 1) for (unsigned t = 40; t <= 11000; t += 20) sample(t);
    m4_trace::written(1, 4, 0, 140, false);
    if (trial != 6) r.state = bounded::State::Cancelled;
    r.outputOff = true;
    r.elapsedMs = 40;
    sample(40);
    if (trial == 2) m4_trace::written(0, 3, 10, 155, false);
    if (trial == 3) {
      nowMs += 800; // No further polls after cutoff.
      m4_trace::sample(shoulderAngleSensor);
    }
    if (trial == 4) sample(30);
    if (trial >= 4) {
      for (unsigned t = 60; t < 640; t += 20) sample(t);
      assert(!snapshot());
      sample(640);
      if (trial == 6) {
        assert(!snapshot());
        r.state = bounded::State::Completed;
        r.elapsedMs = 650;
        shoulderAngleSensor.ready = false;
        sample(700);
      }
      m4_trace::written(2, 3, 10, 750, false); // Already sealed.
    }
    assert(snapshot());
    std::puts(page);
  }
}
#endif

#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE
#include "shoulder_roundtrip_cases.h"
#endif
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
#include "network/driver_diagnostics.h"
#if !MOTIONBRAIN_MANUAL_ONLY
#include "network/gripper_pin_status.h"
#endif
#include "dual_view_v2_cases.h"
#endif

int main(int argc, char** argv) {
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  if (argc == 2 && !std::strncmp(argv[1], "v2-", 3)) return sequenceV2(argv[1]+3);
#endif
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE
  if (argc > 1 && named(argv[1], "round-trip")) return roundTrip(argc, argv);
#endif
  assert(argc == 2);
  const char* mode = argv[1];
#if MOTIONBRAIN_M4_MOTION_TRACE
  if (named(mode, "boundaries")) { captureBoundaries(); return 0; }
#endif
  const bool near = !std::strncmp(mode, "near-", 5);
  const bool plant = named(mode, "near-plant");
  const bool overshoot = named(mode, "near-overshoot");
  const bool edge = !std::strncmp(mode, "near-edge-", 10);
  // Independent input/output boundary examples, not the controller's formula.
  const float edgeErrors[] = {1.49f, 1.50f, 1.51f, 2.39f, 2.40f, 2.41f};
  const float edgeStops[] = {229.65f, 229.65f, 229.64f, 228.76f, 228.75f, 228.75f};
  const int edgeIndex = edge ? std::atoi(mode + 10) : 0;
  assert(!edge || (edgeIndex >= 0 && edgeIndex < 6));
  const bool down = named(mode, "down-complete");
  const bool initialDrive = named(mode, "up-initial-drive");
  const bool completes = named(mode, "up-complete") || initialDrive || down || named(mode, "duplicate") || named(mode, "wrap");
  const bool reaches = completes || named(mode, "up-short");
  const bool late = named(mode, "late-deadline");
  const bool stalled = named(mode, "lease-stall");
  uint32_t duration = named(mode, "up-short") || named(mode, "no-response-short") ? 1150 : 2000;
  if (initialDrive) duration = 2500;
  if (late || named(mode, "exact-deadline")) duration = 800;
  if (named(mode, "near-deadline")) duration = 150;
  if (named(mode, "wrap")) nowMs = UINT32_MAX - 1000;
  assert(motorControl.init());
  assert(motorControl.getDefaultSpeed() == 100);
  systemState.state = SystemState::ARMED;
  shoulderAngleSensor.angle = near ? (edge ? 230.f - edgeErrors[edgeIndex] : 229.f)
    : initialDrive ? 226.f : down ? 228.f : 227.5f;
  shoulderAngleSensor.sampleAt = nowMs;
  shoulderAngleController.init(&systemState, &robotArm, &motorControl, &safetyMonitor, &shoulderAngleSensor);
  BoundedActions::init();
  assert(BoundedActions::enabled());
  String baseline;
  BoundedActions::appendOutputJson(baseline);
  bounded::Request request;
  std::strcpy(request.bootId, BoundedActions::executor()->bootId());
  std::strcpy(request.commandId, "synthetic-shoulder");
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE
  if (named(mode, "calibration")) std::strcpy(request.commandId, "cal-m4-test");
#endif
  request.kind = bounded::Kind::Shoulder;
  request.motor = 4;
  request.percent = 100;
  request.targetDegrees = down ? 227.f : 230.f;
  request.durationMs = duration;
  if (named(mode, "speed-binding")) {
    String capabilities;
    BoundedActions::appendStatusJson(capabilities);
    assert(capabilities.value.find("\"shoulderSpeedBinding\":true") != std::string::npos);
    const size_t before = writes.size();
    request.percent = 75;
    request.durationMs = 1000;
    std::strcpy(request.commandId, "auto-m4-204-truncated");
    assert(BoundedActions::submit(request).code == bounded::SubmitCode::Invalid);
    std::strcpy(request.commandId, "auto-m4-203-0123456789abcdef0123456789abcdef");
    assert(motorControl.setDefaultSpeed(203));
    assert(BoundedActions::submit(request).code == bounded::SubmitCode::SafetyBlocked);
    request.commandId[10] = '4';
    for (int changed : {100, 205, 255}) {
      assert(motorControl.setDefaultSpeed(changed));
      assert(BoundedActions::submit(request).code == bounded::SubmitCode::SafetyBlocked);
    }
    assert(writes.size() == before && !BoundedActions::active());
    assert(BoundedActions::executor()->registry().count() == 0);
    assert(motorControl.setDefaultSpeed(204));
    assert(BoundedActions::submit(request).code == bounded::SubmitCode::Accepted);
    assert(motorControl.setDefaultSpeed(255));
    const size_t accepted = writes.size();
    assert(BoundedActions::submit(request).code == bounded::SubmitCode::Duplicate);
    request.percent = 100;
    assert(BoundedActions::submit(request).code == bounded::SubmitCode::Conflict);
    assert(writes.size() == accepted && BoundedActions::executor()->registry().count() == 1);
    return 0;
  }
  const uint32_t started = nowMs;
  const auto submitted = BoundedActions::submit(request);
  assert(submitted.code == bounded::SubmitCode::Accepted && submitted.record);
  const auto* record = submitted.record;
#if MOTIONBRAIN_M4_MOTION_TRACE
  char page[m4_trace::PAGE_BYTES];
  assert(!m4_trace::snapshot(request.bootId, request.commandId, 0, page, sizeof(page)));
#endif
  double plantAngle = shoulderAngleSensor.angle;
  uint32_t firstOff = 0;
  const size_t commandWrites = writes.size();

  for (uint32_t elapsed = 1; elapsed <= duration + 500; ++elapsed) {
    // Explicit zero-inertia assumption: 0.03 deg/s per applied PWM count.
    // Integrate actual LEDC output, including its ramp; never the target request.
    if (plant) plantAngle += (pins[27] ? 1. : -1.) * duty[3] * .03 * .001;
    nowMs = started + elapsed;
    timer.callback(nullptr); // Still runs when the main control loop is delayed.
    if (elapsed % 10) continue;
    if ((late && elapsed > 750 && elapsed < 840) ||
        (stalled && elapsed > 700 && elapsed < 900)) continue;
    // Deliberately offer a stale ramp update before reconciling the late stop.
    if ((late && elapsed == 840) || (stalled && elapsed == 900)) motorControl.update();
    if (elapsed % 20 == 0 && !(named(mode, "stale-sensor") && elapsed > 700)) {
      shoulderAngleSensor.sampleAt = nowMs;
      if (near) {
        if (plant) {
          const double encoderStep = 360. / 4096.;
          shoulderAngleSensor.angle = 229.f + std::round((plantAngle - 229.) / encoderStep) * encoderStep;
        } else if (edge) {
          shoulderAngleSensor.angle = edgeStops[edgeIndex] + (elapsed < 40 ? -.01f : .01f);
        } else if (overshoot) {
          shoulderAngleSensor.angle = elapsed < 200 ? 229.f : elapsed < 1000 ? 230.6f : 230.1f;
        } else {
          shoulderAngleSensor.angle = 229.f + 360.f / 4096.f;
          if (named(mode, "near-window")) {
            if (elapsed >= 200) shoulderAngleSensor.angle = 229.64f;
            if (elapsed >= 220) shoulderAngleSensor.angle = 229.66f;
          }
        }
      } else if (initialDrive) {
        if (elapsed >= 600) shoulderAngleSensor.angle = 228.9f;
        if (elapsed >= 1600) shoulderAngleSensor.angle = 229.9f;
      } else {
        if (elapsed >= 20) shoulderAngleSensor.angle = down ? 227.98f : 228.9f;
        if (reaches && elapsed >= 900) shoulderAngleSensor.angle = down ? 227.1f : 229.9f;
      }
    }
    if (edge && elapsed == 60) BoundedActions::cancel(bounded::Reason::Cancelled);
    if (elapsed == 100) {
      if (named(mode, "near-cancel")) BoundedActions::cancel(bounded::Reason::Cancelled);
      if (named(mode, "near-sensor-fault")) shoulderAngleSensor.ready = false;
    }
    if (elapsed == 800) {
      if (named(mode, "cancel")) BoundedActions::cancel(bounded::Reason::Cancelled);
      if (named(mode, "operator-stop")) assert(BoundedActions::beforeLegacyCommand(CommandType::STOP));
      if (named(mode, "safety")) { safetyGate.allowed = false; safetyMonitor.blocked = true; }
    }
    if (named(mode, "duplicate") && elapsed == 700) {
      const size_t before = writes.size();
      assert(BoundedActions::submit(request).code == bounded::SubmitCode::Duplicate);
      auto changed = request; ++changed.durationMs;
      assert(BoundedActions::submit(changed).code == bounded::SubmitCode::Conflict);
      assert(writes.size() == before && BoundedActions::executor()->registry().count() == 1);
    }
    BoundedActions::tick();
    shoulderAngleController.update();
#if MOTIONBRAIN_M4_MOTION_TRACE
    m4_trace::sample(shoulderAngleSensor);
#endif
    motorControl.update();
    if (near && elapsed == 20) assert(motorControl.hasPendingOutput());
    if (named(mode, "near-window") && elapsed == 200) assert(motorControl.hasPendingOutput());
    if ((edge && elapsed == 40) || (named(mode, "near-window") && elapsed == 220)) {
      assert(!motorControl.hasPendingOutput() && duty[3] == 0);
      assert(record->state == bounded::State::Running && shoulderAngleController.isActive());
    }
    for (size_t i = commandWrites; !firstOff && i < writes.size(); ++i)
      if (writes[i].motor == 4 && writes[i].pwm == 0) firstOff = writes[i].at - started;
    if (record->state != bounded::State::Running) break;
  }
  assert(record->state != bounded::State::Running && record->outputOff);
  if (near) {
    if (plant || overshoot || named(mode, "near-window")) {
      assert(record->state == bounded::State::Completed && record->targetReached);
      assert(record->reason == bounded::Reason::TargetReached && record->elapsedMs < 2000);
      assert(std::fabs(shoulderAngleSensor.angle - 230.f) <= .4f);
      assert(firstOff > 20 && record->elapsedMs >= firstOff + 600);
      assert(corrections() == (overshoot ? 1u : 0u));
      if (overshoot) assert(record->elapsedMs >= 1600);
    } else if (named(mode, "near-one-count")) {
      assert(record->state == bounded::State::Failed && !record->targetReached);
      assert(shoulderAngleController.getLastStopReason() == ShoulderAngleStopReason::NO_PROGRESS);
      assert(record->elapsedMs >= 900 && record->elapsedMs <= 920 && corrections() == 0);
    } else if (edge || named(mode, "near-cancel")) {
      assert(record->state == bounded::State::Cancelled && !record->targetReached);
    } else if (named(mode, "near-sensor-fault")) {
      assert(record->state == bounded::State::Failed && !record->targetReached);
      assert(shoulderAngleController.getLastStopReason() == ShoulderAngleStopReason::SENSOR_FAULT);
    } else {
      assert(named(mode, "near-deadline") && record->state == bounded::State::TimedOut);
      assert(record->elapsedMs == 150 && !record->targetReached);
    }
  } else if (completes) {
    assert(record->state == bounded::State::Completed && record->reason == bounded::Reason::TargetReached);
    assert(record->targetReached && record->elapsedMs >= 1200 && record->overrunMs == 0);
    assert(corrections() == 1);
  } else if (named(mode, "cancel") || named(mode, "operator-stop") || stalled) {
    assert(record->state == bounded::State::Cancelled && !record->targetReached);
    assert(record->reason == (stalled ? bounded::Reason::StateChanged : named(mode, "cancel")
      ? bounded::Reason::Cancelled : bounded::Reason::OperatorOverride));
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE
  } else if (named(mode, "calibration")) {
    assert(record->state == bounded::State::Cancelled && record->elapsedMs == 1850);
    assert(record->reason == bounded::Reason::Cancelled && !record->targetReached);
  } else if (named(mode, "safety")) {
    assert(record->state == bounded::State::Cancelled && !record->targetReached);
    assert(record->reason == bounded::Reason::StateChanged);
#endif
  } else if (named(mode, "stale-sensor") || named(mode, "safety")) {
    assert(record->state == bounded::State::Failed && !record->targetReached);
  } else {
    assert(record->state == bounded::State::TimedOut && record->reason == bounded::Reason::DeadlineExceeded);
    assert(!record->targetReached && record->elapsedMs == duration + (late ? 40 : 0));
  }
  assert(!shoulderAngleController.isActive() && !motorControl.hasPendingOutput());
  const size_t stoppedWrites = writes.size();
  // Actual controller and driver updates after the terminal cannot re-energize.
  for (unsigned i = 0; i < 80; ++i) {
    nowMs += 10; timer.callback(nullptr);
    if ((nowMs-started)%20 == 0) shoulderAngleSensor.sampleAt = nowMs;
    shoulderAngleController.update();
#if MOTIONBRAIN_M4_MOTION_TRACE
    m4_trace::sample(shoulderAngleSensor);
#endif
    motorControl.update(); BoundedActions::tick();
    for (unsigned m = 0; m < 5; ++m) assert(duty[m] == 0);
  }
  for (size_t i = stoppedWrites; i < writes.size(); ++i) assert(writes[i].pwm == 0);
  const size_t beforeDuplicate = writes.size();
  assert(BoundedActions::submit(request).code == bounded::SubmitCode::Duplicate);
  assert(writes.size() == beforeDuplicate);

  unsigned positive = 0, negative = 0;
  for (const auto& w : writes) if (w.pwm) {
    assert(w.motor == 4 && std::abs(w.pwm) <= 100);
    assert(uint32_t(w.at - started) < duration);
    if (late) assert(uint32_t(w.at - started) < 800);
    if (stalled) assert(uint32_t(w.at - started) < 850);
    positive += w.pwm > 0; negative += w.pwm < 0;
  }
  if (overshoot) {
    assert(positive > 0 && negative > 0);
    for (const auto& w : writes) if (w.pwm < 0) assert(w.pwm >= -35);
  } else assert(down ? negative > 0 && positive == 0 : positive > 0 && negative == 0);
  String status, result, output;
  BoundedActions::appendStatusJson(status);
  BoundedActions::appendRecordJson(result, *record);
  BoundedActions::appendOutputJson(output);
  std::puts(baseline.c_str()); std::puts(status.c_str());
  std::puts(result.c_str()); std::puts(output.c_str());
  std::printf("{\"corrections\":%u,\"positiveWrites\":%u,\"negativeWrites\":%u,\"scriptedSensorOnly\":%s,"
              "\"syntheticPlant\":%s,\"firstOffMs\":%u,\"finalAngle\":%.8f,\"stopReason\":\"%s\"}\n",
              corrections(), positive, negative, plant ? "false" : "true", plant ? "true" : "false",
              firstOff, shoulderAngleSensor.angle, shoulderAngleController.getLastStopReasonString());
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE
  std::printf("[");
  for (size_t i = commandWrites; i < writes.size(); ++i) {
    const auto& w = writes[i];
    std::printf("%s[%u,%u,%d]", i == commandWrites ? "" : ",", w.at-started, w.motor, w.pwm);
  }
  std::puts("]");
#endif
#if MOTIONBRAIN_M4_MOTION_TRACE
  assert(!m4_trace::snapshot("other", request.commandId, 0, page, sizeof(page)));
  assert(!m4_trace::snapshot(request.bootId, "other", 0, page, sizeof(page)));
  assert(!m4_trace::snapshot(request.bootId, request.commandId, 0, page, 16));
  assert(!m4_trace::snapshot(request.bootId, request.commandId, UINT32_MAX, page, sizeof(page)));
  for (unsigned offset = 0; m4_trace::snapshot(request.bootId, request.commandId, offset,
                                              page, sizeof(page)); offset += m4_trace::PAGE_SIZE)
    std::puts(page);
#endif
}
