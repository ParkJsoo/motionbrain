// Real service + executor + motor driver; fake peripherals and other controllers.
#include "control/bounded_action_service.h"
#include "control/wrist_stage_trace.h"
#include "control/safety_gate.h"
#include "control/angle_controller.h"
#include "control/shoulder_angle_controller.h"
#include "input/teleop_adapter.h"
#include "motion/motion_sequence.h"
#include "network/web_server.h"
#include "safety/safety_monitor.h"
#include <assert.h>
#include <string.h>
#include <limits>

MotorControl motorControl;
SystemStateManager systemState;
SafetyMonitor safetyMonitor;
SafetyGate safetyGate;
AngleController angleController;
ShoulderAngleController shoulderAngleController;
MotionSequence motionSequence;
TeleopAdapter teleopAdapter;
MotionBrainWebServer webServer;
static uint32_t nowMs = 0;
static uint32_t offDelay = 0;
static unsigned writes = 0;
#if MOTIONBRAIN_DUAL_VIEW_TIMER
#include "control/command_bus.h"
#include <esp_timer.h>
CommandBus commandBus;
static FakeTimer timer{};
static bool locked = false;
static uint32_t duties[5]{};
static uint32_t pwmDelay = 0;
static uint32_t afterWriteDelay = 0;
static uint32_t mutexDelay = 0;
static uint32_t wristOffDelay = 0;
static uint32_t m3PostStopDelay = 0;
static unsigned pauseAfterService = 0;
#if MOTIONBRAIN_WRIST_STAGE_TRACE
static uint64_t epochUs = 0;
static uint32_t fractionUs = 0;
int64_t esp_timer_get_time() {
  static uint32_t previous = 0;
  if (nowMs < previous) epochUs += (uint64_t(1) << 32) * 1000;
  previous = nowMs;
  return epochUs + uint64_t(nowMs) * 1000 + fractionUs;
}
#endif
SemaphoreHandle_t xSemaphoreCreateMutex() { return &locked; }
void xSemaphoreTake(SemaphoreHandle_t m, int) {
  assert(!*m); *m=true;
  nowMs += mutexDelay; mutexDelay = 0;
}
void xSemaphoreGive(SemaphoreHandle_t m) {
  assert(*m);
  *m = false;
  if (m3PostStopDelay && writes == 21) {
    nowMs += m3PostStopDelay;
    m3PostStopDelay = 0;
  }
  if (pauseAfterService) {
    const bool fire = pauseAfterService == 1;
    pauseAfterService = 0;
    nowMs += 150;
    if (fire) timer.callback(nullptr);
    nowMs += 11;
  }
  // Simulate preemption after the driver has journaled its first PWM write.
  if (duties[1] && afterWriteDelay) {
    nowMs += afterWriteDelay;
    afterWriteDelay = 0;
  }
}
int esp_timer_create(const esp_timer_create_args_t* cfg, esp_timer_handle_t* handle) {
  timer.callback=cfg->callback; *handle=&timer; return ESP_OK;
}
int esp_timer_start_periodic(esp_timer_handle_t t, uint64_t period) { assert(t==&timer && period==1000); return ESP_OK; }
void esp_timer_delete(esp_timer_handle_t) {}
#endif
uint32_t millis() { return nowMs; }
void pinMode(uint8_t, uint8_t) {}
#if MOTIONBRAIN_M3_OUTPUT_MEASUREMENT
static uint8_t m3Ain1, m3Ain2;
void digitalWrite(uint8_t pin, uint8_t level) {
  if (pin == 23) m3Ain1 = level;
  if (pin == 25) m3Ain2 = level;
}
#else
void digitalWrite(uint8_t, uint8_t) {}
#endif
uint32_t ledcSetup(uint8_t, uint32_t, uint8_t) { return 1000; }
void ledcAttachPin(uint8_t, uint8_t) {}
void ledcWrite(uint8_t channel, uint32_t duty) {
  (void)channel;
#if MOTIONBRAIN_DUAL_VIEW_TIMER
  assert(channel<5); duties[channel]=duty;
#if MOTIONBRAIN_M3_OUTPUT_MEASUREMENT
  if (duty) {
    assert(channel == 2 && duty <= 178);
#if MOTIONBRAIN_M3_RETURN_MEASUREMENT
    assert(m3Ain1 == LOW && m3Ain2 == HIGH);
#else
    assert(m3Ain1 == HIGH && m3Ain2 == LOW);
#endif
  }
#endif
  if (duty) nowMs += pwmDelay;
  if (!duty && channel == 1) nowMs += wristOffDelay;
#endif
  ++writes; if (!duty) nowMs += offDelay;
}

static bounded::Request request(const char* id) {
  bounded::Request r;
  strcpy(r.bootId, BoundedActions::executor()->bootId());
  strcpy(r.commandId, id);
  r.kind = bounded::Kind::Pulse;
  r.motor = 1;
  r.pwm = 25;
  r.durationMs = 100;
  return r;
}
static void dump(const bounded::Record& record) {
  String status, result, output;
  BoundedActions::appendStatusJson(status);
  BoundedActions::appendRecordJson(result, record);
  BoundedActions::appendOutputJson(output);
  puts(status.c_str()); puts(result.c_str()); puts(output.c_str());
#if MOTIONBRAIN_WRIST_STAGE_TRACE
  const auto& req = record.request;
  char data[8192];
  assert(!wrist_trace::snapshot(req.bootId, req.commandId, data, sizeof(data)));
  systemState.state = SystemState::IDLE;
  assert(!wrist_trace::snapshot("wrong", req.commandId, data, sizeof(data)));
  assert(!wrist_trace::snapshot(req.bootId, "wrong", data, sizeof(data)));
  assert(!wrist_trace::snapshot(req.bootId, req.commandId, data, 64));
  if (wrist_trace::snapshot(req.bootId, req.commandId, data, sizeof(data))) {
    puts(data);
    char again[8192];
    assert(wrist_trace::snapshot(req.bootId, req.commandId, again, sizeof(again)));
    assert(!strcmp(data, again));
  } else puts("null");
#endif
}
static void pulse() {
  auto r = request("pulse-1");
  auto accepted = BoundedActions::submit(r);
  assert(accepted.code == bounded::SubmitCode::Accepted && BoundedActions::active());
  assert(webServer.clears == 1 && teleopAdapter.resets == 1);
  assert(writes == 5 && motorControl.hasPendingOutput());
  nowMs = 50;
  BoundedActions::tick(); motorControl.update();
  assert(motorControl.getSpeed(1) == 10);
  assert(motorControl.outputLog().at(5)->actionOrdinal == accepted.record->ordinal);
  assert(BoundedActions::submit(r).code == bounded::SubmitCode::Duplicate);
  assert(webServer.clears == 1 && writes == 6);
  offDelay = 3;
  nowMs = 100;
  BoundedActions::tick(); motorControl.update();
  assert(!BoundedActions::active() && !motorControl.hasPendingOutput());
  assert(accepted.record->state == bounded::State::TimedOut);
  assert(accepted.record->endedAtMs == 115 && accepted.record->overrunMs == 15);
  assert(motorControl.outputLog().at(6)->actionOrdinal == accepted.record->ordinal);
  motorControl.hardStop(2);
  assert(motorControl.outputLog().at(11)->actionOrdinal == 0);
  assert(BoundedActions::submit(r).code == bounded::SubmitCode::Duplicate);
  dump(*accepted.record);
}
static void guards() {
  auto r = request("guard-1");
  bool* busyFlags[] = {&angleController.active, &shoulderAngleController.active,
    &motionSequence.running, &teleopAdapter.active, &teleopAdapter.held};
  for (bool* flag : busyFlags) {
    *flag = true;
    assert(BoundedActions::submit(r).code == bounded::SubmitCode::Busy);
    *flag = false;
  }
  motorControl.setSpeed(3, 25);
  assert(BoundedActions::submit(r).code == bounded::SubmitCode::Busy);
  motorControl.hardStop(3);
  safetyGate.allowed = false;
  assert(BoundedActions::submit(r).code == bounded::SubmitCode::SafetyBlocked);
  safetyGate.allowed = true;
  assert(webServer.clears == 0 && teleopAdapter.resets == 0);
  auto result = BoundedActions::submit(r);
  assert(result.code == bounded::SubmitCode::Accepted);
  nowMs = 50; motorControl.update();
  teleopAdapter.held = true;
  BoundedActions::tick();
  assert(result.record->state == bounded::State::Cancelled);
  assert(result.record->reason == bounded::Reason::OperatorOverride);
  assert(!motorControl.hasPendingOutput() && !BoundedActions::active());
  dump(*result.record);
}
static void shoulder() {
  auto r = request("shoulder-invalid");
  r.kind = bounded::Kind::Shoulder; r.motor = 4; r.pwm = 0; r.percent = 20;
  r.targetDegrees = std::numeric_limits<float>::quiet_NaN();
  assert(BoundedActions::submit(r).code == bounded::SubmitCode::Invalid);
  assert(shoulderAngleController.starts == 0);
  r.targetDegrees = 181;
  auto rejectedByController = BoundedActions::submit(r);
  assert(rejectedByController.code == bounded::SubmitCode::Accepted);
  assert(rejectedByController.record->state == bounded::State::Failed);
  assert(rejectedByController.record->reason == bounded::Reason::StartFailed);
  assert(!BoundedActions::active() && !motorControl.hasPendingOutput());
  strcpy(r.commandId, "shoulder-reached"); r.targetDegrees = 45;
  auto result = BoundedActions::submit(r);
  assert(result.code == bounded::SubmitCode::Accepted && shoulderAngleController.active);
  assert(shoulderAngleController.target == 45 && shoulderAngleController.percent == 20);
  nowMs = 50; BoundedActions::tick(); motorControl.update();
  assert(motorControl.getSpeed(4) == 10);
  shoulderAngleController.active = false;
  shoulderAngleController.reason = ShoulderAngleStopReason::TARGET_REACHED;
  nowMs = 60; BoundedActions::tick();
  assert(result.record->state == bounded::State::Completed && result.record->targetReached);
  assert(result.record->outputOff && !motorControl.hasPendingOutput());
  dump(*result.record);
  strcpy(r.commandId, "shoulder-deadline");
  auto deadline = BoundedActions::submit(r);
  nowMs = 160; BoundedActions::tick();
  assert(deadline.record->state == bounded::State::TimedOut && shoulderAngleController.cancels == 1);
}
static void disabled() {
  assert(!BoundedActions::enabled());
  auto r = request("disabled");
  assert(BoundedActions::submit(r).code == bounded::SubmitCode::SafetyBlocked);
  assert(!BoundedActions::active() && writes == 5);
  assert(BoundedActions::executor()->registry().count() == 0);
  assert(webServer.clears == 0 && teleopAdapter.resets == 0 && safetyGate.calls == 0);
  String status; BoundedActions::appendStatusJson(status); puts(status.c_str());
}
static void unknownStop() {
  auto r = request("shoulder-unknown");
  r.kind = bounded::Kind::Shoulder; r.motor = 4; r.pwm = 0;
  r.percent = 20; r.targetDegrees = 45;
  const auto result = BoundedActions::submit(r);
  assert(result.code == bounded::SubmitCode::Accepted);
  shoulderAngleController.failCancel = true;
  nowMs = 100; BoundedActions::tick();
  assert(result.record->state == bounded::State::OutcomeUnknown && BoundedActions::active());
  assert(BoundedActions::beforeLegacyCommand(CommandType::STOP));
  assert(BoundedActions::beforeLegacyCommand(CommandType::DISARM));
  assert(!BoundedActions::beforeLegacyCommand(CommandType::MOTOR_RUN));
  assert(!BoundedActions::beforeLegacyCommand(CommandType::ARM));
  assert(BoundedActions::beforeLegacyCommand(CommandType::LIGHT_ON));
  assert(BoundedActions::active() && result.record->state == bounded::State::OutcomeUnknown);
  shoulderAngleController.failCancel = false;
  assert(BoundedActions::beforeLegacyCommand(CommandType::STOP));
  assert(result.record->outputOff && BoundedActions::active()); // unknown latch retained
  assert(!BoundedActions::beforeLegacyCommand(CommandType::MOTOR_RUN));
  dump(*result.record);
}
static void m2Pilot() {
  const unsigned before = writes;
  auto r = request("m2-up-1");
  assert(BoundedActions::submit(r).code == bounded::SubmitCode::SafetyBlocked);
  r.motor = 2; r.pwm = -120;
  assert(BoundedActions::submit(r).code == bounded::SubmitCode::SafetyBlocked);
  r.pwm = 181;
  assert(BoundedActions::submit(r).code == bounded::SubmitCode::SafetyBlocked);
  r.pwm = 180; r.durationMs = 1501;
  assert(BoundedActions::submit(r).code == bounded::SubmitCode::SafetyBlocked);
  assert(writes == before && BoundedActions::executor()->registry().count() == 0);
  r.durationMs = 1500;
  auto accepted = BoundedActions::submit(r);
  assert(accepted.code == bounded::SubmitCode::Accepted);
  nowMs = 50; BoundedActions::tick(); motorControl.update();
  assert(motorControl.getSpeed(2) == 10);
  for (int motor = 1; motor <= 5; ++motor)
    if (motor != 2) assert(motorControl.getSpeed(motor) == 0);
  nowMs = 1500; BoundedActions::tick(); motorControl.update();
  assert(!BoundedActions::active() && !motorControl.hasPendingOutput());
  assert(BoundedActions::submit(r).code == bounded::SubmitCode::Duplicate);
  dump(*accepted.record);
}
#if MOTIONBRAIN_DUAL_VIEW_TIMER
#include "m3_window_cases.h"
#include "m3_output_cases.h"
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE
#include "dual_view_sequence_cases.h"
#endif
#include "wrist_ramp_cases.h"
#include "wrist_finish_cases.h"
#if MOTIONBRAIN_WRIST_FINISH_PROBE
#include "wrist_trace_cases.h"
#endif
// Run the actual dual-view timer and PWM driver with a synthetic clock.
static void timedPulse(uint32_t duration, bool late, bool stalled, uint8_t motor = 2, int16_t pwm = -119) {
  nowMs = 1000;
  auto r = request("pulse-timer");
  r.motor = motor;
  r.pwm = pwm;
  r.durationMs = duration;
  auto accepted = BoundedActions::submit(r);
  assert(accepted.code == bounded::SubmitCode::Accepted);
  for (uint32_t elapsed = 1; elapsed <= duration; ++elapsed) {
    nowMs = 1000 + elapsed;
    timer.callback(nullptr);
    if (elapsed == duration || (stalled && elapsed >= 100)) continue;
    afterSafety();
    motorControl.update();
  }
  assert(duties[motor-1] == 0 && BoundedActions::active());
  if (late) nowMs += 20;
  BoundedActions::tick();
  motorControl.update();
  assert(!BoundedActions::active() && accepted.record->outputOff && !duties[motor-1]);
  assert(BoundedActions::submit(r).code == bounded::SubmitCode::Duplicate);
  dump(*accepted.record);
}

static void dual(uint8_t motor, const char* cause) {
  auto r = request("dual");
  r.motor=motor;
  const bool stopAtDeadline = !strcmp(cause,"stop-at-deadline");
  if (stopAtDeadline && motor == 1) r.pwm = -25;
  if (motor==4) { r.kind=bounded::Kind::Shoulder; r.pwm=0; r.percent=75; r.targetDegrees=45; }
  const bool stalled=!strcmp(cause,"stalled");
  if (stalled) r.durationMs=500;
  auto accepted=BoundedActions::submit(r);
  assert(accepted.code==bounded::SubmitCode::Accepted);
  nowMs=50;
  // Driver output, no renewal of the bounded executor's control lease.
  motorControl.update();
  assert(duties[motor-1]>0);
  if (stopAtDeadline) {
    nowMs = r.durationMs;
    Command stop;
    stop.type = CommandType::STOP;
    assert(commandBus.enqueue(stop));
    BoundedActions::tick();
    assert(!duties[motor-1] && commandBus.hasPendingControlCommand());
  } else if (!strcmp(cause,"manual") || !strcmp(cause,"cancel")) {
    if (!strcmp(cause,"manual")) BoundedActions::beforeLegacyCommand(CommandType::STOP);
    else assert(BoundedActions::cancelTarget(*accepted.record));
  } else {
    nowMs=stalled ? 150 : 100;
    timer.callback(nullptr);  // no main loop tick
    assert(duties[motor-1]==0 && BoundedActions::active());
    nowMs+=50;
    motorControl.update();   // a ramp already queued before deadline must be suppressed
    assert(duties[motor-1]==0);
    BoundedActions::tick();
  }
  assert(!BoundedActions::active() && !motorControl.hasPendingOutput());
  assert(!BoundedActions::cancelTarget(*accepted.record)); // repeat, operator stop or deadline
  dump(*accepted.record);
}
#endif
int main(int argc, char** argv) {
  assert(argc == 2);
  motorControl.init(); systemState.state = SystemState::ARMED;
  BoundedActions::init(); BoundedActions::init();
  if (!strcmp(argv[1], "disabled")) disabled();
  else {
    assert(BoundedActions::enabled());
#if MOTIONBRAIN_DUAL_VIEW_TIMER
    if (!strncmp(argv[1], "output-", 7)) { m3OutputCase(argv[1]+7); return 0; }
#if MOTIONBRAIN_WRIST_FINISH_PROBE
    if (!strncmp(argv[1], "trace-", 6)) { wristTraceCase(argv[1]+6); return 0; }
#endif
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE
    if (!strncmp(argv[1], "sequence-", 9)) { sequenceCase(argv[1]+9); return 0; }
#endif
    if (!strncmp(argv[1], "m3-", 3)) { m3WindowCase(argv[1]+3); return 0; }
    if (!strncmp(argv[1], "ramp-", 5)) { wristRampCase(argv[1]+5); return 0; }
    if (!strncmp(argv[1], "finish-", 7)) { wristFinishCase(argv[1]+7); return 0; }
    if (!strcmp(argv[1], "wrist-550")) { timedPulse(550, false, false); return 0; }
    if (!strcmp(argv[1], "wrist-600")) { timedPulse(600, false, false); return 0; }
    if (!strcmp(argv[1], "wrist-late")) { timedPulse(550, true, false); return 0; }
    if (!strcmp(argv[1], "wrist-stalled")) { timedPulse(600, false, true); return 0; }
    if (!strncmp(argv[1], "planned-", 8) && strlen(argv[1]) == 10) {
      const int motor = argv[1][8]-'0';
      assert(motor >= 1 && motor <= 5 && motor != 4);
      timedPulse(1200, false, false, motor, argv[1][9] == '+' ? 178 : -178);
      return 0;
    }
    if (!strcmp(argv[1], "short-peak")) { timedPulse(1000, false, false, 3, 255); return 0; }
    if (!strncmp(argv[1], "dual-", 5)) { dual(argv[1][5]-'0', argv[1]+7); return 0; }
#endif
    if (!strcmp(argv[1], "pilot")) m2Pilot();
    else if (!strcmp(argv[1], "pulse")) pulse();
    else if (!strcmp(argv[1], "guards")) guards();
    else if (!strcmp(argv[1], "shoulder")) shoulder();
    else if (!strcmp(argv[1], "unknown")) unknownStop();
    else return 2;
  }
}
