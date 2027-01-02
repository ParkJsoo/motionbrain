#include "network/output_page.h"
#include "control/finite_profile_legacy_guard.h"
#include "control/bounded_action_service.h"
#include "control/wrist_stage_trace.h"
#include "control/m4_motion_trace.h"
#include <esp_system.h>
#include "control/command.h"
#if MOTIONBRAIN_DUAL_VIEW_TIMER
#include "control/command_bus.h"
extern CommandBus commandBus;
#endif
#include "control/safety_gate.h"
#include "control/angle_controller.h"
#include "control/shoulder_angle_controller.h"
#include "input/teleop_adapter.h"
#include "motion/motion_sequence.h"
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
#include "motion/robot_arm.h"
#endif
#include "motor/motor_driver.h"
#include "network/web_server.h"
#include "system/system_init.h"

extern MotorControl motorControl;
extern SystemStateManager systemState;
extern SafetyGate safetyGate;
extern AngleController angleController;
extern ShoulderAngleController shoulderAngleController;
extern MotionSequence motionSequence;
extern TeleopAdapter teleopAdapter;
extern MotionBrainWebServer webServer;

namespace {
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
// 한 번의 ARM에서 수동 조작과 자율 명령 사이의 빈 구간도 구분한다.
enum class ControlOwner { None, Manual, Sequence };
ControlOwner controlOwner = ControlOwner::None;
#endif
class ControlChecks {
public:
  bounded::Executor* owner = nullptr;
#if MOTIONBRAIN_DUAL_VIEW_TIMER
  uint32_t admissionMs = 0;
#if MOTIONBRAIN_WRIST_STAGE_TRACE
  uint64_t admissionUs = 0;
#endif
  bool deadlineReady = false;
#endif
  bool allowed() const {
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
    if (motorControl.driverBlocked()) return false;
#endif
    Command command;
    command.type = CommandType::MOTOR_RUN;
    CommandResult result;
    return safetyGate.allows(command, result);
  }
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE
  uint32_t startCursor = 0;
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  int direction = 0;
  uint32_t driveLimitMs = 0;
#endif
  bool fiveOff(uint32_t ordinal) const {
    const auto& log = motorControl.outputLog();
    if (log.count() < 5) return false;
    for (size_t i = 0; i < 5; ++i) {
      const auto& e = *log.at(log.count() - 5 + i);
      if (e.actionOrdinal != ordinal || e.motor != i + 1 || e.pwm ||
          e.reason != bounded::OutputReason::ForcedOff) return false;
    }
    return true;
  }
#endif
  bool idle() const {
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
    if (controlOwner == ControlOwner::Manual || webServer.hasManualControlLeases()) return false;
#endif
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE
    const auto& log = motorControl.outputLog();
    if (!log.count() || !fiveOff(log.at(log.count()-1)->actionOrdinal)) return false;
#if MOTIONBRAIN_M3_OUTPUT_MEASUREMENT
    // Only the original five boot-time OFF writes may precede the measurement.
    if (log.count() != 5 || log.dropped() || !fiveOff(0)) return false;
    for (size_t i = 0; i < 5; ++i) if (log.at(i)->sequence != i + 1) return false;
#endif
#endif
#if MOTIONBRAIN_M3_STOP_WINDOW || MOTIONBRAIN_DUAL_VIEW_SEQUENCE
    if (commandBus.hasPendingControlCommand()) return false;
#endif
    // Core checks existing IDs first. Only a new admission may revoke a finite
    // owner; old duplicate/conflicting requests must remain read-only.
    if (!FiniteProfileLegacy::allowed(CommandType::MOTOR_RUN)) return false;
    return !motorControl.hasPendingOutput() && motionSequence.getState() != SequenceState::RUNNING &&
      !angleController.isActive() && !shoulderAngleController.isActive() &&
      !teleopAdapter.isControlActive() && !teleopAdapter.isDeadmanHeld();
  }
};

#if MOTIONBRAIN_MANUAL_ONLY
ControlChecks port;
char manualBootId[33] = {};
// 수동 전용 이미지에는 자율 실행기와 명령 원장을 생성하지 않는다.
bounded::Executor* core = nullptr;
#else
class HardwarePort : public ControlChecks, public bounded::Port {
public:
  bool allowed() const override { return ControlChecks::allowed(); }
  bool idle() const override { return ControlChecks::idle(); }
#if MOTIONBRAIN_DUAL_VIEW_TIMER
  uint8_t motorDefaultSpeed() const override { return motorControl.getDefaultSpeed(); }
#endif
  bool start(const bounded::Request& request) override {
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
    controlOwner = ControlOwner::Sequence;
#endif
    motorControl.setActionOrdinal(owner->activeOrdinal());
#if MOTIONBRAIN_M4_MOTION_TRACE
    if (request.kind == bounded::Kind::Shoulder)
      m4_trace::begin(*owner->registry().at(owner->activeOrdinal()-1));
#endif
#if MOTIONBRAIN_WRIST_STAGE_TRACE
    wrist_trace::begin(owner->activeOrdinal(), admissionMs, request.durationMs, admissionUs);
#endif
#if MOTIONBRAIN_DUAL_VIEW_TIMER
#if MOTIONBRAIN_M3_STOP_WINDOW
    const uint32_t cutoff = bounded::M3_CUTOFF_MS;
#elif MOTIONBRAIN_DUAL_VIEW_SEQUENCE
    const auto& log = motorControl.outputLog();
    startCursor = log.at(log.count()-1)->sequence;
    const auto early = bounded::sequenceCutoff(request);
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
    uint32_t cutoff = early;
    direction = request.pwm > 0 ? 1 : -1;
    if (request.kind == bounded::Kind::Shoulder) {
      float angle;
      if (!shoulderAngleController.boundedAngle(angle)) return false;
      direction = request.targetDegrees > angle ? 1 : -1;
      cutoff = direction > 0 ? request.durationMs : bounded::SHOULDER_DOWN_CUTOFF_MS;
    }
    driveLimitMs = cutoff;
#else
    const auto calibration = bounded::shoulderCalibrationCutoff(request);
    const uint32_t cutoff = calibration ? calibration : (early ? early : request.durationMs);
#endif
#else
    const uint32_t cutoff = request.durationMs;
#endif
    if (!motorControl.armBoundedDeadline(request.motor, admissionMs, cutoff)) return false;
#endif
    webServer.clearManualControlLeases();
    teleopAdapter.resetOutputCache();
    systemState.resetTimeout();
    if (request.kind == bounded::Kind::Shoulder) {
      char message[96];
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
      return shoulderAngleController.startAbsolute(request.targetDegrees, request.percent,
                                                    message, sizeof(message), request.durationMs,
                                                    bounded::isDepthDescent(request));
#else
      return shoulderAngleController.startAbsolute(request.targetDegrees, request.percent,
                                                    message, sizeof(message));
#endif
    }
    return motorControl.setSpeed(request.motor, request.pwm);
  }
  void stop(const bounded::Request& request, bounded::Reason) override {
#if MOTIONBRAIN_WRIST_STAGE_TRACE
    wrist_trace::stopping();
#endif
    if (request.kind == bounded::Kind::Shoulder && shoulderAngleController.isActive()) {
      shoulderAngleController.cancel(ShoulderAngleStopReason::MANUAL_STOP, "bounded action ended");
    }
    motorControl.hardStopAll();
#if MOTIONBRAIN_DUAL_VIEW_TIMER
    if (!motorControl.hasPendingOutput() && !shoulderAngleController.isActive()) {
      motorControl.releaseBoundedDeadline();
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE
      // 타이머의 M4 차단 기록이 정지 도중 끼어들어도 원본을 보존한다.
      // 출력 정지 및 타이머 정리 후 다섯 축의 연속 영점 기록을 다시 확보한다.
      if (bounded::shoulderCalibrationCutoff(request)) motorControl.hardStopAll();
#endif
    }
#endif
  }
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  bool windowOutputVerified(const bounded::Request& request, uint32_t startMs,
                            bounded::Reason reason, bool& requestedPulsePwmReached) const override {
    const auto& log = motorControl.outputLog();
    if (!fiveOff(owner->activeOrdinal())) return false;
    const size_t count = log.at(log.count()-1)->sequence - startCursor;
    if (count < 6 || count > log.count()) return false;
    const bool pulse = request.kind == bounded::Kind::Pulse;
    const bool planned = reason == bounded::Reason::PlannedStop;
    const int limit = pulse ? direction * request.pwm : motor_pwm::fromPercent(request.percent);
    uint32_t previous = 0;
    int peak = 0;
    bool off = false;
    for (size_t i = 0; i < count; ++i) {
      const auto& e = *log.at(log.count()-count+i);
      const uint32_t offset = e.atMs - startMs;
      if (e.actionOrdinal != owner->activeOrdinal() || e.sequence != startCursor+1+i ||
          offset < previous || offset > request.durationMs) return false;
      previous = offset;
      if (i >= count-5) continue; // fiveOff checks the final five records.
      if (e.motor != request.motor) return false;
      if (e.pwm) {
        const int actual = direction * e.pwm;
        if (off || e.reason != bounded::OutputReason::DriverWrite || offset >= driveLimitMs ||
            actual <= 0 || actual > limit) return false;
        if (pulse && actual != (peak+10 < limit ? peak+10 : limit)) return false;
        peak = actual;
      } else {
        if (e.reason != bounded::OutputReason::ForcedOff) return false;
        if (pulse) {
          if (planned || off || offset < driveLimitMs ||
              offset > request.durationMs - bounded::STOP_RESERVE_MS) return false;
        } else if (!off && offset > driveLimitMs) return false;
        off = true;
      }
    }
    // 실제 출력의 하한은 없다. 램프 도중 정지와 전체 요청 PWM 도달을 구별한다.
    const bool verified = peak && (pulse ? (planned ? previous < driveLimitMs : off) : off);
    requestedPulsePwmReached = verified && pulse && peak == limit;
    return verified;
  }
#else
  bool windowOutputVerified(const bounded::Request& request, uint32_t startMs, bounded::Reason) const override {
    const auto& log = motorControl.outputLog();
    const auto cutoff = bounded::sequenceCutoff(request);
#if MOTIONBRAIN_M3_OUTPUT_MEASUREMENT
    const size_t ramp = 18;
    if (log.dropped() || log.count() != 5 + ramp + 6 || cutoff != bounded::M3_CUTOFF_MS) return false;
#else
    const size_t ramp = bounded::wristSetup(request) ? 12 : 10;
#endif
    const size_t count = ramp + 6;
    if (log.count() < count) return false;
    const uint8_t stops[] = {request.motor, 1, 2, 3, 4, 5};
    uint32_t previous = 0;
    for (size_t i = 0; i < count; ++i) {
      const auto& e = *log.at(log.count()-count+i);
      const uint32_t offset = e.atMs - startMs;
#if MOTIONBRAIN_M3_OUTPUT_MEASUREMENT
      // Only the five follow-up writes may consume the stop reserve.
      if (i == ramp && offset != cutoff) return false;
#endif
      if (e.actionOrdinal != owner->activeOrdinal() || e.sequence != startCursor+1+i || offset < previous) return false;
      if (i < ramp) {
        const int step = request.pwm < 0 ? -10 : 10;
        const int expected = i+1 == ramp ? request.pwm : step * static_cast<int>(i+1);
        if (e.reason != bounded::OutputReason::DriverWrite || e.motor != request.motor ||
            e.pwm != expected || offset >= cutoff) return false;
      } else if (e.reason != bounded::OutputReason::ForcedOff || e.motor != stops[i-ramp] ||
                 e.pwm || offset < cutoff || offset > request.durationMs) return false;
      previous = offset;
    }
    return true;
  }
#endif
#endif
  uint32_t afterStopTime(uint32_t) const override {
    const uint32_t at = millis();
#if MOTIONBRAIN_WRIST_STAGE_TRACE
    wrist_trace::finished(at);
#endif
    return at;
  }
  bool outputIsOff(const bounded::Request&) const override {
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
    if (!motorControl.confirmDriverOff()) return false;
#endif
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE
    if (!fiveOff(owner->activeOrdinal())) return false;
#endif
    return !motorControl.hasPendingOutput() && !shoulderAngleController.isActive();
  }
  bounded::ShoulderResult shoulderResult() const override {
    if (shoulderAngleController.isActive()) return bounded::ShoulderResult::Running;
    return shoulderAngleController.getLastStopReason() == ShoulderAngleStopReason::TARGET_REACHED
      ? bounded::ShoulderResult::Reached : bounded::ShoulderResult::Failed;
  }
};
HardwarePort port;
bounded::Executor* core = nullptr;
#endif
void clearFinishedContext() {
  if (core && !core->active()) motorControl.setActionOrdinal(0);
}
}

namespace BoundedActions {
#if MOTIONBRAIN_OPS_MANUAL
bool opsManualArmed() {
  return controlOwner == ControlOwner::Manual && systemState.getState() == SystemState::ARMED;
}
#endif
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
static bool manualReady() {
  if (motorControl.driverBlocked()) return false;
#if MOTIONBRAIN_MANUAL_ONLY
  return manualBootId[0] && port.deadlineReady;
#else
  return enabled() && core && !core->sequenceLocked();
#endif
}
bool manualOutputAllowed(uint8_t motor, bool forward) {
  return controlOwner == ControlOwner::Manual && !active() && manualReady() &&
         systemState.getState() == SystemState::ARMED &&
         (motor != MotorControl::MOTOR_4 || shoulderAngleController.manualDirectionAllowed(
             forward == RobotArm::SHOULDER_UP_IS_FORWARD)) &&
         webServer.permitsManualOutput(motor, forward, motorControl.controlEpoch(motor), millis());
}
static void releaseOwner() {
  if (controlOwner == ControlOwner::Manual) {
    webServer.clearManualControlLeases();
    motorControl.hardStopAll();
  }
  controlOwner = ControlOwner::None;
}
#endif
bool beforeLegacyCommand(CommandType type, bool webLease) {
  (void)webLease;
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  if (type == CommandType::ARM && !active()) {
    if (!manualReady() ||
        systemState.getState() != SystemState::IDLE || !port.idle()) return false;
    webServer.clearManualControlLeases();
#if MOTIONBRAIN_OPS_MANUAL
    // Reserve the manual path before the first press, including the idle gap after ARM.
    if (webLease) controlOwner = ControlOwner::Manual;
#endif
    return true;
  }
  if (webLease && (type == CommandType::MOTOR_RUN || type == CommandType::JOINT_RUN)) {
    if (active()) {
      cancel(bounded::Reason::OperatorOverride);
      return false;
    }
#if MOTIONBRAIN_OPS_MANUAL
    if (controlOwner != ControlOwner::Manual) return false;
#endif
    if (!manualReady() || controlOwner == ControlOwner::Sequence ||
        systemState.getState() != SystemState::ARMED || !port.allowed() ||
        commandBus.hasPendingControlCommand() || teleopAdapter.isControlActive() ||
        teleopAdapter.isDeadmanHeld() || (controlOwner == ControlOwner::None && !port.idle())) return false;
    controlOwner = ControlOwner::Manual;
    return true;
  }
  if (type == CommandType::DISARM || type == CommandType::STOP) releaseOwner();
#elif MOTIONBRAIN_M3_OUTPUT_MEASUREMENT
  if (type == CommandType::ARM && !active())
    return enabled() && core && !core->registry().count() &&
           systemState.getState() == SystemState::IDLE && port.idle();
#else
  if (!active()) return true;
#endif
  switch (type) {
    case CommandType::LIGHT_ON:
    case CommandType::LIGHT_OFF:
    case CommandType::LIGHT_TOGGLE:
    case CommandType::ROUTINE_DRY_RUN:
#if !MOTIONBRAIN_M3_OUTPUT_MEASUREMENT && !MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
    case CommandType::SEQUENCE_ADD:
#endif
      return true;
    case CommandType::STOP:
    case CommandType::DISARM:
    case CommandType::MOTOR_STOP:
    case CommandType::MOTOR_STOP_ALL:
    case CommandType::JOINT_STOP:
    case CommandType::JOINT_STOP_ALL:
    case CommandType::SEQUENCE_STOP:
    case CommandType::SEQUENCE_CLEAR:
    case CommandType::ROUTINE_ABORT:
#if MOTIONBRAIN_DUAL_VIEW_TIMER
      cancel(bounded::Reason::OperatorOverride);
#else
      cancel(bounded::Reason::Cancelled);
#endif
      return true; // Unknown must never block the existing emergency stop path.
    default:
      cancel(bounded::Reason::OperatorOverride);
#if MOTIONBRAIN_M3_OUTPUT_MEASUREMENT || MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
      return false;
#else
      return !active();
#endif
  }
}
void init() {
  if (core || *outputBootId()) return;
  // Called after Wi-Fi initialization, when ESP32's hardware entropy source is active.
  char bootId[33];
  snprintf(bootId, sizeof(bootId), "%08lx%08lx%08lx%08lx",
    static_cast<unsigned long>(esp_random()), static_cast<unsigned long>(esp_random()),
    static_cast<unsigned long>(esp_random()), static_cast<unsigned long>(esp_random()));
#if MOTIONBRAIN_MANUAL_ONLY
  memcpy(manualBootId, bootId, sizeof(bootId));
#else
  static bounded::Executor instance(port, bootId);
  core = &instance;
  port.owner = core;
#endif
#if MOTIONBRAIN_DUAL_VIEW_TIMER
  port.deadlineReady = motorControl.initBoundedDeadline();
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  port.deadlineReady = port.deadlineReady && motorControl.getDefaultSpeed() == motor_pwm::FULL_SCALE;
#endif
#endif
}
bool enabled() {
#if MOTIONBRAIN_MANUAL_ONLY
  return false;
#elif MOTIONBRAIN_DUAL_VIEW_TIMER
  return MOTIONBRAIN_ENABLE_BOUNDED_ACTIONS && port.deadlineReady;
#else
  return MOTIONBRAIN_ENABLE_BOUNDED_ACTIONS != 0;
#endif
}
bool active() { return core && core->active(); }
const bounded::Executor* executor() { return core; }
void cancel(bounded::Reason reason) {
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  // 영구 출력 오류로 종료된 원장의 시각과 미확인 상태를 보존한다.
  if (motorControl.driverBlocked() && active() &&
      core->registry().at(core->activeOrdinal()-1)->state == bounded::State::OutcomeUnknown) return;
#endif
  if (core) core->cancel(millis(), reason);
  clearFinishedContext();
}
#if MOTIONBRAIN_DUAL_VIEW_TIMER
bool cancelTarget(const bounded::Record& target) {
  if (!core || target.ordinal != core->activeOrdinal()) return false;
  // Reconcile any deadline, operator or target transition during HTTP I/O.
  tick();
  if (target.ordinal != core->activeOrdinal() || target.state != bounded::State::Running) return false;
  cancel(bounded::Reason::Cancelled);
  return target.state == bounded::State::Cancelled && target.reason == bounded::Reason::Cancelled && target.outputOff;
}
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
bool stopTarget(const bounded::Record& target) {
  if (!core || target.ordinal != core->activeOrdinal()) return false;
  tick();
  if (target.ordinal != core->activeOrdinal() || target.state != bounded::State::Running) return false;
  core->plannedStop(millis());
  clearFinishedContext();
  return target.state == bounded::State::Completed && target.reason == bounded::Reason::PlannedStop &&
         target.outputOff;
}
#endif
#endif
#if MOTIONBRAIN_DUAL_VIEW_TIMER && !MOTIONBRAIN_M3_STOP_WINDOW && !MOTIONBRAIN_DUAL_VIEW_SEQUENCE
static bool pulseDue(uint32_t now) {
  if (!active()) return false;
  const auto* r = core->registry().at(core->activeOrdinal() - 1);
  return r && r->state == bounded::State::Running && r->request.kind == bounded::Kind::Pulse &&
         now - r->startedAtMs >= r->request.durationMs;
}
#endif

#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE
void finishApproachIfDue() {
  // Main loop only. Do not renew the control lease before the cutoff.
  if (!active()) return;
  const auto* r = core->registry().at(core->activeOrdinal() - 1);
  if (!r || r->state != bounded::State::Running) return;
  const auto cutoff = bounded::sequenceCutoff(r->request);
  const auto calibration = bounded::shoulderCalibrationCutoff(r->request);
  const auto elapsed = millis() - r->startedAtMs;
  if ((cutoff && elapsed >= cutoff) || (calibration && elapsed >= calibration)) tick();
}
#endif
#if MOTIONBRAIN_WRIST_FINISH_PROBE
void finishWristIfDue() {
  // 메인 루프 전용. 만료 전에는 제어 생존 시간도 갱신하지 않는다.
  if (pulseDue(millis())) tick();
}
#endif
void tick() {
  if (!core && !*outputBootId()) return;
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  if (!motorControl.driverBlocked()) {
    motorControl.checkDriverOutputs();
    if (motorControl.driverBlocked()) {
      // 먼저 잠금을 풀고 기존 정지 경로를 사용한다. ARM이나 갱신으로 해제할 수 없다.
      motorControl.hardStopAll();
      systemState.transitionTo(SystemState::FAULT);
    }
  }
  if (systemState.getState() != SystemState::ARMED) releaseOwner();
  if (motorControl.driverBlocked()) {
    if (active()) cancel(bounded::Reason::OutputUnconfirmed);
    return;
  }
  // 주 루프에서 드라이버가 만료 축을 정리해 세대를 바꾸기 전에 만료를 기록한다.
  if (controlOwner == ControlOwner::Manual) webServer.expireManualLeases();
  if (controlOwner == ControlOwner::Manual &&
      (!port.allowed() || teleopAdapter.isDeadmanHeld() || teleopAdapter.isControlActive())) {
    webServer.clearManualControlLeases();
    if (motorControl.hasPendingOutput()) motorControl.hardStopAll();
  }
#endif
  if (!core) return;
  WRIST_STAGE(Check);
  if (active() && teleopAdapter.isDeadmanHeld()) cancel(bounded::Reason::OperatorOverride);
#if MOTIONBRAIN_DUAL_VIEW_TIMER
  if (active() && !motorControl.serviceBoundedDeadline())
    cancel(bounded::Reason::StateChanged);
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  if (active() && shoulderAngleController.isActive()) {
    float angle;
    const auto& running = *core->registry().at(core->activeOrdinal() - 1);
    if (!shoulderAngleController.boundedAngle(angle))
      cancel(bounded::Reason::StateChanged);
    else if (port.direction < 0 && millis() - running.startedAtMs >= bounded::SHOULDER_DOWN_CUTOFF_MS)
      shoulderAngleController.settleAtCutoff();
  }
#endif
#endif
#if MOTIONBRAIN_M3_STOP_WINDOW || MOTIONBRAIN_DUAL_VIEW_SEQUENCE
  if (active() && (commandBus.hasPendingControlCommand() || teleopAdapter.isControlActive()))
    cancel(bounded::Reason::OperatorOverride);
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE
  else if (active() && !port.allowed())
    cancel(bounded::Reason::StateChanged);
#endif
  else
    core->tick(millis());
#elif MOTIONBRAIN_DUAL_VIEW_TIMER
  const uint32_t now = millis();
  // 펄스 기한과 겹친 개입·차단을 정상 종료로 기록하지 않는다.
  // 정지 후 실제 시각과 초과 시간은 기존 finish()에서 그대로 계산한다.
  const bool due = pulseDue(now);
  if (due && (commandBus.hasPendingControlCommand() || teleopAdapter.isControlActive()))
    core->cancel(now, bounded::Reason::OperatorOverride);
  else if (due && !port.allowed())
    core->cancel(now, bounded::Reason::StateChanged);
  else
    core->tick(now);
#else
  core->tick(millis());
#endif
  clearFinishedContext();
}
#if MOTIONBRAIN_WRIST_RAMP_PROBE
void tickAfterSafety(bool pendingControl) {
  // 한 번의 기존 tick에서 만료·정지·안전 차단을 먼저 처리한다.
  // HTTP 처리 중이나 취소 대상 확인 중에는 이 경로에 들어오지 않는다.
  tick();
  if (!active() || pendingControl || teleopAdapter.isControlActive()) return;
  const uint32_t ordinal = core->activeOrdinal();
  const auto* running = core->registry().at(ordinal - 1);
  if (!running || running->state != bounded::State::Running) return;
  motorControl.updateBoundedWrist(ordinal);
}
#endif
bounded::SubmitResult submit(const bounded::Request& request) {
  if (!core || !enabled()) return {bounded::SubmitCode::SafetyBlocked, nullptr};
#if MOTIONBRAIN_WRIST_RAMP_PROBE || MOTIONBRAIN_WRIST_FINISH_PROBE
  if (request.kind != bounded::Kind::Pulse || request.motor != MotorControl::MOTOR_2 ||
      request.pwm != -119 || (request.durationMs != 550 && request.durationMs != 600))
    return {bounded::SubmitCode::SafetyBlocked, nullptr};
#endif
#if MOTIONBRAIN_M2_VISUAL_PILOT
  // Matches RobotArm::WRIST_UP_IS_FORWARD=true. Verify physical direction before use.
  // This profile narrows /actions only; it does not replace legacy safety/ownership.
  if (request.kind != bounded::Kind::Pulse || request.motor != 2 ||
      request.pwm <= 0 || request.pwm > 180 || request.durationMs > 1500)
    return {bounded::SubmitCode::SafetyBlocked, nullptr};
#endif
  const uint32_t now = millis();
#if MOTIONBRAIN_DUAL_VIEW_TIMER
  port.admissionMs = now;
#if MOTIONBRAIN_WRIST_STAGE_TRACE
  port.admissionUs = wrist_trace::now();
#endif
#endif
  auto result = core->submit(request, now);
#if MOTIONBRAIN_WRIST_STAGE_TRACE
  if (result.code == bounded::SubmitCode::Accepted) WRIST_STAGE(Http);
#endif
  clearFinishedContext();
  return result;
}
void appendStatusJson(String& json) {
  json += "{\"schemaVersion\":\"motionbrain.bounded_action.v1\",\"enabled\":";
#if MOTIONBRAIN_MANUAL_ONLY
  json += "false,\"profile\":\"manual_only_v1\",\"clockDomain\":\"controller_boot_millis\",\"bootId\":\"";
  json += outputBootId();
  json += "\",\"active\":false,\"recordCount\":0,\"fullScalePwm\":255,\"manualReady\":";
  json += manualReady() ? "true}" : "false}";
#else
  json += enabled() ? "true" : "false";
  json += ",\"profile\":\"";
#if MOTIONBRAIN_M3_RETURN_MEASUREMENT
  json += "m3_return_measurement_v1";
#elif MOTIONBRAIN_M3_SAMPLE_MEASUREMENT
  json += "m3_sample_measurement_v1";
#elif MOTIONBRAIN_M3_OUTPUT_MEASUREMENT
  json += "m3_output_measurement_v1";
#elif MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  json += "dual_view_sequence_v2";
#elif MOTIONBRAIN_DUAL_VIEW_SEQUENCE
  json += "dual_view_sequence_v1";
#elif MOTIONBRAIN_M3_STOP_WINDOW
  json += "m3_stop_window_v1";
#elif MOTIONBRAIN_WRIST_STAGE_TRACE
  json += "wrist_stage_trace_v1";
#elif MOTIONBRAIN_WRIST_FINISH_PROBE
  json += "wrist_finish_probe_v1";
#elif MOTIONBRAIN_WRIST_RAMP_PROBE
  json += "wrist_ramp_probe_v1";
#elif MOTIONBRAIN_DUAL_VIEW_TIMER
  json += "dual_view_timer_v1";
#else
  json += MOTIONBRAIN_M2_VISUAL_PILOT ? "m2_up_pwm180_ms1500" : "general";
#endif
  json += "\"";
#if MOTIONBRAIN_DUAL_VIEW_TIMER && !MOTIONBRAIN_M3_OUTPUT_MEASUREMENT
  json += ",\"shoulderSpeedBinding\":true";
#endif
  json += ",\"bootId\":\"";
  if (core) json += core->bootId();
  json += "\",\"active\":";
  json += active() ? "true" : "false";
  json += ",\"recordCount\":";
  json += core ? core->registry().count() : 0;
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  json += ",\"stopReserveMs\":";
  json += bounded::STOP_RESERVE_MS;
  json += ",\"shoulderDownCutoffMs\":";
  json += bounded::SHOULDER_DOWN_CUTOFF_MS;
  json += ",\"depthDescentGrid\":\"d3e970a1\",\"depthDescentMinEighths\":1684";
  json += ",\"graspClose\":\"c105e001\"";
  json += ",\"graspRamp\":\"c105e002\"";
  json += ",\"releasePending\":";
  json += !core || core->releasePending() ? "true" : "false";
  json += ",\"fullScalePwm\":255,\"graspPwm\":\"c105e0ff\"";
  json += ",\"sequenceLocked\":";
  json += !core || core->sequenceLocked() || motorControl.driverBlocked() ? "true" : "false";
#elif MOTIONBRAIN_M3_OUTPUT_MEASUREMENT
  json += ",\"m3CutoffMs\":";
  json += bounded::M3_CUTOFF_MS;
#else
  json += ",\"wristSetupWindow\":true,\"shoulderCalibrationCutoffMs\":1850";
#endif
  json += ",\"stopOverrun\":";
  json += core && core->stopOverrun() ? "true" : "false";
#endif
#if MOTIONBRAIN_M3_STOP_WINDOW || MOTIONBRAIN_M3_OUTPUT_MEASUREMENT
  json += ",\"recordCapacity\":1,\"clockDomain\":\"controller_boot_millis\"}";
#else
  json += ",\"recordCapacity\":32,\"clockDomain\":\"controller_boot_millis\"}";
#endif
#endif
}
void appendRecordJson(String& json, const bounded::Record& r, const bool* cancelApplied) {
  json += "{\"bootId\":\""; json += r.request.bootId;
  json += "\",\"commandId\":\""; json += r.request.commandId;
  json += "\",\"ordinal\":"; json += r.ordinal;
  json += ",\"state\":\""; json += bounded::toString(r.state);
  json += "\",\"reason\":\""; json += bounded::toString(r.reason);
  json += "\",\"motor\":"; json += r.request.motor;
  json += ",\"kind\":\""; json += bounded::toString(r.request.kind); json += "\"";
  json += ",\"requestedPwm\":"; json += r.request.pwm;
  json += ",\"durationMs\":"; json += r.request.durationMs;
  json += ",\"targetDegrees\":"; json += String(r.request.targetDegrees, 6);
  json += ",\"percent\":"; json += r.request.percent;
  json += ",\"startedAtMs\":"; json += r.startedAtMs;
  json += ",\"endedAtMs\":"; json += r.endedAtMs;
  json += ",\"elapsedMs\":"; json += r.elapsedMs;
  json += ",\"overrunMs\":"; json += r.overrunMs;
  json += ",\"outputOff\":"; json += r.outputOff ? "true" : "false";
  json += ",\"targetReached\":"; json += r.targetReached ? "true" : "false";
  if (cancelApplied) json += *cancelApplied ? ",\"cancelApplied\":true" : ",\"cancelApplied\":false";
  json += ",\"taskSuccess\":null,\"visuallySettled\":null}";
}
void appendOutputJson(String& json, bool paged, uint32_t after, size_t limit) {
  const auto& log = motorControl.outputLog();
  json += "{\"bootId\":\""; json += outputBootId();
  json += "\",\"evidence\":\"driver_write\",\"clockDomain\":\"controller_boot_millis\",\"dropped\":";
  json += log.dropped();
  const auto page = collection_http::outputPage(log, after, limit);
  if (paged) {
    json += ",\"oldestSequence\":"; json += page.oldest;
    json += ",\"latestSequence\":"; json += page.latest;
    json += ",\"gap\":"; json += page.gap ? "true" : "false";
    json += ",\"hasMore\":"; json += page.hasMore ? "true" : "false";
  }
  json += ",\"entries\":[";
  const size_t begin = paged ? page.begin : 0;
  const size_t end = paged ? page.end : log.count();
  for (size_t i = begin; i < end; ++i) {
    const auto* entry = log.at(i);
    if (i != begin) json += ',';
    json += "{\"sequence\":"; json += entry->sequence;
    json += ",\"atMs\":"; json += entry->atMs;
    json += ",\"actionOrdinal\":"; json += entry->actionOrdinal;
    json += ",\"motor\":"; json += entry->motor;
    json += ",\"pwm\":"; json += entry->pwm;
    json += ",\"reason\":\"";
    json += entry->reason == bounded::OutputReason::ForcedOff ? "forced_off" : "driver_write";
    json += "\"}";
  }
  json += "]}";
}
const char* outputBootId() {
#if MOTIONBRAIN_MANUAL_ONLY
  return manualBootId;
#else
  return core ? core->bootId() : "";
#endif
}
}
