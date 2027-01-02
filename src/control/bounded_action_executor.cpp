#include "bounded_action_executor.h"

#include "motor/pwm_scale.h"
#include <math.h>
#include <string.h>

namespace bounded {
namespace {
// Printable ASCII IDs avoid JSON escaping, whitespace aliases and unterminated
// fixed-buffer reads. The transport must reject rather than truncate long IDs.
bool validId(const char* value, size_t capacity) {
  if (!value || !value[0]) return false;
  for (size_t i = 0; i < capacity; ++i) {
    const unsigned char ch = static_cast<unsigned char>(value[i]);
    if (ch == 0) return true;
    if (!((ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') ||
          (ch >= '0' && ch <= '9') || ch == '-' || ch == '_' || ch == '.' || ch == ':')) return false;
  }
  return false;
}
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
constexpr int16_t GRASP_PWM = 153;
constexpr uint32_t GRASP_DURATION_MS = 1500;
constexpr char GRASP_RAMP_PREFIX[] = "seq-v2-c105e002";

bool hasGraspRampId(const Request& r) {
  return !strncmp(r.commandId, GRASP_RAMP_PREFIX, sizeof(GRASP_RAMP_PREFIX)-1);
}

bool fullReleaseRequest(const Request& r) {
  return r.kind == Kind::Pulse && r.motor == 1 && r.pwm == GRASP_PWM && r.durationMs == GRASP_DURATION_MS;
}
#endif
}

#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
// 한 부팅의 레지스트리는 지워지지 않는다. 다른 관절의 이동이나 재무장은
// 해제 근거가 아니다. 부분 열림도 제외하고 물리적 개방은 호스트 영상으로 확인한다.
bool Executor::releasePending() const {
  for (size_t i = registry_.count(); i > 0; --i) {
    const Record& record = *registry_.at(i - 1);
    if (record.request.motor != 1) continue;
    if (record.request.pwm < 0) return true;
    if (fullReleaseRequest(record.request) &&
        record.state == State::Completed && record.reason == Reason::DurationElapsed &&
        record.requestedPulsePwmReached && record.outputOff && !record.overrunMs) return false;
  }
  return false;
}
#endif

Executor::Executor(Port& port, const char* bootId)
    : port_(port), bootId_{}, active_(nullptr), initialized_(validId(bootId, sizeof(bootId_))) {
  if (initialized_) strcpy(bootId_, bootId);
}

bool Executor::validRequest(const Request& r) {
  if (!validId(r.bootId, sizeof(r.bootId)) || !validId(r.commandId, sizeof(r.commandId)) ||
      r.durationMs == 0 || r.durationMs > MAX_DURATION_MS || !isfinite(r.targetDegrees)) return false;
#if MOTIONBRAIN_M3_OUTPUT_MEASUREMENT
  return sequenceApproach(r) && r.targetDegrees == 0 && r.percent == 0 &&
         strlen(r.bootId) == 32 && strspn(r.bootId, "0123456789abcdef") == 32 &&
         strncmp(r.commandId, M3_MEASUREMENT_PREFIX, M3_PREFIX_LENGTH) == 0 &&
         strcmp(r.commandId + M3_PREFIX_LENGTH, r.bootId) == 0;
#else
  if (!strncmp(r.commandId, "measure-m3-", 11) || !strncmp(r.commandId, "return-m3-", 10) ||
      !strncmp(r.commandId, "sample-m3-", 10)) return false;
  if (!strncmp(r.commandId, "auto-m4-", 8)) {
    // auto-m4-DDD-<32 hex>. The speed is part of the durable request identity.
    if (r.kind != Kind::Shoulder || r.motor != 4 || r.percent < (MOTIONBRAIN_LEGACY_PWM_SCALE ? 75 : 1) || r.percent > 100 ||
        r.durationMs < 1000 || r.durationMs > 1500 || strlen(r.commandId) != 44 ||
        strspn(r.commandId + 8, "0123456789") != 3 || r.commandId[11] != '-' ||
        strspn(r.commandId + 12, "0123456789abcdef") != 32) return false;
  }
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  if (isDepthDescent(r)) {
    const float eighths = r.targetDegrees * 8.f;
    return !r.pwm && r.percent == 60 && r.durationMs == 1500 &&
           r.targetDegrees >= 210.5f && r.targetDegrees <= 218.5f && eighths == floorf(eighths);
  }
  if (r.kind == Kind::Shoulder)
    return !strncmp(r.commandId, "auto-m4-", 8) && !r.pwm;
  if (r.kind != Kind::Pulse || r.percent || r.targetDegrees || strlen(r.commandId) != 39 ||
      strncmp(r.commandId, "seq-v2-", 7) || strspn(r.commandId+7, "0123456789abcdef") != 32) return false;
  if (!strncmp(r.commandId+7, "c105e001", 8) || hasGraspRampId(r))
    return r.motor == 1 && r.pwm == -GRASP_PWM && r.durationMs == GRASP_DURATION_MS;
  // 기존 두 실험 ID는 정확히 -153만 허용한다. 일반 닫기도 같은 잠금과 타이머를 쓴다.
  const bool close = !strncmp(r.commandId, "seq-v2-c105e0ff", 15);
  if (close != (r.motor == 1 && r.pwm < 0)) return false;
  return (r.motor == 1 || r.motor == 2 || r.motor == 3 || r.motor == 5) &&
         r.pwm && r.pwm >= -255 && r.pwm <= 255 &&
         r.durationMs >= 1000 && r.durationMs <= 1500;
#else
  if (!strncmp(r.commandId, "seq-v2-", 7)) return false;
  const bool sequenceId = strncmp(r.commandId, "seq-m3-", 7) == 0;
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE
  if (!strncmp(r.commandId, "cal-m4-", 7) && !shoulderCalibrationCutoff(r)) return false;
  if (!strncmp(r.commandId, "m3-window-", 10) || !strncmp(r.commandId, "m3-approach-", 12)) return false;
  // One setup ID per boot, independent of the model's pulse IDs.
  if (wristSetup(r) && (strlen(r.bootId) != 32 || strcmp(r.commandId+7, r.bootId) ||
      r.kind != Kind::Pulse || r.motor != 2 || r.pwm != 120 || r.durationMs != WRIST_DEADLINE_MS)) return false;
  if (r.motor == 3 && r.pwm > 0 && !sequenceApproach(r)) return false;
  if (sequenceId != sequenceApproach(r) ||
      (sequenceId && (strlen(r.commandId) != 39 || strspn(r.commandId + 7, "0123456789abcdef") != 32))) return false;
#else
  if (sequenceId || !strncmp(r.commandId, "seq-m2-", 7) || !strncmp(r.commandId, "cal-m4-", 7)) return false;
#endif
#if MOTIONBRAIN_M3_STOP_WINDOW
  if (r.kind != Kind::Pulse || r.motor != 3 || r.pwm != 95 ||
      r.durationMs != M3_DEADLINE_MS || strlen(r.commandId) != 42 ||
      strncmp(r.commandId, "m3-window-", 10) != 0 ||
      strspn(r.commandId + 10, "0123456789abcdef") != 32) return false;
#endif
  if (r.kind == Kind::Pulse)
    return r.motor >= 1 && r.motor <= 5 && r.motor != 4 && r.pwm != 0 &&
           r.pwm >= -255 && r.pwm <= 255 && r.targetDegrees == 0 && r.percent == 0;
  if (r.kind == Kind::Shoulder)
    return r.motor == 4 && r.pwm == 0 && r.percent >= 1 && r.percent <= 100;
  return false;
#endif
#endif
}

bool Executor::samePayload(const Request& a, const Request& b) {
  return a.kind == b.kind && a.motor == b.motor && a.pwm == b.pwm &&
         a.durationMs == b.durationMs && a.targetDegrees == b.targetDegrees && a.percent == b.percent;
}

SubmitResult Executor::submit(const Request& request, uint32_t now) {
  if (!initialized_ || !validId(request.bootId, sizeof(request.bootId)) ||
      !validId(request.commandId, sizeof(request.commandId))) return {SubmitCode::Invalid, nullptr};
  if (strcmp(request.bootId, bootId_) != 0) return {SubmitCode::BootMismatch, nullptr};
  Record* existing = registry_.find(request.commandId);
  if (existing) return {samePayload(existing->request, request) ? SubmitCode::Duplicate : SubmitCode::Conflict, existing};
  if (!validRequest(request)) return {SubmitCode::Invalid, nullptr};
#if MOTIONBRAIN_M3_STOP_WINDOW || MOTIONBRAIN_M3_OUTPUT_MEASUREMENT
  // A duplicate stays read-only. No second submission in this boot.
  if (registry_.count()) return {SubmitCode::SafetyBlocked, nullptr};
#endif
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  if (sequenceLocked()) return {SubmitCode::SafetyBlocked, nullptr};
#elif MOTIONBRAIN_DUAL_VIEW_SEQUENCE
  // A late stop invalidates timing for this boot. Existing IDs remain readable.
  if (stopOverrun())
    return {SubmitCode::SafetyBlocked, nullptr};
#endif
  if (active_ || !port_.idle()) return {SubmitCode::Busy, nullptr};
  if (!port_.allowed()) return {SubmitCode::SafetyBlocked, nullptr};
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  const size_t remaining = ActionRegistry::CAPACITY - registry_.count();
  if (request.motor == 1 && request.pwm < 0 && (remaining < 2 || releasePending()))
    return {SubmitCode::SafetyBlocked, nullptr};
  // 닫기 이후의 이동이나 짧은 열기가 마지막 해제 자리를 선점할 수 없다.
  if (remaining == 1 && !fullReleaseRequest(request) && releasePending())
    return {SubmitCode::SafetyBlocked, nullptr};
#endif
  if (!strncmp(request.commandId, "auto-m4-", 8)) {
    // Synchronous admission after duplicate lookup, before reservation or output.
    const char* digits = request.commandId + 8;
    const int expected = 100 * (digits[0]-'0') + 10 * (digits[1]-'0') + (digits[2]-'0');
    if (port_.motorDefaultSpeed() != expected ||
        (MOTIONBRAIN_LEGACY_PWM_SCALE && expected * request.percent / 100 < 153))
      return {SubmitCode::SafetyBlocked, nullptr};
  }
  // Reserve the ID before invoking any output-capable operation.
  Record* record = registry_.reserve(request, now);
  if (!record) return {SubmitCode::RegistryFull, nullptr};
  active_ = record;
  if (!port_.start(request)) finish(now, State::Failed, Reason::StartFailed);
  return {SubmitCode::Accepted, record};
}

void Executor::finish(uint32_t now, State state, Reason reason, bool targetReached) {
  if (!active_) return;
  Record& record = *active_;
  port_.stop(record.request, reason);
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE
  const bool verified = state != State::Completed ||
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
                        port_.windowOutputVerified(record.request, record.startedAtMs, reason,
                                                   record.requestedPulsePwmReached);
#else
                        !sequenceCutoff(record.request) ||
                        port_.windowOutputVerified(record.request, record.startedAtMs, reason);
#endif
  record.outputOff = port_.outputIsOff(record.request);
#endif
  record.endedAtMs = port_.afterStopTime(now);
  record.elapsedMs = record.endedAtMs - record.startedAtMs;
  record.overrunMs = record.elapsedMs > record.request.durationMs ? record.elapsedMs - record.request.durationMs : 0;
#if !MOTIONBRAIN_DUAL_VIEW_SEQUENCE
  record.outputOff = port_.outputIsOff(record.request);
#endif
  record.targetReached = targetReached;
  if (state == State::Completed && record.overrunMs > 0) {
    state = State::TimedOut;
    reason = Reason::DeadlineExceeded;
  }
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE
  if (state == State::Completed && (!verified || !record.outputOff)) {
    state = State::OutcomeUnknown;
    reason = Reason::OutputUnconfirmed;
  }
#endif
  record.reason = reason;
  record.state = record.outputOff ? state : State::OutcomeUnknown;
  // Unconfirmed stop latches the boot closed even if a retry later confirms off.
  // This cannot retroactively establish the original action outcome.
  if (record.outputOff && record.state != State::OutcomeUnknown) active_ = nullptr;
}

void Executor::tick(uint32_t now) {
  if (!active_) return;
  if (active_->state == State::OutcomeUnknown) {
    if (active_->outputOff) return;
    const Reason originalReason = active_->reason;
    const bool originalTargetReached = active_->targetReached;
    finish(now, State::OutcomeUnknown, originalReason, originalTargetReached);
    return;
  }
  active_->elapsedMs = now - active_->startedAtMs;
#if MOTIONBRAIN_M3_STOP_WINDOW || MOTIONBRAIN_DUAL_VIEW_SEQUENCE
  // Never backdate the terminal timestamp to the PWM cutoff. finish() still
  // charges the entire synchronous stop against the original 550 ms limit.
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE
  const auto cutoff = sequenceCutoff(active_->request);
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  const auto reason = Reason::DurationElapsed;
#else
  const auto reason = wristSetup(active_->request) ? Reason::WristSetup : Reason::StopWindow;
#endif
#else
  const auto cutoff = M3_CUTOFF_MS;
  const auto reason = Reason::StopWindow;
#endif
  if (cutoff && active_->elapsedMs >= cutoff) {
    if (!port_.allowed()) finish(now, State::Failed, Reason::SafetyBlocked);
    else finish(now, State::Completed, reason);
    return;
  }
#endif
  // Deadline precedes all controller work. The integrator must call tick before
  // its shoulder-controller update and motor ramp update on every loop.
  if (active_->elapsedMs >= active_->request.durationMs) {
    const bool pulse = active_->request.kind == Kind::Pulse;
    finish(now, pulse ? State::Completed : State::TimedOut,
           pulse ? Reason::DurationElapsed : Reason::DeadlineExceeded);
    return;
  }
  if (!port_.allowed()) {
    finish(now, State::Failed, Reason::SafetyBlocked);
    return;
  }
  if (active_->request.kind == Kind::Shoulder) {
    const ShoulderResult result = port_.shoulderResult();
    if (result == ShoulderResult::Reached) finish(now, State::Completed, Reason::TargetReached, true);
    else if (result == ShoulderResult::Failed) finish(now, State::Failed, Reason::ControllerFailed);
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE
    else if (shoulderCalibrationCutoff(active_->request) &&
             active_->elapsedMs >= shoulderCalibrationCutoff(active_->request))
      finish(now, State::Cancelled, Reason::Cancelled);
#endif
  }
}

#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
bool Executor::graspRampActive(uint32_t ordinal) const {
  if (!active_ || active_->state != State::Running || active_->ordinal != ordinal) return false;
  const auto& r = active_->request;
  return r.motor == 1 && r.pwm == -GRASP_PWM && r.durationMs == GRASP_DURATION_MS && hasGraspRampId(r);
}

bool Executor::pulseOutputAllowed(uint32_t ordinal, uint32_t start, uint32_t cutoff,
                                  uint8_t motor, int16_t pwm) const {
  if (!active_ || active_->state != State::Running || active_->ordinal != ordinal ||
      active_->startedAtMs != start) return false;
  const auto& r = active_->request;
  if (r.kind != Kind::Pulse || r.motor != motor || !validRequest(r) || sequenceCutoff(r) != cutoff)
    return false;
  return r.pwm < 0 ? pwm < 0 && pwm >= r.pwm : pwm > 0 && pwm <= r.pwm;
}

void Executor::plannedStop(uint32_t now) {
  tick(now);
  if (active_ && active_->state == State::Running)
    finish(now, State::Completed, Reason::PlannedStop);
}
#endif

void Executor::cancel(uint32_t now, Reason reason) {
  if (!active_) return;
  const bool unknown = active_->state == State::OutcomeUnknown;
  if (unknown && active_->outputOff) return;
  finish(now, unknown ? State::OutcomeUnknown : State::Cancelled,
         unknown ? active_->reason : reason, unknown && active_->targetReached);
}

LookupResult Executor::find(const char* bootId, const char* commandId) const {
  if (!initialized_ || !validId(bootId, sizeof(bootId_)) || !validId(commandId, sizeof(Request().commandId)))
    return {LookupCode::Invalid, nullptr};
  if (strcmp(bootId, bootId_) != 0) return {LookupCode::BootMismatch, nullptr};
  for (size_t i = 0; i < registry_.count(); ++i) {
    const Record* record = registry_.at(i);
    if (strcmp(record->request.commandId, commandId) == 0) return {LookupCode::Found, record};
  }
  return {LookupCode::NotFound, nullptr};
}

const char* toString(Kind value) {
  switch (value) { case Kind::Pulse: return "pulse"; case Kind::Shoulder: return "shoulder"; }
  return "invalid";
}
const char* toString(State value) {
  switch (value) {
    case State::Running: return "running";
    case State::Completed: return "completed";
    case State::TimedOut: return "timed_out";
    case State::Cancelled: return "cancelled";
    case State::Failed: return "failed";
    case State::OutcomeUnknown: return "outcome_unknown";
  }
  return "invalid";
}
const char* toString(Reason value) {
  switch (value) {
    case Reason::None: return "none";
    case Reason::PlannedStop: return "planned_stop";
    case Reason::WristSetup: return "wrist_setup_window";
    case Reason::StopWindow: return "m3_stop_window";
    case Reason::DurationElapsed: return "duration_elapsed";
    case Reason::DeadlineExceeded: return "deadline_exceeded";
    case Reason::TargetReached: return "target_reached";
    case Reason::ControllerFailed: return "controller_failed";
    case Reason::Cancelled: return "cancelled";
    case Reason::SafetyBlocked: return "safety_blocked";
    case Reason::StartFailed: return "start_failed";
    case Reason::OutputUnconfirmed: return "output_unconfirmed";
    case Reason::OperatorOverride: return "operator_override";
    case Reason::StateChanged: return "state_changed";
  }
  return "invalid";
}
const char* toString(SubmitCode value) {
  switch (value) {
    case SubmitCode::Accepted: return "accepted";
    case SubmitCode::Duplicate: return "duplicate";
    case SubmitCode::Conflict: return "conflict";
    case SubmitCode::Invalid: return "invalid";
    case SubmitCode::BootMismatch: return "boot_mismatch";
    case SubmitCode::Busy: return "busy";
    case SubmitCode::RegistryFull: return "registry_full";
    case SubmitCode::SafetyBlocked: return "safety_blocked";
  }
  return "invalid";
}
const char* toString(LookupCode value) {
  switch (value) {
    case LookupCode::Found: return "found";
    case LookupCode::NotFound: return "not_found";
    case LookupCode::BootMismatch: return "boot_mismatch";
    case LookupCode::Invalid: return "invalid";
  }
  return "invalid";
}
} // namespace bounded
