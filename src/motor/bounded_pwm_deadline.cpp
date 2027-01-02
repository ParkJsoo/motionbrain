// The main loop and the ESP timer task share only the PWM cutoff. State
// reconciliation and output journal publication stay on the main loop.
#if MOTIONBRAIN_DUAL_VIEW_TIMER
#include "motor_driver.h"
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
#include "control/bounded_action_service.h"
#include "network/manual_control_lease.h"
#elif MOTIONBRAIN_M3_OUTPUT_MEASUREMENT
#include "control/bounded_action_executor.h"
#endif
#include "control/wrist_stage_trace.h"
#include "control/m4_motion_trace.h"
#include <esp_timer.h>
#if MOTIONBRAIN_ENABLE_WHOLE_ARM_POLICY || MOTIONBRAIN_ENABLE_FINITE_PROFILE_DRIVER
#error "Dual-view PWM deadline must own the motor driver's PWM write path"
#endif
namespace {
constexpr uint32_t CONTROL_LEASE_MS = 150;
struct Deadline {
  SemaphoreHandle_t mutex = nullptr;
  esp_timer_handle_t timer = nullptr;
  uint32_t start = 0, duration = 0, lastService = 0, zeroAt = 0;
  uint8_t motor = 0, channel = 0;
  bool expired = false, stalled = false, pending = false;
#if MOTIONBRAIN_WRIST_STAGE_TRACE
  wrist_trace::Cutoff cut{};
#endif
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
#if !MOTIONBRAIN_MANUAL_ONLY
  uint64_t pulseEpoch = 0;
#endif
  struct Manual {
    uint32_t acceptedAt;
    uint8_t channel;
    bool armed, driving;
  } manual[MotorControl::NUM_MOTORS]{};
  // 각 축은 제어 스레드가 기록을 비우기 전까지 재시작할 수 없다.
  struct Off { uint32_t at; uint8_t motor; } off[MotorControl::NUM_MOTORS]{};
  uint8_t count = 0;
  uint32_t writtenAt[MotorControl::NUM_MOTORS]{};
  uint8_t timerOffMask = 0;
#endif
} guard;

#if MOTIONBRAIN_WRIST_STAGE_TRACE
void expireLocked(wrist_trace::Source source, uint64_t entered) {
  const uint64_t acquired = wrist_trace::now();
#else
void expireLocked() {
#endif
  const uint32_t now = millis();
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  for (uint8_t i = 0; i < MotorControl::NUM_MOTORS; ++i) {
    auto& m = guard.manual[i];
    if (!m.armed || now - m.acceptedAt < manual_control::TTL_MS) continue;
    if (m.driving) {
      ledcWrite(m.channel, 0);
      guard.timerOffMask |= 1u << i;
      guard.off[guard.count++] = {millis(), uint8_t(i + 1)};
    }
    m.armed = m.driving = false;
  }
#endif
  if (!guard.motor || guard.expired) return;
  const uint32_t age = now - guard.start;
  const uint32_t sinceService = now - guard.lastService;
  if (age < guard.duration && sinceService < CONTROL_LEASE_MS) return;
  // Preserve whichever deadline was first, including after millis rollover.
  guard.stalled = sinceService >= CONTROL_LEASE_MS &&
    (age < guard.duration || sinceService - CONTROL_LEASE_MS > age - guard.duration);
#if MOTIONBRAIN_WRIST_STAGE_TRACE
  const uint64_t writing = wrist_trace::now();
#endif
  ledcWrite(guard.channel, 0);
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  guard.timerOffMask |= 1u << (guard.motor - 1);
#endif
  guard.zeroAt = millis();
#if MOTIONBRAIN_WRIST_STAGE_TRACE
  guard.cut = {source, entered, acquired, writing, wrist_trace::now(), guard.zeroAt, guard.stalled};
#endif
  guard.expired = guard.pending = true;
}
void timerTick(void*) {
#if MOTIONBRAIN_WRIST_STAGE_TRACE
  const uint64_t entered = wrist_trace::now();
#endif
  xSemaphoreTake(guard.mutex, portMAX_DELAY);
#if MOTIONBRAIN_WRIST_STAGE_TRACE
  expireLocked(wrist_trace::Timer, entered);
#else
  expireLocked();
#endif
  xSemaphoreGive(guard.mutex);
}
}

bool MotorControl::initBoundedDeadline() {
  if (guard.timer) return true;
  if (!guard.mutex) guard.mutex = xSemaphoreCreateMutex();
  if (!guard.mutex) return false;
  esp_timer_create_args_t cfg{};
  cfg.callback = timerTick;
  cfg.name = "mb_dual_cutoff";
  if (esp_timer_create(&cfg, &guard.timer) != ESP_OK) return false;
  if (esp_timer_start_periodic(guard.timer, 1000) == ESP_OK) return true;
  esp_timer_delete(guard.timer);
  guard.timer = nullptr;
  return false;
}

#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
// 제어 루프 전용. 타이머가 먼저 PWM을 끈 축은 주 루프에서 방향 핀과
// 속도를 정리할 때까지 비교하지 않는다. 쓰기 직후에는 1kHz 갱신을 기다린다.
void MotorControl::checkDriverOutputs() {
  if (!guard.mutex || driverBlocked()) return;
  xSemaphoreTake(guard.mutex, portMAX_DELAY);
  const uint32_t now = millis();
  for (uint8_t i = 0; i < NUM_MOTORS; ++i) {
    const uint8_t bit = 1u << i;
    if (((guard.timerOffMask & bit) && currentSpeed_[i]) || now - guard.writtenAt[i] < 2) continue;
    const auto observed = outputRegisters(i + 1);
    if (const char* reason = output_readback::mismatch(currentSpeed_[i], observed)) {
      latchDriverError(i + 1, currentSpeed_[i], observed, reason);
      break;
    }
    if (currentSpeed_[i]) checkedDriveMask_ |= bit;
  }
  xSemaphoreGive(guard.mutex);
}

bool MotorControl::armManualDeadline(uint8_t motor, uint32_t at, bool start) {
  if (!guard.timer || !isValidMotorId(motor)) return false;
  xSemaphoreTake(guard.mutex, portMAX_DELAY);
  expireLocked();
  publishBoundedCutoff();
  auto& m = guard.manual[motor-1];
  const bool ok = !guard.motor && !actionOrdinal_ && (start || m.armed) &&
                  millis() - at < manual_control::TTL_MS;
  if (ok) {
    m.channel = PWM_CHANNELS[motor-1];
    m.acceptedAt = at;
    m.armed = true;
    if (motor == MOTOR_1) manualGripRenewed_ = !start;
  }
  xSemaphoreGive(guard.mutex);
  return ok;
}
#endif

bool MotorControl::armBoundedDeadline(uint8_t motor, uint32_t startMs, uint32_t durationMs) {
  if (!guard.timer || !isValidMotorId(motor)) return false;
  xSemaphoreTake(guard.mutex, portMAX_DELAY);
  const bool available = !guard.motor && (millis() - startMs < durationMs);
  if (available) {
    guard.motor = motor;
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2 && !MOTIONBRAIN_MANUAL_ONLY
    // HardwarePort::start가 이 기한을 등록한 직후 한 번만 setSpeed를 호출한다.
    guard.pulseEpoch = controlEpoch(motor) + 1;
#endif
    guard.channel = PWM_CHANNELS[motor-1];
    guard.start = guard.lastService = startMs;
    guard.duration = durationMs;
    guard.stalled = guard.expired = guard.pending = false;
  }
  xSemaphoreGive(guard.mutex);
  return available;
}

#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2 && !MOTIONBRAIN_MANUAL_ONLY
// 제어 루프에서만 설정하는 축·시작·기한과 목표를 대조한다. 타이머가
// 변경하는 만료 여부는 PWM 쓰기 직전 잠금 안에서 별도로 확인한다.
bool MotorControl::pulseTargetsMatch() const {
  const auto* owner = BoundedActions::executor();
  if (!owner || !owner->active()) return !actionOrdinal_;
  const auto* record = owner->registry().at(owner->activeOrdinal()-1);
  if (!record || record->ordinal != actionOrdinal_) return false;
  const auto& r = record->request;
  if (record->state != bounded::State::Running || r.kind != bounded::Kind::Pulse) return true;
  if (guard.motor != r.motor || guard.pulseEpoch != controlEpoch(r.motor) ||
      guard.start != record->startedAtMs ||
      guard.duration != bounded::sequenceCutoff(r)) return false;
  for (uint8_t i = 0; i < NUM_MOTORS; ++i) {
    if (indexToMotorId(i) == r.motor) {
      if (targetSpeed_[i] != r.pwm) return false;
    } else if (targetSpeed_[i] || currentSpeed_[i] || enabled_[i]) return false;
  }
  return true;
}
#endif

bool MotorControl::serviceBoundedDeadline() {
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2 && !MOTIONBRAIN_MANUAL_ONLY
  // 목표 교체 직후 계획 정지나 자연 종료가 먼저 처리돼도 완료로 남기지 않는다.
  if (!pulseTargetsMatch()) return false;
#endif
#if MOTIONBRAIN_WRIST_STAGE_TRACE
  const uint64_t entered = wrist_trace::now();
#endif
  xSemaphoreTake(guard.mutex, portMAX_DELAY);
#if MOTIONBRAIN_WRIST_STAGE_TRACE
  expireLocked(wrist_trace::Service, entered);
#else
  expireLocked();
#endif
  const bool healthy = !guard.stalled;
  if (!guard.expired) guard.lastService = millis();
  xSemaphoreGive(guard.mutex);
  return healthy;
}

void MotorControl::publishBoundedCutoff() {
  // All callers hold guard.mutex and run on the control thread.
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  for (uint8_t i = 0; i < guard.count; ++i) {
    const auto& off = guard.off[i];
    outputLog_.append(off.at, 0, off.motor, 0, bounded::OutputReason::ForcedOff);
  }
  guard.count = 0;
#endif
  if (guard.pending) {
#if MOTIONBRAIN_WRIST_STAGE_TRACE
    wrist_trace::cutoff(guard.cut);
#endif
    outputLog_.append(guard.zeroAt, actionOrdinal_, guard.motor, 0, bounded::OutputReason::ForcedOff);
#if MOTIONBRAIN_M4_MOTION_TRACE
    m4_trace::written(actionOrdinal_, guard.motor, 0, guard.zeroAt, true);
#endif
    guard.pending = false;
  }
}

bool MotorControl::writeBoundedPwm(uint8_t motor, int16_t speed, bounded::OutputReason reason) {
#if MOTIONBRAIN_M4_MOTION_TRACE
  uint32_t writtenAt = 0;
#endif
#if MOTIONBRAIN_WRIST_STAGE_TRACE
  const uint64_t entered = wrist_trace::now();
  uint32_t at = 0;
  uint64_t sample = 0;
#endif
  if (guard.mutex) xSemaphoreTake(guard.mutex, portMAX_DELAY);
#if MOTIONBRAIN_WRIST_STAGE_TRACE
  expireLocked(wrist_trace::Driver, entered);
#else
  expireLocked();
#endif
  publishBoundedCutoff();
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  auto& lease = guard.manual[motor-1];
  const bool manual = speed && lease.armed && !actionOrdinal_ && !guard.motor &&
                      BoundedActions::manualOutputAllowed(motor, speed > 0);
#if MOTIONBRAIN_MANUAL_ONLY
  const bool allowed = !speed || manual;
#else
  const auto* owner = BoundedActions::executor();
  const bool allowed = !speed || manual || (actionOrdinal_ && guard.motor == motor && !guard.expired &&
      (motor == MOTOR_4 || (owner && owner->pulseOutputAllowed(
          actionOrdinal_, guard.start, guard.duration, motor, speed))));
#endif
#elif MOTIONBRAIN_M3_OUTPUT_MEASUREMENT
  const bool allowed = !speed || (guard.motor == MOTOR_3 && motor == MOTOR_3 &&
    guard.duration == bounded::M3_CUTOFF_MS && !guard.expired && actionOrdinal_ == 1 &&
    bounded::M3_MEASUREMENT_DIRECTION * speed > 0 &&
    bounded::M3_MEASUREMENT_DIRECTION * speed <= bounded::M3_MEASUREMENT_MAX_PWM);
#else
  const bool allowed = !speed || !guard.motor || (motor == guard.motor && !guard.expired);
#endif
  if (allowed) {
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
    lease.driving = manual;
    if (!speed) lease.armed = false;
#endif
    ledcWrite(PWM_CHANNELS[motor-1], static_cast<uint8_t>(speed < 0 ? -speed : speed));
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
    guard.writtenAt[motor-1] = millis();
    guard.timerOffMask &= ~(1u << (motor-1));
#endif
#if MOTIONBRAIN_WRIST_STAGE_TRACE
    at = recordActualWrite(motor, speed, reason, actionOrdinal_);
    sample = wrist_trace::now();
#elif MOTIONBRAIN_M4_MOTION_TRACE
    writtenAt = recordActualWrite(motor, speed, reason, actionOrdinal_);
#else
    recordActualWrite(motor, speed, reason, actionOrdinal_);
#endif
  }
  if (guard.mutex) xSemaphoreGive(guard.mutex);
#if MOTIONBRAIN_WRIST_STAGE_TRACE
  if (allowed) wrist_trace::written(actionOrdinal_, motor, speed, at, sample);
#elif MOTIONBRAIN_M4_MOTION_TRACE
  if (allowed) m4_trace::written(actionOrdinal_, motor, speed, writtenAt, false);
#endif
  return allowed;
}

void MotorControl::releaseBoundedDeadline() {
  xSemaphoreTake(guard.mutex, portMAX_DELAY);
  publishBoundedCutoff();
  guard.motor = 0;
  xSemaphoreGive(guard.mutex);
}

const bounded::AppliedOutputLog& MotorControl::outputLog() const {
  if (guard.mutex) {
    xSemaphoreTake(guard.mutex, portMAX_DELAY);
    const_cast<MotorControl*>(this)->publishBoundedCutoff();
    xSemaphoreGive(guard.mutex);
  }
  return outputLog_;
}
#endif
