#ifndef MOTIONBRAIN_BOUNDED_ACTION_EXECUTOR_H
#define MOTIONBRAIN_BOUNDED_ACTION_EXECUTOR_H

#include "action_registry.h"

namespace bounded {

#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
#if !MOTIONBRAIN_DUAL_VIEW_SEQUENCE || MOTIONBRAIN_M3_OUTPUT_MEASUREMENT || MOTIONBRAIN_ENABLE_M4_GOAL_GUARD || MOTIONBRAIN_M4_MOTION_TRACE
#error "Dual-view sequence v2 requires exclusive control"
#endif
// M3 단발에서 쓰던 100ms를 5축 OFF 기록과 종료 처리에 남긴다.
constexpr uint32_t STOP_RESERVE_MS = 100;
// 1ms 타이머의 호출 지연과 PWM 쓰기 후 시각 기록을 위해 먼저 차단한다.
constexpr uint32_t PULSE_CUTOFF_LEAD_MS = 3;
constexpr uint32_t SHOULDER_DOWN_CUTOFF_MS = 650;
// 기존 왕복과 같은 각도라도 근접 하강은 명령 ID에서 구분한다.
inline bool isDepthDescent(const Request& r) {
  constexpr char prefix[] = "auto-m4-255-d3e970a1";
  return !strncmp(r.commandId, prefix, sizeof(prefix) - 1);
}
#endif

#if MOTIONBRAIN_M3_RETURN_MEASUREMENT && !MOTIONBRAIN_M3_OUTPUT_MEASUREMENT
#error "M3 return requires the single-use M3 output guards"
#endif
#if MOTIONBRAIN_M3_SAMPLE_MEASUREMENT && (!MOTIONBRAIN_M3_OUTPUT_MEASUREMENT || MOTIONBRAIN_M3_RETURN_MEASUREMENT)
#error "M3 sample requires the single-use M3 descent guards and cannot be combined with return"
#endif
#if MOTIONBRAIN_M3_OUTPUT_MEASUREMENT
#if !MOTIONBRAIN_DUAL_VIEW_SEQUENCE || !MOTIONBRAIN_DUAL_VIEW_TIMER || !MOTIONBRAIN_ENABLE_BOUNDED_ACTIONS || MOTIONBRAIN_ENABLE_M4_GOAL_GUARD || MOTIONBRAIN_M4_MOTION_TRACE
#error "M3 output measurement requires the exclusive dual-view timer and sequence stop checks"
#endif
#if MOTIONBRAIN_M3_RETURN_MEASUREMENT
constexpr char M3_MEASUREMENT_PREFIX[] = "return-m3-";
constexpr int M3_MEASUREMENT_DIRECTION = -1;
#elif MOTIONBRAIN_M3_SAMPLE_MEASUREMENT
constexpr char M3_MEASUREMENT_PREFIX[] = "sample-m3-";
constexpr int M3_MEASUREMENT_DIRECTION = 1;
#else
constexpr char M3_MEASUREMENT_PREFIX[] = "measure-m3-";
constexpr int M3_MEASUREMENT_DIRECTION = 1;
#endif
constexpr size_t M3_PREFIX_LENGTH = sizeof(M3_MEASUREMENT_PREFIX) - 1;
constexpr int16_t M3_MEASUREMENT_MAX_PWM = 178;
constexpr int16_t M3_MEASUREMENT_PWM = M3_MEASUREMENT_DIRECTION * M3_MEASUREMENT_MAX_PWM;
constexpr uint32_t M3_CUTOFF_MS = 1100;
constexpr uint32_t M3_DEADLINE_MS = 1200;
#elif MOTIONBRAIN_M3_STOP_WINDOW || MOTIONBRAIN_DUAL_VIEW_SEQUENCE
constexpr uint32_t M3_CUTOFF_MS = 540;
constexpr uint32_t M3_DEADLINE_MS = 550;
#endif

#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE
constexpr uint32_t WRIST_CUTOFF_MS = 790;
constexpr uint32_t WRIST_DEADLINE_MS = 800;
inline bool wristSetup(const Request& r) {
  return !strncmp(r.commandId, "seq-m2-", 7);
}
inline bool sequenceApproach(const Request& r) {
#if MOTIONBRAIN_M3_OUTPUT_MEASUREMENT
  return r.kind == Kind::Pulse && r.motor == 3 && r.pwm == M3_MEASUREMENT_PWM &&
         r.durationMs == M3_DEADLINE_MS;
#else
  return r.kind == Kind::Pulse && r.motor == 3 && r.pwm == 95 && r.durationMs == M3_DEADLINE_MS;
#endif
}
// 무하중 2초 계측만 종료 처리에 150ms를 남긴다. 목표 도달로 간주하지 않는다.
inline uint32_t shoulderCalibrationCutoff(const Request& r) {
  return r.kind == Kind::Shoulder && r.motor == 4 && r.durationMs == 2000 &&
         !strncmp(r.commandId, "cal-m4-", 7) ? 1850 : 0;
}
inline uint32_t sequenceCutoff(const Request& r) {
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  return r.kind == Kind::Pulse ? r.durationMs - STOP_RESERVE_MS - PULSE_CUTOFF_LEAD_MS : 0;
#else
  return wristSetup(r) ? WRIST_CUTOFF_MS : sequenceApproach(r) ? M3_CUTOFF_MS : 0;
#endif
}
#endif

// The adapter must make stop unconditional (including faults/disarmed state).
// outputIsOff confirms the driver's software state, not measured electrical or
// mechanical stopping. All calls are synchronous on the firmware control loop.
class Port {
public:
  virtual ~Port() {}
  virtual bool allowed() const = 0;
  virtual uint8_t motorDefaultSpeed() const { return 0; }
  virtual bool idle() const = 0;
  virtual bool start(const Request& request) = 0;
  virtual void stop(const Request& request, Reason reason) = 0;
  virtual bool outputIsOff(const Request& request) const = 0;
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  virtual bool windowOutputVerified(const Request& request, uint32_t startMs, Reason reason,
                                    bool& requestedPulsePwmReached) const = 0;
#elif MOTIONBRAIN_DUAL_VIEW_SEQUENCE
  virtual bool windowOutputVerified(const Request& request, uint32_t startMs, Reason reason) const = 0;
#endif
  virtual ShoulderResult shoulderResult() const = 0;
  // Production adapters return millis() here to include synchronous stop latency.
  virtual uint32_t afterStopTime(uint32_t decisionNow) const { return decisionNow; }
};

class Executor {
public:
  static const uint32_t MAX_DURATION_MS = 10000;
  Executor(Port& port, const char* bootId);
  SubmitResult submit(const Request& request, uint32_t now);
  void tick(uint32_t now);
  void cancel(uint32_t now, Reason reason = Reason::Cancelled);
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  void plannedStop(uint32_t now);
  bool releasePending() const;
  bool graspRampActive(uint32_t ordinal) const;
  bool pulseOutputAllowed(uint32_t ordinal, uint32_t start, uint32_t cutoff,
                          uint8_t motor, int16_t pwm) const;
  bool sequenceLocked() const {
    if (!registry_.count()) return false;
    const Record& last = *registry_.at(registry_.count()-1);
    return last.state != State::Running &&
      (last.state != State::Completed || !last.outputOff || last.overrunMs);
  }
#endif
  LookupResult find(const char* bootId, const char* commandId) const;
  bool active() const { return active_ != nullptr; }
  uint32_t activeOrdinal() const { return active_ ? active_->ordinal : 0; }
  const char* bootId() const { return bootId_; }
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE
  bool stopOverrun() const {
    return registry_.count() && registry_.at(registry_.count() - 1)->overrunMs;
  }
#endif
  const ActionRegistry& registry() const { return registry_; }
private:
  Port& port_;
  char bootId_[33];
  ActionRegistry registry_;
  Record* active_;
  bool initialized_;
  static bool validRequest(const Request& request);
  static bool samePayload(const Request& left, const Request& right);
  void finish(uint32_t now, State state, Reason reason, bool targetReached = false);
};

} // namespace bounded
#endif
