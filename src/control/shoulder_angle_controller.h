#ifndef CONTROL_SHOULDER_ANGLE_CONTROLLER_H
#define CONTROL_SHOULDER_ANGLE_CONTROLLER_H

#include <Arduino.h>
#include <stdint.h>
#include "motor/pwm_scale.h"

// Commissioning candidate only; the default firmware retains 35% / 250 ms.
#ifndef MOTIONBRAIN_ENABLE_BOUNDED_SHOULDER_DOWN_CORRECTION
#define MOTIONBRAIN_ENABLE_BOUNDED_SHOULDER_DOWN_CORRECTION 0
#endif

class SystemStateManager;
class RobotArm;
class MotorControl;
class SafetyMonitor;
class ShoulderAngleSensor;

enum class ShoulderAngleStopReason : uint8_t {
  NONE = 0,
  TARGET_REACHED,
  TARGET_MISSED,
  TIMEOUT,
  SENSOR_FAULT,
  SAFETY_BLOCK,
  STATE_CHANGED,
  NO_PROGRESS,
  MANUAL_STOP,
  OVERRIDDEN,
  START_FAILED,
  SOFT_LIMIT
};

/**
 * Conservative absolute-angle controller for the M4 shoulder joint.
 *
 * The provisional soft limits use the front/rear endpoints observed with the
 * current whole-arm posture and 222.80 deg shoulder zero. They are a
 * conditional M4 envelope, not a global mechanical hard-stop specification for
 * every elbow/wrist/gripper pose.
 */
class ShoulderAngleController {
public:
  static constexpr float SOFT_MIN_DEGREES = 122.08f;
  static constexpr float SOFT_MAX_DEGREES = 301.02f;
  // External acceptance remains +/-0.50 deg. TARGET_REACHED uses a tighter
  // window so one AS5600 step of post-stop variation stays inside acceptance.
  static constexpr float TARGET_TOLERANCE_DEGREES = 0.50f;
  static constexpr float SETTLED_SUCCESS_TOLERANCE_DEGREES = 0.40f;
  static constexpr float STOP_THRESHOLD_WINDOW_DEGREES = 0.35f;
  static constexpr float SLOW_ZONE_DEGREES = 1.5f;
  static constexpr float UP_STOP_LEAD_DEGREES = 0.90f;
  static constexpr float DOWN_STOP_LEAD_DEGREES = 1.50f;
  static constexpr uint32_t SETTLE_TIME_MS = 600;
  static constexpr float CORRECTION_CUTOFF_ERROR_DEGREES = 0.20f;
  static constexpr uint8_t UP_CORRECTION_PERCENT = 75;
#if MOTIONBRAIN_ENABLE_BOUNDED_SHOULDER_DOWN_CORRECTION
  // 과거 실험 빌드는 해당 기본 속도로 환산한다. 가속 시간도 타이머에 포함한다.
  // This increases bounded output energy; it is not physical validation.
  static constexpr uint8_t DOWN_CORRECTION_PERCENT = 75;
#else
  static constexpr uint8_t DOWN_CORRECTION_PERCENT = 35;
#endif
  // Upward loaded moves need enough time for MotorControl's 50 ms / 10-count
  // PWM ramp to cross static friction. Target cutoff, timeout, and the six
  // attempt cap still bound the correction before this maximum duration.
  static constexpr uint32_t UP_CORRECTION_PULSE_MS = 500;
#if MOTIONBRAIN_ENABLE_BOUNDED_SHOULDER_DOWN_CORRECTION
  static constexpr uint32_t DOWN_CORRECTION_PULSE_MS = 500;
#else
  static constexpr uint32_t DOWN_CORRECTION_PULSE_MS = 250;
#endif
  // Keep correction pulses unchanged, but allow two additional bounded
  // attempts for small moves that settle just outside acceptance.
  static constexpr uint8_t MAX_CORRECTION_ATTEMPTS = 6;
  static constexpr uint8_t DEFAULT_PERCENT = 100;
  static constexpr uint8_t MIN_DRIVE_PERCENT = MOTIONBRAIN_LEGACY_PWM_SCALE ? 75 : 1;
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  static constexpr uint8_t SLOW_PERCENT = 60;
#else
  static constexpr uint8_t SLOW_PERCENT = 75;
#endif
  static constexpr uint32_t SENSOR_STALE_MS = 150;
  static constexpr uint32_t COMMAND_TIMEOUT_MS = 10000;
  static constexpr uint32_t PROGRESS_GRACE_MS = 900;
  static constexpr uint32_t PROGRESS_TIMEOUT_MS = 900;
  static constexpr float MIN_PROGRESS_DEGREES = 0.20f;

  ShoulderAngleController();

  void init(SystemStateManager* systemState,
            RobotArm* robotArm,
            MotorControl* motorControl,
            SafetyMonitor* safetyMonitor,
            ShoulderAngleSensor* sensor);
  void update();

  bool isReady() const;
  bool isActive() const;
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  bool boundedAngle(float& angle) const;
  void settleAtCutoff();
#endif
  bool startAbsolute(float targetDegrees, uint8_t percent,
                     char* message, size_t messageSize, uint32_t sequenceDurationMs = 0,
                     bool depthDescent = false);
  bool cancel(ShoulderAngleStopReason reason, const char* detail = nullptr);
  bool manualDirectionAllowed(bool directionUp,
                              char* message = nullptr,
                              size_t messageSize = 0) const;
  void appendCollectionStatusJson(String& json) const;
  void appendShoulderStatusJson(String& json) const;

  float getTargetDegrees() const;
  float getCurrentDegrees() const;
  float getErrorDegrees() const;
  float getStartDegrees() const;
  float getFinalErrorDegrees() const;
  uint8_t getRequestedPercent() const;
  uint8_t getAppliedPercent() const;
  uint32_t getElapsedMs() const;
  uint32_t getProcessedSamples() const;
  ShoulderAngleStopReason getLastStopReason() const;
  const char* getLastStopReasonString() const;

  static const char* stopReasonToString(ShoulderAngleStopReason reason);

private:
  SystemStateManager* systemState_;
  RobotArm* robotArm_;
  MotorControl* motorControl_;
  SafetyMonitor* safetyMonitor_;
  ShoulderAngleSensor* sensor_;
  bool active_;
  bool settling_;
  bool correcting_;
  bool directionUp_;
  float targetDegrees_;
  float stopThresholdDegrees_;
  float startDegrees_;
  float currentDegrees_;
  float finalErrorDegrees_;
  float progressReferenceDegrees_;
  uint8_t requestedPercent_;
  uint8_t appliedPercent_;
  uint32_t startedAtMs_;
  uint32_t settleStartedAtMs_;
  uint32_t correctionStartedAtMs_;
  uint32_t lastProgressMs_;
  uint32_t lastSensorUpdateMs_;
  uint32_t processedSamples_;
  uint8_t correctionAttempts_;
  ShoulderAngleStopReason lastStopReason_;
  bool manualGuardBlocked_;
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  struct ManualFeedback {
    int16_t peak = 0;
    uint32_t start = 0, last = 0, samples = 0;
    float firstDeg = 0, lastDeg = 0;
  } feedback_;
  uint32_t feedbackCursor_ = 0;
  void observeManualDrive();
  void recordManualWrite(int16_t speed, uint32_t at);
#endif

  bool sensorAllowsMotion() const;
  uint8_t correctionPercent() const;
  uint32_t correctionPulseMs() const;
  bool applyDrive(uint8_t percent);
  void enforceManualDriveLimits();
  void beginSettling();
  bool beginCorrection(uint32_t now);
  void stopInternal(ShoulderAngleStopReason reason, const char* detail);
};

#endif // CONTROL_SHOULDER_ANGLE_CONTROLLER_H
