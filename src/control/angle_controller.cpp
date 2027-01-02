#include "control/finite_profile_legacy_guard.h"
#include "control/command.h"
#include "control/angle_controller.h"

#include <math.h>
#include <stdio.h>
#include "control/event_log.h"
#include "debug/debug_log.h"
#include "motion/robot_arm.h"
#include "safety/safety_monitor.h"
#include "system/system_init.h"

namespace {

const char* directionToString(MotionDirection direction) {
  switch (direction) {
    case MotionDirection::LEFT:  return "left";
    case MotionDirection::RIGHT: return "right";
    default:                     return "unknown";
  }
}

} // namespace

extern EventLog eventLog;

AngleController::AngleController()
  : systemState_(nullptr)
  , robotArm_(nullptr)
  , safetyMonitor_(nullptr)
  , active_(false)
  , direction_(MotionDirection::LEFT)
  , targetDegrees_(0.0f)
  , accumulatedSignedDegrees_(0.0f)
  , percent_(DEFAULT_SPEED)
  , startedAtMs_(0)
  , timeoutMs_(0)
  , lastTransitionMs_(0)
  , lastSampleStampMs_(0)
  , processedSamples_(0)
  , hasSample_(false)
  , lastRateDegreesPerSecond_(0.0f)
  , lastStopReason_(AngleControllerStopReason::NONE) {
}

void AngleController::init(SystemStateManager* systemState, RobotArm* robotArm, SafetyMonitor* safetyMonitor) {
  systemState_ = systemState;
  robotArm_ = robotArm;
  safetyMonitor_ = safetyMonitor;
  DebugLog::info("Angle controller initialized (base only, tolerance=%.1fdeg, max_target=%.1fdeg)",
                 TARGET_TOLERANCE_DEGREES, MAX_TARGET_DEGREES);
}

void AngleController::update(const SensorSnapshot& snapshot) {
  if (!active_) {
    return;
  }

  if (systemState_ == nullptr || robotArm_ == nullptr || safetyMonitor_ == nullptr) {
    stopInternal(AngleControllerStopReason::START_FAILED, "dependencies missing");
    return;
  }

  if (safetyMonitor_->isMotionBlocked()) {
    stopInternal(AngleControllerStopReason::SENSOR_BLOCK, safetyMonitor_->getBlockReasonString());
    return;
  }

  if (systemState_->getState() != SystemState::ARMED) {
    stopInternal(AngleControllerStopReason::STATE_CHANGED, systemState_->getStateString());
    return;
  }

  uint32_t now = millis();
  if ((now - startedAtMs_) >= FEEDBACK_CHECK_DELAY_MS && !hasRotationFeedback()) {
    stopInternal(AngleControllerStopReason::NO_ROTATION_FEEDBACK, "imu not moving with base?");
    return;
  }

  if ((now - startedAtMs_) >= timeoutMs_) {
    stopInternal(AngleControllerStopReason::TIMEOUT, nullptr);
    return;
  }

  if (!snapshot.connected || !snapshot.imuOk || !snapshot.gyroZPresent ||
      !isfinite(snapshot.gyroZ) ||
      now - snapshot.lastUpdateMs > SafetyMonitor::SENSOR_STALE_MS) {
    stopInternal(AngleControllerStopReason::SENSOR_BLOCK, "invalid base gyro sample");
    return;
  }

  // Do not integrate time before this command, even with a fresh cached snapshot.
  if (!hasSample_ && now - snapshot.lastUpdateMs > now - startedAtMs_) {
    return;
  }
  const uint32_t sampleStampMs = snapshot.clock == SensorClock::RECEIPT
    ? snapshot.lastUpdateMs : snapshot.sourceTimestampMs;
  if (!hasSample_) {
    hasSample_ = true;
    sampleClock_ = snapshot.clock;
    firstSampleStampMs_ = sampleStampMs;
    firstSampleReceivedMs_ = snapshot.lastUpdateMs;
    lastSampleReceivedMs_ = snapshot.lastUpdateMs;
    lastSampleStampMs_ = sampleStampMs;
    lastRateDegreesPerSecond_ = getSignedRateDegreesPerSecond(snapshot);
    systemState_->resetTimeout();
    return;
  }

  // Unsigned subtraction preserves a short interval across UINT32_MAX.
  // A backwards jump or a stalled source must not advance the sequence.
  const uint32_t dtMs = sampleStampMs - lastSampleStampMs_;
  const uint32_t receiptDt = snapshot.lastUpdateMs - lastSampleReceivedMs_;
  const uint32_t sourceElapsed = sampleStampMs - firstSampleStampMs_;
  const uint32_t receiptElapsed = snapshot.lastUpdateMs - firstSampleReceivedMs_;
  if (snapshot.clock != sampleClock_ || dtMs > SafetyMonitor::SENSOR_STALE_MS ||
      receiptDt > SafetyMonitor::SENSOR_STALE_MS || dtMs > receiptDt + MAX_SOURCE_LEAD_MS ||
      sourceElapsed > receiptElapsed + MAX_SOURCE_LEAD_MS ||
      now - lastSampleReceivedMs_ > SafetyMonitor::SENSOR_STALE_MS) {
    stopInternal(AngleControllerStopReason::SENSOR_BLOCK, "invalid base sample interval");
    return;
  }
  if (dtMs == 0) {
    return;
  }

  lastSampleReceivedMs_ = snapshot.lastUpdateMs;
  lastSampleStampMs_ = sampleStampMs;
  lastRateDegreesPerSecond_ = getSignedRateDegreesPerSecond(snapshot);
  accumulatedSignedDegrees_ += lastRateDegreesPerSecond_ * (static_cast<float>(dtMs) / 1000.0f);
  processedSamples_++;
  systemState_->resetTimeout();

  if (hasReachedTarget()) {
    stopInternal(AngleControllerStopReason::TARGET_REACHED, nullptr);
  }
}

bool AngleController::isReady() const {
  return systemState_ != nullptr && robotArm_ != nullptr && safetyMonitor_ != nullptr;
}

bool AngleController::isActive() const {
  return active_;
}

bool AngleController::startRelative(MotionDirection direction, float targetDegrees, uint8_t percent,
                                    char* message, size_t messageSize) {
  if (!FiniteProfileLegacy::allowed(CommandType::BASE_ANGLE_RUN)) {
    if (message != nullptr && messageSize > 0)
      snprintf(message, messageSize, "Finite-profile output owner holds control");
    return false;
  }
  if (message != nullptr && messageSize > 0) {
    message[0] = '\0';
  }

  if (!isReady()) {
    if (message != nullptr && messageSize > 0) {
      snprintf(message, messageSize, "AngleController not initialized");
    }
    return false;
  }

  if (active_) {
    if (message != nullptr && messageSize > 0) {
      snprintf(message, messageSize, "Base angle control already active");
    }
    return false;
  }

  if (direction != MotionDirection::LEFT && direction != MotionDirection::RIGHT) {
    if (message != nullptr && messageSize > 0) {
      snprintf(message, messageSize, "Base angle direction must be left or right");
    }
    return false;
  }

  if (!isfinite(targetDegrees) || targetDegrees < MIN_TARGET_DEGREES || targetDegrees > MAX_TARGET_DEGREES) {
    if (message != nullptr && messageSize > 0) {
      snprintf(message, messageSize, "Target angle must be %.0f-%.0f deg",
               MIN_TARGET_DEGREES, MAX_TARGET_DEGREES);
    }
    return false;
  }

  if (percent == 0 || percent > 100) {
    if (message != nullptr && messageSize > 0) {
      snprintf(message, messageSize, "Base angle speed must be 1-100%%");
    }
    return false;
  }

  bool started = (direction == MotionDirection::LEFT)
    ? robotArm_->baseLeft(percent)
    : robotArm_->baseRight(percent);
  if (!started) {
    if (message != nullptr && messageSize > 0) {
      snprintf(message, messageSize, "Failed to start base motor");
    }
    return false;
  }

  active_ = true;
  direction_ = direction;
  targetDegrees_ = targetDegrees;
  accumulatedSignedDegrees_ = 0.0f;
  percent_ = percent;
  startedAtMs_ = millis();
  timeoutMs_ = computeTimeoutMs(targetDegrees);
  lastTransitionMs_ = startedAtMs_;
  lastSampleStampMs_ = 0;
  processedSamples_ = 0;
  hasSample_ = false;
  lastRateDegreesPerSecond_ = 0.0f;
  lastStopReason_ = AngleControllerStopReason::NONE;

  DebugLog::info("[ANGLE] Base relative start: dir=%s target=%.1fdeg speed=%u%% timeout=%lums",
                 directionToString(direction_), targetDegrees_, percent_, timeoutMs_);
  String startDetail = "dir=" + String(directionToString(direction_)) +
                       " target_deg=" + String(targetDegrees_, 1) +
                       " speed_pct=" + String(percent_);
  eventLog.push("base_angle", "BASE_ANGLE_START", EventSeverity::INFO, startDetail.c_str());

  if (message != nullptr && messageSize > 0) {
    snprintf(message, messageSize, "Base angle %s %.1f deg at %u%%",
             directionToString(direction_), targetDegrees_, percent_);
  }
  return true;
}

bool AngleController::cancel(AngleControllerStopReason reason, const char* detail) {
  if (!active_) {
    return false;
  }

  stopInternal(reason, detail);
  return true;
}

MotionDirection AngleController::getDirection() const {
  return direction_;
}

const char* AngleController::getDirectionString() const {
  return directionToString(direction_);
}

float AngleController::getTargetDegrees() const {
  return targetDegrees_;
}

float AngleController::getAccumulatedDegrees() const {
  float signedCurrent = getSignedCurrentDegrees();
  return signedCurrent < 0.0f ? -signedCurrent : signedCurrent;
}

float AngleController::getRemainingDegrees() const {
  float remaining = targetDegrees_ - getAccumulatedDegrees();
  return remaining > 0.0f ? remaining : 0.0f;
}

uint8_t AngleController::getPercent() const {
  return percent_;
}

uint32_t AngleController::getElapsedMs() const {
  if (!active_) {
    return 0;
  }
  return millis() - startedAtMs_;
}

uint32_t AngleController::getTimeoutMs() const {
  return timeoutMs_;
}

uint32_t AngleController::getLastTransitionMs() const {
  return lastTransitionMs_;
}

uint32_t AngleController::getProcessedSamples() const {
  return processedSamples_;
}

float AngleController::getLastRateDegreesPerSecond() const {
  return lastRateDegreesPerSecond_;
}

AngleControllerStopReason AngleController::getLastStopReason() const {
  return lastStopReason_;
}

const char* AngleController::getLastStopReasonString() const {
  return stopReasonToString(lastStopReason_);
}

const char* AngleController::stopReasonToString(AngleControllerStopReason reason) {
  switch (reason) {
    case AngleControllerStopReason::NONE:           return "NONE";
    case AngleControllerStopReason::TARGET_REACHED: return "TARGET_REACHED";
    case AngleControllerStopReason::TIMEOUT:        return "TIMEOUT";
    case AngleControllerStopReason::NO_ROTATION_FEEDBACK: return "NO_ROTATION_FEEDBACK";
    case AngleControllerStopReason::SENSOR_BLOCK:   return "SENSOR_BLOCK";
    case AngleControllerStopReason::STATE_CHANGED:  return "STATE_CHANGED";
    case AngleControllerStopReason::MANUAL_STOP:    return "MANUAL_STOP";
    case AngleControllerStopReason::OVERRIDDEN:     return "OVERRIDDEN";
    case AngleControllerStopReason::START_FAILED:   return "START_FAILED";
    default:                                        return "UNKNOWN";
  }
}

float AngleController::inCommandDirection(float value) const {
  return direction_ == MotionDirection::LEFT ? value : -value;
}

float AngleController::getSignedCurrentDegrees() const {
  return accumulatedSignedDegrees_;
}

float AngleController::getSignedRateDegreesPerSecond(const SensorSnapshot& snapshot) const {
  float leftPositiveRate = GYRO_Z_LEFT_IS_POSITIVE ? snapshot.gyroZ : -snapshot.gyroZ;
  return leftPositiveRate;
}

uint32_t AngleController::computeTimeoutMs(float targetDegrees) const {
  return BASE_TIMEOUT_MS + static_cast<uint32_t>(targetDegrees * TIMEOUT_PER_DEGREE_MS);
}

bool AngleController::hasReachedTarget() const {
  // The minimum target equals the tolerance. Require actual signed progress too.
  const float required = fmaxf(MIN_PROGRESS_FOR_FEEDBACK_DEGREES,
                               targetDegrees_ - TARGET_TOLERANCE_DEGREES);
  return inCommandDirection(accumulatedSignedDegrees_) >= required;
}

bool AngleController::hasRotationFeedback() const {
  return inCommandDirection(accumulatedSignedDegrees_) >= MIN_PROGRESS_FOR_FEEDBACK_DEGREES ||
         inCommandDirection(lastRateDegreesPerSecond_) >= MIN_ROTATION_RATE_DPS;
}

void AngleController::stopInternal(AngleControllerStopReason reason, const char* detail) {
  // A sequence can advance as soon as TARGET_REACHED is published.
  if (robotArm_ == nullptr || !robotArm_->baseHardStop()) {
    reason = AngleControllerStopReason::SENSOR_BLOCK;
    detail = "base output cutoff failed";
  }

  float currentDegrees = getAccumulatedDegrees();
  uint32_t elapsedMs = active_ ? millis() - startedAtMs_ : 0;

  active_ = false;
  lastStopReason_ = reason;
  lastTransitionMs_ = millis();
  hasSample_ = false;

  char suffix[48] = {0};
  if (detail != nullptr && detail[0] != '\0') {
    snprintf(suffix, sizeof(suffix), " detail=%s", detail);
  }

  DebugLog::info("[ANGLE] Base relative stop: reason=%s current=%.1fdeg target=%.1fdeg elapsed=%lums samples=%lu last_rate=%.2fdps%s",
                 stopReasonToString(reason), currentDegrees, targetDegrees_, elapsedMs,
                 processedSamples_, lastRateDegreesPerSecond_, suffix);
  String stopDetail = "reason=" + String(stopReasonToString(reason)) +
                      " current_deg=" + String(currentDegrees, 1) +
                      " target_deg=" + String(targetDegrees_, 1);
  if (detail != nullptr && detail[0] != '\0') {
    stopDetail += " ";
    stopDetail += detail;
  }
  eventLog.push("base_angle",
                reason == AngleControllerStopReason::TARGET_REACHED ? "BASE_ANGLE_TARGET_REACHED" : "BASE_ANGLE_STOP",
                reason == AngleControllerStopReason::TARGET_REACHED ? EventSeverity::INFO : EventSeverity::WARN,
                stopDetail.c_str());
}
