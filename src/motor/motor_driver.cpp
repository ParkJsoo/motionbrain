#include "control/whole_arm_service.h"
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
#include "control/bounded_action_service.h"
#include "motion/robot_arm.h"
#include <soc/gpio_struct.h>
#include <soc/gpio_sig_map.h>
#include <soc/gpio_periph.h>
#if !MOTIONBRAIN_MANUAL_ONLY
#include <soc/ledc_struct.h>
#endif
#endif
#include "control/m4_goal_guard.h"
#include "motor_driver.h"
#include "control/wrist_stage_trace.h"
#include "debug/debug_log.h"
#include "safety/safety_monitor.h"
#include "system/system_init.h"  // SystemState enum 사용

// 전역 객체 참조 (main.cpp에 선언됨)
extern SystemStateManager systemState;
extern SafetyMonitor safetyMonitor;

// PWM 채널 배열 정의 (헤더 선언에 대응) — 산술 대신 명시적 배열로 채널 매핑
const uint8_t MotorControl::PWM_CHANNELS[MotorControl::NUM_MOTORS] = {
  PWM_CHANNEL_M1, PWM_CHANNEL_M2, PWM_CHANNEL_M3, PWM_CHANNEL_M4, PWM_CHANNEL_M5
};

const uint8_t MotorControl::PWM_PINS[MotorControl::NUM_MOTORS] = {
  PIN_PWMA_1, PIN_PWMB_1, PIN_PWMA_2, PIN_PWMB_2, PIN_PWMA_3
};

#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
MotorControl::OutputRegisters MotorControl::outputRegisters(uint8_t motorId) const {
  if (!motorId || motorId > NUM_MOTORS) return {};
  const uint8_t dir1[] = {PIN_AIN1_1, PIN_BIN1_1, PIN_AIN1_2, PIN_BIN1_2, PIN_AIN1_3};
  const uint8_t dir2[] = {PIN_AIN2_1, PIN_BIN2_1, PIN_AIN2_2, PIN_BIN2_2, PIN_AIN2_3};
  const uint8_t i = motorId - 1;
  const uint8_t channel = PWM_CHANNELS[i];
  const auto& route = GPIO.func_out_sel_cfg[PWM_PINS[i]];
  const bool routed = channel < 8 && route.func_sel == LEDC_HS_SIG_OUT0_IDX + channel && !route.inv_sel;
  const uint64_t levels = GPIO.out | (static_cast<uint64_t>(GPIO.out1.val) << 32);
  const auto bits = static_cast<uint8_t>(((levels >> dir1[i]) & 1) | (((levels >> dir2[i]) & 1) << 1));
  uint8_t mask = 0, high = 0;
  if (motorId == MOTOR_1) {
    // 입력이 켜진 방향 핀만 읽고 핀 모드나 PWM 신호는 건드리지 않는다.
    if (REG_READ(IO_MUX_GPIO16_REG) & FUN_IE) mask |= 1;
    if (REG_READ(IO_MUX_GPIO17_REG) & FUN_IE) mask |= 2;
    high = (GPIO.in >> PIN_AIN1_1) & mask;
  }
  return {ledcRead(channel), routed, bits, mask, high};
}

void MotorControl::latchDriverError(uint8_t motor, int16_t expected,
                                    OutputRegisters observed, const char* reason) {
  const uint8_t driver = getDriverId(motor);
  driverError_[driver] = true;
  if (!driverBlocked())
    firstFault_ = {millis(), uint8_t(driver + 1), motor, expected, observed, reason};
}

// 5축 정지 쓰기와 타이머 해제 후 호출한다. LEDC가 직전 주기를 가리킬
// 때만 한 주기 뒤 다시 읽는다. 기다리는 동안 타이머 잠금을 잡지 않는다.
bool MotorControl::confirmDriverOff() {
  bool waited = false;
  for (uint8_t motor = 1; motor <= NUM_MOTORS; ++motor) {
    auto sample = outputRegisters(motor);
    if (!waited && sample.dutyRaw && sample.pwmRouted && !sample.directionBits && !sample.inputHigh) {
      delayMicroseconds(1100);
      waited = true;
      sample = outputRegisters(motor);
    }
    if (const auto reason = output_readback::mismatch(0, sample)) {
      latchDriverError(motor, 0, sample, reason);
      systemState.transitionTo(SystemState::FAULT);
      return false;
    }
  }
  return true;
}

#if !MOTIONBRAIN_MANUAL_ONLY
MotorControl::GripperPins MotorControl::gripperPins() const {
  static_assert(PIN_AIN1_1 == 16 && PIN_AIN2_1 == 17 && PIN_PWMA_1 == 18 &&
                PWM_CHANNEL_M1 == 0, "M1 diagnostic mapping changed");
  GripperPins pins{};
  const uint32_t muxes[] = {REG_READ(IO_MUX_GPIO16_REG), REG_READ(IO_MUX_GPIO17_REG),
                            REG_READ(IO_MUX_GPIO18_REG)};
  pins.gpioEnable = (GPIO.enable >> PIN_AIN1_1) & 7;
  for (unsigned i = 0; i < 3; ++i) {
    const unsigned pin = PIN_AIN1_1 + i;
    const uint32_t mux = muxes[i];
    pins.mux[i] = (mux >> MCU_SEL_S) & MCU_SEL_V;
    if (mux & FUN_IE) pins.inputEnable |= 1u << i;
    if (GPIO.pin[pin].pad_driver) pins.openDrain |= 1u << i;
    pins.route[i] = GPIO.func_out_sel_cfg[pin].val & 0xfff;
  }
  pins.inputHigh = (GPIO.in >> PIN_AIN1_1) & pins.inputEnable;
  pins.channel = LEDC.channel_group[0].channel[PWM_CHANNEL_M1].conf0.val & 0xf;
  pins.timer = LEDC.timer_group[0].timer[pins.channel & 3].conf.val & 0x3ffffff;
  return pins;
}
#endif
#endif

/**
 * MotorControl 생성자
 */
MotorControl::MotorControl() {
  // 모든 모터 상태 초기화
  for (uint8_t i = 0; i < NUM_MOTORS; i++) {
    enabled_[i] = false;
    currentSpeed_[i] = 0;
    targetSpeed_[i] = 0;
    lastUpdateTime_[i] = 0;
    controlEpoch_[i] = 0;
  }
  
  // 드라이버별 오류 상태 초기화
  for (uint8_t i = 0; i < NUM_DRIVERS; i++) {
    driverError_[i] = false;
  }
  
  defaultSpeed_ = motor_pwm::BOOT_SCALE;
}

/**
 * 모터 제어 모듈 초기화
 */
bool MotorControl::init() {
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  if (driverBlocked()) return false;
#endif
#if MOTIONBRAIN_ENABLE_FINITE_PROFILE_DRIVER
  if (finiteLease_ != 0) {
    sealFiniteProfileAndStop();
    return false;
  }
  // Initialization cannot reset lease generation or silently rewrite outputs.
  if (finiteInitialized_) return false;
#endif
  DebugLog::info("=== Motor Control Initialization (Phase 1-5: TB6612FNG) ===");
  DebugLog::info("Number of motors: %d", NUM_MOTORS);
  DebugLog::info("Number of drivers: %d", NUM_DRIVERS);
  
  // 1. 핀 모드 설정
  // TB6612FNG #1
  pinMode(PIN_AIN1_1, OUTPUT);
  pinMode(PIN_AIN2_1, OUTPUT);
  pinMode(PIN_BIN1_1, OUTPUT);
  pinMode(PIN_BIN2_1, OUTPUT);
  
  // TB6612FNG #2
  pinMode(PIN_AIN1_2, OUTPUT);
  pinMode(PIN_AIN2_2, OUTPUT);
  pinMode(PIN_BIN1_2, OUTPUT);
  pinMode(PIN_BIN2_2, OUTPUT);
  
  // TB6612FNG #3 (모터 A만 사용 - M5, BIN1=GPIO15 strapping핀, BIN2=PIN_UNUSED(GPIO0 회피) — 사용 금지)
  pinMode(PIN_AIN1_3, OUTPUT);
  pinMode(PIN_AIN2_3, OUTPUT);
  
  DebugLog::debug("GPIO pins configured");
  
  // PWM 설정이 실패해도 모든 방향을 LOW로 유지한다.
  digitalWrite(PIN_AIN1_1, LOW);
  digitalWrite(PIN_AIN2_1, LOW);
  digitalWrite(PIN_BIN1_1, LOW);
  digitalWrite(PIN_BIN2_1, LOW);
  digitalWrite(PIN_AIN1_2, LOW);
  digitalWrite(PIN_AIN2_2, LOW);
  digitalWrite(PIN_BIN1_2, LOW);
  digitalWrite(PIN_BIN2_2, LOW);
  digitalWrite(PIN_AIN1_3, LOW);
  digitalWrite(PIN_AIN2_3, LOW);

  for (uint8_t i = 0; i < NUM_MOTORS; ++i) {
    if (!ledcSetup(PWM_CHANNELS[i], PWM_FREQUENCY, PWM_RESOLUTION)) {
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
      latchDriverError(i + 1, 0, {}, "pwm_setup");
#else
      driverError_[getDriverId(i + 1)] = true;
#endif
      DebugLog::error("M%u LEDC setup failed", i+1);
      return false;
    }
  }
  for (uint8_t i = 0; i < NUM_MOTORS; ++i) {
    ledcAttachPin(PWM_PINS[i], PWM_CHANNELS[i]);
    ledcWrite(PWM_CHANNELS[i], 0);
    recordActualWrite(i+1, 0, bounded::OutputReason::ForcedOff, 0);
  }
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  for (uint8_t i = 1; i <= NUM_MOTORS; ++i) {
    const auto output = outputRegisters(i);
    if (const char* reason = output_readback::mismatch(0, output)) {
      latchDriverError(i, 0, output, reason);
      DebugLog::error("M%u LEDC or direction initialization failed", i);
      return false;
    }
  }
#endif

  DebugLog::motor("INIT", "TB6612FNG initialized - all motors stopped (PWM=0, direction pins=LOW)");
  DebugLog::info("Motor control ready (Phase 1-5: Step 1 - Power connection only)");

#if MOTIONBRAIN_ENABLE_FINITE_PROFILE_DRIVER
  finiteInitialized_ = true;
#endif
  
  return true;
}

/**
 * 기본 속도 설정
 */
bool MotorControl::setDefaultSpeed(uint8_t speed) {
  if (m4GoalOwned_) return false;
  if (!MOTIONBRAIN_LEGACY_PWM_SCALE && speed != motor_pwm::FULL_SCALE) return false;
  // 속도 범위 검증 (1-255만 유효, 0은 모터가 움직이지 않으므로 기본 속도로는 무의미)
  if (speed == 0) {
    DebugLog::error("Default speed cannot be 0 - motors will not move. Valid range: 1-255");
    return false;
  }
  
  defaultSpeed_ = speed;
  DebugLog::info("Default speed set to: %d", speed);
  
  return true;
}

/**
 * 기본 속도 가져오기
 */
uint8_t MotorControl::getDefaultSpeed() const {
  return defaultSpeed_;
}

/**
 * 모터 정방향 구동 (기본 속도 사용)
 */
bool MotorControl::forward(uint8_t motorId) {
  return forward(motorId, 100);  // 100% = 기본 속도
}

/**
 * 모터 정방향 구동 (속도 비율 지정)
 */
bool MotorControl::forward(uint8_t motorId, uint8_t percent) {
#if MOTIONBRAIN_ENABLE_WHOLE_ARM_POLICY
  if (WholeArmService::owns()) return false;
#endif
  if (m4GoalOwned_ || m4_goal::activeWindow()) return false;
#if MOTIONBRAIN_ENABLE_FINITE_PROFILE_DRIVER
  if (finiteLease_ != 0) return false;
#endif
  // 모터 ID 유효성 검사
  if (!isValidMotorId(motorId)) {
    DebugLog::error("Invalid motor ID: %d (valid range: 1-%d for M1~M5)", motorId, NUM_MOTORS);
    return false;
  }
  
  // 안전 검사: ARMED 상태에서만 허용
  if (!checkSafety("forward")) {
    return false;
  }
  
  // percent=0은 stop()을 사용해야 함 (enabled_=true/speed=0 불일치 방지)
  if (percent == 0) {
    DebugLog::warn("Motor M%d: forward(0%%) is a no-op — use stop() instead", motorId);
    return false;
  }

  // 잘못된 입력을 최대 출력 명령으로 바꾸지 않는다.
  if (percent > 100) return false;

  // 속도 비율을 실제 속도로 변환
  uint8_t speed = percentToSpeed(percent);

  // 목표 속도 설정
  uint8_t index = motorIdToIndex(motorId);
  ++controlEpoch_[index];
  targetSpeed_[index] = speed;
  enabled_[index] = true;

  // 타임아웃 타이머 리셋 (모터 명령 수신으로 간주)
  systemState.resetTimeout();

  return true;
}

/**
 * 모터 역방향 구동 (기본 속도 사용)
 */
bool MotorControl::reverse(uint8_t motorId) {
  return reverse(motorId, 100);  // 100% = 기본 속도
}

/**
 * 모터 역방향 구동 (속도 비율 지정)
 */
bool MotorControl::reverse(uint8_t motorId, uint8_t percent) {
#if MOTIONBRAIN_ENABLE_WHOLE_ARM_POLICY
  if (WholeArmService::owns()) return false;
#endif
  if (m4GoalOwned_ || m4_goal::activeWindow()) return false;
#if MOTIONBRAIN_ENABLE_FINITE_PROFILE_DRIVER
  if (finiteLease_ != 0) return false;
#endif
  // 모터 ID 유효성 검사
  if (!isValidMotorId(motorId)) {
    DebugLog::error("Invalid motor ID: %d (valid range: 1-%d for M1~M5)", motorId, NUM_MOTORS);
    return false;
  }
  
  // 안전 검사: ARMED 상태에서만 허용
  if (!checkSafety("reverse")) {
    return false;
  }
  
  // percent=0은 stop()을 사용해야 함 (enabled_=true/speed=0 불일치 방지)
  if (percent == 0) {
    DebugLog::warn("Motor M%d: reverse(0%%) is a no-op — use stop() instead", motorId);
    return false;
  }

  // 잘못된 입력을 최대 출력 명령으로 바꾸지 않는다.
  if (percent > 100) return false;

  // 속도 비율을 실제 속도로 변환 (음수로)
  uint8_t speed = percentToSpeed(percent);
  int16_t reverseSpeed = -(int16_t)speed;
  
  // 목표 속도 설정
  uint8_t index = motorIdToIndex(motorId);
  ++controlEpoch_[index];
  targetSpeed_[index] = reverseSpeed;
  enabled_[index] = true;
  
  // 타임아웃 타이머 리셋 (모터 명령 수신으로 간주)
  systemState.resetTimeout();
  
  // 로그는 serial_command에서 출력하므로 여기서는 제거
  // DebugLog::debug("Motor M%d: reverse at %d%% speed (%d)", motorId, percent, reverseSpeed);
  
  return true;
}

/**
 * 개별 모터 속도 설정
 */
bool MotorControl::setSpeed(uint8_t motorId, int16_t speed) {
#if MOTIONBRAIN_ENABLE_WHOLE_ARM_POLICY
  if (WholeArmService::owns()) return false;
#endif
  if (m4GoalOwned_ || m4_goal::activeWindow()) return false;
#if MOTIONBRAIN_ENABLE_FINITE_PROFILE_DRIVER
  if (finiteLease_ != 0) {
    if (speed != 0 || !isValidMotorId(motorId)) return false;
    sealFiniteProfileAndStop();
    return true;
  }
#endif
  // 모터 ID 유효성 검사
  if (!isValidMotorId(motorId)) {
    DebugLog::error("Invalid motor ID: %d (valid range: 1-%d for M1~M5)", motorId, NUM_MOTORS);
    return false;
  }
  
  // 안전 검사: ARMED 상태에서만 허용
  if (!checkSafety("setSpeed")) {
    return false;
  }
  
  // 속도 범위 제한
  if (speed < -255) speed = -255;
  if (speed > 255) speed = 255;
  
  // 목표 속도 설정 (점진적 변경을 위해)
  uint8_t index = motorIdToIndex(motorId);
  ++controlEpoch_[index];
  targetSpeed_[index] = speed;
  
  // 목표 속도가 0이 아니면 활성화 상태로 표시
  if (speed != 0) {
    enabled_[index] = true;
  }
  
  // 타임아웃 타이머 리셋 (모터 명령 수신으로 간주)
  systemState.resetTimeout();
  
  DebugLog::debug("Motor M%d: target speed set to %d (will ramp gradually)", motorId, speed);
  
  return true;
}

/**
 * 모든 모터 속도 설정 (동일한 속도)
 */
bool MotorControl::setSpeedAll(int16_t speed) {
#if MOTIONBRAIN_ENABLE_WHOLE_ARM_POLICY
  if (WholeArmService::owns()) return false;
#endif
  if (m4GoalOwned_ || m4_goal::activeWindow()) return false;
#if MOTIONBRAIN_ENABLE_FINITE_PROFILE_DRIVER
  if (finiteLease_ != 0) {
    if (speed != 0) return false;
    sealFiniteProfileAndStop();
    return true;
  }
#endif
  // 안전 검사: ARMED 상태에서만 허용
  if (!checkSafety("setSpeedAll")) {
    return false;
  }
  
  // 속도 범위 제한
  if (speed < -255) speed = -255;
  if (speed > 255) speed = 255;
  
  // 모든 모터의 목표 속도 설정
  for (uint8_t i = 0; i < NUM_MOTORS; i++) {
    ++controlEpoch_[i];
    targetSpeed_[i] = speed;
    if (speed != 0) {
      enabled_[i] = true;
    }
  }
  
  // 타임아웃 타이머 리셋 (모터 명령 수신으로 간주)
  systemState.resetTimeout();
  
  DebugLog::debug("All motors: target speed set to %d (will ramp gradually)", speed);
  
  return true;
}

/**
 * 개별 모터 정지 (점진적 정지)
 */
bool MotorControl::stop(uint8_t motorId) {
  if (m4GoalOwned_) { endM4Goal(); return true; }
  // 모터 ID 유효성 검사
  if (!isValidMotorId(motorId)) {
    DebugLog::error("Invalid motor ID: %d (valid range: 1-%d for M1~M5)", motorId, NUM_MOTORS);
    return false;
  }

#if MOTIONBRAIN_ENABLE_FINITE_PROFILE_DRIVER
  if (finiteLease_ != 0) {
    sealFiniteProfileAndStop();
    return true;
  }
#endif
  
  // 정지 명령은 모든 상태에서 허용 (안전 최우선)
  uint8_t index = motorIdToIndex(motorId);
  ++controlEpoch_[index];
  targetSpeed_[index] = 0;

  DebugLog::debug("Motor M%d: target speed set to 0 (will ramp down gradually)", motorId);
  
  return true;
}

/**
 * 모든 모터 정지 (점진적 정지)
 */
bool MotorControl::stopAll() {
  if (m4GoalOwned_) { endM4Goal(); return true; }
#if MOTIONBRAIN_ENABLE_FINITE_PROFILE_DRIVER
  if (finiteLease_ != 0) {
    sealFiniteProfileAndStop();
    return true;
  }
#endif
  // 정지 명령은 모든 상태에서 허용 (안전 최우선)
  for (uint8_t i = 0; i < NUM_MOTORS; i++) {
    ++controlEpoch_[i];
    targetSpeed_[i] = 0;
  }

  DebugLog::debug("All motors: target speed set to 0 (will ramp down gradually)");
  
  return true;
}

/**
 * 개별 모터 즉시 정지
 */
bool MotorControl::hardStop(uint8_t motorId) {
  if (m4GoalOwned_) { endM4Goal(); return true; }
  if (!isValidMotorId(motorId)) {
    DebugLog::error("Invalid motor ID: %d (valid range: 1-%d for M1~M5)", motorId, NUM_MOTORS);
    return false;
  }

#if MOTIONBRAIN_ENABLE_FINITE_PROFILE_DRIVER
  if (finiteLease_ != 0) {
    sealFiniteProfileAndStop();
    return true;
  }
#endif

  forceMotorOutputOff(motorId);
  DebugLog::motor("hardStop", "M%d: forced stop - PWM=0, direction pins=LOW", motorId);
  return true;
}

/**
 * 모든 모터 즉시 정지
 */
void MotorControl::hardStopAll() {
  m4GoalOwned_ = false;
#if MOTIONBRAIN_ENABLE_FINITE_PROFILE_DRIVER
  if (finiteLease_ != 0) finiteLeaseSealed_ = true;
#endif
  for (uint8_t i = 0; i < NUM_MOTORS; i++) {
    forceMotorOutputOff(indexToMotorId(i));
  }
  DebugLog::motor("hardStopAll", "FORCED STOP - all %d motors", NUM_MOTORS);
}

/**
 * 비상 정지 (상태 무시하고 즉시 정지)
 */
void MotorControl::emergencyStop() {
  hardStopAll();
  
  DebugLog::safety("EMERGENCY_STOP", "All motors emergency stopped - PWM=0, direction pins=LOW");
  DebugLog::motor("emergencyStop", "FORCED STOP - all %d motors", NUM_MOTORS);
}

/**
 * 모터 활성화 여부 확인
 */
bool MotorControl::isEnabled(uint8_t motorId) const {
#if MOTIONBRAIN_ENABLE_ELBOW_TIMER
  WholeArmService::syncTimedOutputs();
#endif
  if (!isValidMotorId(motorId)) {
    return false;
  }
  
  // ARMED 상태가 아니면 항상 false
  SystemState currentState = getCurrentState();
  if (currentState != SystemState::ARMED) {
    return false;
  }
  
  uint8_t index = motorIdToIndex(motorId);
  return enabled_[index] && currentSpeed_[index] != 0;
}

/**
 * 모든 모터 활성화 여부 확인 (하나라도 활성화되어 있으면 true)
 */
bool MotorControl::isEnabled() const {
#if MOTIONBRAIN_ENABLE_ELBOW_TIMER
  WholeArmService::syncTimedOutputs();
#endif
  // ARMED 상태가 아니면 항상 false
  SystemState currentState = getCurrentState();
  if (currentState != SystemState::ARMED) {
    return false;
  }
  
  for (uint8_t i = 0; i < NUM_MOTORS; i++) {
    if (enabled_[i] && currentSpeed_[i] != 0) {
      return true;
    }
  }
  return false;
}

/**
 * 현재 모터 속도 가져오기
 */
int16_t MotorControl::getSpeed(uint8_t motorId) const {
#if MOTIONBRAIN_ENABLE_ELBOW_TIMER
  WholeArmService::syncTimedOutputs();
#endif
  if (!isValidMotorId(motorId)) {
    return 0;
  }
  uint8_t index = motorIdToIndex(motorId);
  return currentSpeed_[index];
}

bool MotorControl::hasPendingOutput() const {
#if MOTIONBRAIN_ENABLE_ELBOW_TIMER
  WholeArmService::syncTimedOutputs();
#endif
  for (uint8_t i = 0; i < NUM_MOTORS; i++) {
    if (currentSpeed_[i] != 0 || targetSpeed_[i] != 0) return true;
  }
  return false;
}

#if MOTIONBRAIN_ENABLE_ELBOW_TIMER
const bounded::AppliedOutputLog& MotorControl::outputLog() const {
  WholeArmService::syncTimedOutputs();
  return outputLog_;
}
#endif

uint32_t MotorControl::recordActualWrite(uint8_t motorId, int16_t pwm,
                                        bounded::OutputReason reason, uint32_t ordinal) {
  const uint32_t writtenAt = millis();
#if MOTIONBRAIN_WRIST_RAMP_PROBE
  if (ordinal && motorId == MOTOR_2 && pwm != 0) lastUpdateTime_[MOTOR_2 - 1] = writtenAt;
#endif
  // The ring may deduplicate or overwrite; command evidence must see each write.
  outputLog_.append(writtenAt, ordinal, motorId, pwm, reason);
#if MOTIONBRAIN_ENABLE_FINITE_PROFILE_DRIVER
  finiteEvidence_.append(finiteLease_, ordinal, writtenAt, motorId, pwm, reason);
  if (motorId == MOTOR_2 && pwm == 0) finiteM2OffWriteAt_ = writtenAt;
#endif
  return writtenAt;
}

#if MOTIONBRAIN_ENABLE_FINITE_PROFILE_DRIVER
bool MotorControl::finiteProfileOwned() const {
  return finiteLease_ != 0; // A sealed lease still owns the quiet interval.
}

void MotorControl::invalidateFiniteProfileLease() {
  // Repeated admission/dispatch guards revoke once without flooding the trace.
  // Explicit stop APIs still write OFF on every call.
  if (finiteLease_ != 0 && (!finiteLeaseSealed_ || hasPendingOutput()))
    sealFiniteProfileAndStop();
}

bool MotorControl::finiteProfileReady() const {
#if MOTIONBRAIN_ENABLE_WHOLE_ARM_POLICY
  if (WholeArmService::owns()) return false;
#endif
  if (m4GoalOwned_ || m4_goal::activeWindow()) return false;
  if (!finiteInitialized_ || finiteLease_ != 0 || finiteLeaseCounter_ == UINT32_MAX ||
      hasPendingOutput() || getCurrentState() != SystemState::ARMED ||
      safetyMonitor.isMotionBlocked()) return false;
  for (uint8_t i = 0; i < NUM_DRIVERS; ++i) {
    if (driverError_[i]) return false;
  }
  return true;
}

bool MotorControl::acquireFiniteProfileLease(uint32_t ordinal, uint32_t& lease) {
  lease = 0;
  if (ordinal == 0 || !finiteProfileReady()) return false;
  finiteLease_ = ++finiteLeaseCounter_; // Counter cannot wrap: Ready rejects MAX.
  finiteLeaseSealed_ = false;
  actionOrdinal_ = ordinal;
  lease = finiteLease_;
  return true;
}

bool MotorControl::bindFiniteProfileEvidence(uint32_t lease, const char* bootId,
                                            const char* commandId, uint32_t requestEpoch) {
  if (!finiteProfileAllowed(lease) || !finiteProfileSoftwareOff(lease)) return false;
  return finiteEvidence_.bind(bootId, commandId, requestEpoch, lease, actionOrdinal_, millis());
}

const finite_profile::DriverOutputEvidence* MotorControl::findFiniteProfileEvidence(
    const char* bootId, const char* commandId) const {
  return finiteEvidence_.find(bootId, commandId);
}

const finite_profile::DriverOutputEvidence* MotorControl::finiteProfileEvidence(uint32_t lease) const {
  return finiteEvidence_.find(lease);
}

size_t MotorControl::finiteProfileEvidenceCount() const { return finiteEvidence_.count(); }

bool MotorControl::finiteProfileLeaseMatches(uint32_t lease) const {
  return finiteInitialized_ && lease != 0 && lease == finiteLease_;
}

bool MotorControl::finiteProfileLeaseSealed(uint32_t lease) const {
  return !finiteProfileLeaseMatches(lease) || finiteLeaseSealed_;
}

bool MotorControl::finiteProfileAllowed(uint32_t lease) const {
  if (!finiteProfileLeaseMatches(lease) || finiteLeaseSealed_ ||
      getCurrentState() != SystemState::ARMED || safetyMonitor.isMotionBlocked()) return false;
  for (uint8_t i = 0; i < NUM_DRIVERS; ++i) {
    if (driverError_[i]) return false;
  }
  return true;
}

bool MotorControl::finiteProfileSoftwareOff(uint32_t lease) const {
  // Software state only; there is no electrical or mechanical feedback here.
  return finiteProfileLeaseMatches(lease) && !hasPendingOutput();
}

void MotorControl::sealFiniteProfileAndStop() {
  finiteLeaseSealed_ = true;
  for (uint8_t i = 0; i < NUM_MOTORS; ++i)
    forceMotorOutputOff(indexToMotorId(i));
}

bool MotorControl::applyFiniteProfile(uint32_t lease, uint8_t motorId,
                                      int16_t pwm, uint32_t& writtenAt) {
  if (!finiteProfileLeaseMatches(lease)) return false;
  if (motorId != MOTOR_2 || pwm < -255 || pwm > 255) {
    sealFiniteProfileAndStop();
    return false;
  }
  // Planned zero is a DriverWrite, distinct from a forced safety/cancel OFF.
  // It remains possible after safety changes, but can never reopen the lease.
  if (pwm != 0 && (!finiteProfileAllowed(lease) || !finiteEvidence_.canWriteNonzero(lease))) {
    sealFiniteProfileAndStop();
    return false;
  }
  if (pwm == 0) finiteLeaseSealed_ = true;
  const uint8_t index = motorIdToIndex(MOTOR_2);
  if (pwm != 0) {
    digitalWrite(PIN_BIN1_1, pwm > 0 ? HIGH : LOW);
    digitalWrite(PIN_BIN2_1, pwm < 0 ? HIGH : LOW);
  }
  ledcWrite(PWM_CHANNEL_M2, static_cast<uint8_t>(pwm < 0 ? -pwm : pwm));
  writtenAt = recordActualWrite(MOTOR_2, pwm, bounded::OutputReason::DriverWrite, actionOrdinal_);
  if (pwm == 0) {
    digitalWrite(PIN_BIN1_1, LOW);
    digitalWrite(PIN_BIN2_1, LOW);
  }
  currentSpeed_[index] = pwm;
  targetSpeed_[index] = pwm;
  enabled_[index] = pwm != 0;
  lastUpdateTime_[index] = writtenAt;
  systemState.resetTimeout();
  return true;
}

bool MotorControl::stopFiniteProfile(uint32_t lease, uint32_t& writtenAt) {
  // A stale owner's safety request must not interrupt a newer owner.
  if (!finiteProfileLeaseMatches(lease)) return false;
  sealFiniteProfileAndStop();
  // The profile controls M2. Its OFF timestamp is distinct from completion of
  // the later M3-M5 safety writes and the subsequent software-OFF proof.
  writtenAt = finiteM2OffWriteAt_;
  return true;
}

bool MotorControl::releaseFiniteProfileLease(uint32_t lease) {
  if (!finiteProfileSoftwareOff(lease)) return false;
  finiteEvidence_.close(lease, millis());
  finiteLeaseSealed_ = true;
  finiteLease_ = 0;
  actionOrdinal_ = 0;
  return true;
}
#endif

#if MOTIONBRAIN_WRIST_RAMP_PROBE
void MotorControl::updateBoundedWrist(uint32_t ordinal) {
  if (!ordinal || actionOrdinal_ != ordinal || targetSpeed_[MOTOR_2 - 1] != -119) return;
  for (uint8_t i = 0; i < NUM_MOTORS; ++i) {
    if (i != MOTOR_2 - 1 && (currentSpeed_[i] || targetSpeed_[i])) return;
  }
  // 동일한 단계 크기, 갱신 간격, 차단 검사를 거친다. 밀린 단계는 몰아서 쓰지 않는다.
  update();
}
#endif

/**
 * 모터 제어 업데이트 (주기적으로 호출)
 * 점진적 속도 변경 처리
 */
void MotorControl::update() {
#if MOTIONBRAIN_ENABLE_FINITE_PROFILE_DRIVER
  if (finiteLease_ != 0) {
    // This lease owns explicit writes; legacy ramp processing must never run.
    if (!finiteLeaseSealed_ && !finiteProfileAllowed(finiteLease_))
      sealFiniteProfileAndStop();
    return;
  }
#endif
  // 시스템 상태 확인: ARMED 상태가 아니면 모든 모터 정지
  SystemState currentState = getCurrentState();
  if (currentState != SystemState::ARMED) {
    // ARMED 상태가 아니면 Ramp 없이 모든 모터 즉시 정지 (안전 최우선)
    for (uint8_t i = 0; i < NUM_MOTORS; i++) {
      if (enabled_[i] || currentSpeed_[i] != 0 || targetSpeed_[i] != 0) {
        forceMotorOutputOff(indexToMotorId(i));
      }
    }
    return;
  }
  
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2 && !MOTIONBRAIN_MANUAL_ONLY
  // 다른 축의 목표까지 먼저 확인해야 어느 방향 핀도 바꾸지 않고 취소할 수 있다.
  if (!pulseTargetsMatch()) {
    if (BoundedActions::active()) BoundedActions::cancel(bounded::Reason::StateChanged);
    else hardStopAll();
    return;
  }
#endif
  uint32_t currentTime = millis();

  // 모든 모터에 대해 점진적 속도 변경 처리
  for (uint8_t i = 0; i < NUM_MOTORS; i++) {
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
    // 목표 도달 후에도 만료·해제·다른 명령에 의한 교체를 검사한다.
    if (!actionOrdinal_ && (enabled_[i] || currentSpeed_[i] || targetSpeed_[i]) &&
        (!targetSpeed_[i] || !BoundedActions::manualOutputAllowed(indexToMotorId(i), targetSpeed_[i] > 0))) {
      forceMotorOutputOff(indexToMotorId(i));
      continue;
    }
#endif
    // 현재 속도와 목표 속도가 같으면 스킵
    if (currentSpeed_[i] == targetSpeed_[i]) {
      continue;
    }
    
    // 마지막 업데이트 시간 확인 (간격 체크)
    uint32_t elapsed = currentTime - lastUpdateTime_[i];
    uint32_t interval = RAMP_INTERVAL_MS;
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
    // 수동 열기는 첫 유지 요청이 승인된 뒤에만 가속한다. 지연된 단계는 몰아서 쓰지 않는다.
    const bool manualGripOpen = !actionOrdinal_ && i == MOTOR_1 - 1 && targetSpeed_[i] != 0 &&
                                (targetSpeed_[i] > 0) == RobotArm::GRIPPER_OPEN_IS_FORWARD;
    const auto* grip = actionOrdinal_ && i == MOTOR_1 - 1 && targetSpeed_[i] < 0
                     ? BoundedActions::executor() : nullptr;
    const bool graspRamp = grip && grip->graspRampActive(actionOrdinal_);
    if (graspRamp) interval = 35;
    if ((manualGripOpen && manualGripRenewed_) ||
        (actionOrdinal_ && i == MOTOR_5 - 1 && targetSpeed_[i] != 0))
      interval = RAMP_INTERVAL_MS / 2;
#endif
    if (elapsed < interval) {
      continue;  // 아직 업데이트 시간이 안 됨
    }
    
    // 점진적 속도 변경 (newSpeed만 계산 — currentSpeed_는 setMotorSpeedInternal이 단일 관리)
    int16_t diff = targetSpeed_[i] - currentSpeed_[i];
    int16_t step = (diff > 0) ? RAMP_STEP_SIZE : -RAMP_STEP_SIZE;
    int16_t newSpeed;

    if (abs(diff) <= RAMP_STEP_SIZE) {
      newSpeed = targetSpeed_[i];
    } else {
      newSpeed = currentSpeed_[i] + step;
    }

    // 목표 속도가 0이고 거의 0에 가까우면 강제 0으로 완전 정지
    if (targetSpeed_[i] == 0 && abs(newSpeed) < RAMP_STEP_SIZE) {
      newSpeed = 0;
    }

    // 실제 PWM 출력 업데이트 (currentSpeed_[i]와 enabled_[i]는 여기서 단일 갱신)
    uint8_t motorId = indexToMotorId(i);
#if MOTIONBRAIN_WRIST_STAGE_TRACE
    if (motorId == MOTOR_2 && newSpeed) wrist_trace::decision(actionOrdinal_, currentTime);
#endif
#if MOTIONBRAIN_WRIST_RAMP_PROBE
    // 성공한 손목 쓰기는 recordActualWrite에서 기록한 시각을 유지한다.
    // 드라이버 반환 전의 로깅 지연은 다음 50ms 간격에 더하지 않는다.
    const bool written = setMotorSpeedInternal(motorId, newSpeed);
    if (!written || !actionOrdinal_ || motorId != MOTOR_2 || !newSpeed) {
      lastUpdateTime_[i] = currentTime;
    }
#else
    setMotorSpeedInternal(motorId, newSpeed);
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
    // 락 대기나 선점으로 늦어진 쓰기 이후에도 다음 단계까지 간격을 보장한다.
    if (newSpeed && (manualGripOpen || (actionOrdinal_ && (motorId == MOTOR_5 || graspRamp)))) {
      lastUpdateTime_[i] = millis();
      continue;
    }
#endif
    lastUpdateTime_[i] = currentTime;
#endif
  }
}

/**
 * 안전 검사 (private)
 * 
 * 시스템 상태가 ARMED일 때만 모터 제어 허용
 * 그 외 상태(BOOT, IDLE, FAULT)에서는 모든 명령 거부
 * 
 * @param action 동작 이름 (로그 출력용)
 * @return 안전 여부 (ARMED 상태면 true, 그 외 false)
 */
bool MotorControl::checkSafety(const char* action) {
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  if (driverBlocked()) return false;
#endif
  // 현재 시스템 상태 확인
  SystemState currentState = systemState.getState();
  
  if (safetyMonitor.isMotionBlocked()) {
    const char* reason = safetyMonitor.getBlockReasonString();
    DebugLog::safety("MOTOR_BLOCKED", reason);
    DebugLog::warn("Motor action '%s' blocked - safety reason: %s", action, reason);
    DebugLog::motor(action, "BLOCKED - safety reason: %s", reason);
    return false;
  }

  // ARMED 상태에서만 모터 제어 허용
  if (currentState == SystemState::ARMED) {
    return true;  // 안전 - 제어 허용
  }
  
  // 그 외 상태에서는 제어 거부
  const char* stateString = systemState.getStateString();
  DebugLog::safety("MOTOR_BLOCKED", "Motor control blocked - system state is not ARMED");
  DebugLog::warn("Motor action '%s' blocked - current state: %s", action, stateString);
  DebugLog::motor(action, "BLOCKED - unsafe state: %s", stateString);
  
  return false;  // 불안전 - 제어 거부
}

/**
 * 모터 ID 유효성 검사 (1-based: 1 ~ 5)
 */
bool MotorControl::isValidMotorId(uint8_t motorId) const {
  return motorId >= 1 && motorId <= NUM_MOTORS;
}

/**
 * 모터 번호를 배열 인덱스로 변환 (1-based → 0-based)
 */
uint8_t MotorControl::motorIdToIndex(uint8_t motorId) const {
  // M1(1) -> 0, M2(2) -> 1, ..., M5(5) -> 4
  return motorId - 1;
}

/**
 * 배열 인덱스를 모터 번호로 변환 (0-based → 1-based)
 */
uint8_t MotorControl::indexToMotorId(uint8_t index) const {
  // 0 -> M1(1), 1 -> M2(2), ..., 4 -> M5(5)
  return index + 1;
}

/**
 * 개별 모터 제어 (내부 헬퍼)
 */
bool MotorControl::setMotorSpeedInternal(uint8_t motorId, int16_t speed) {
#if MOTIONBRAIN_ENABLE_ELBOW_TIMER
  if (WholeArmService::cancelTimedOutput(motorId==MOTOR_4)) return false;
#endif
#if MOTIONBRAIN_ENABLE_FINITE_PROFILE_DRIVER
  if (finiteLease_ != 0) {
    if (speed != 0 || !isValidMotorId(motorId)) return false;
    sealFiniteProfileAndStop();
    return true;
  }
#endif
  if (!isValidMotorId(motorId)) {
    return false;
  }
  
  // 속도 범위 제한
  if (speed < -255) speed = -255;
  if (speed > 255) speed = 255;
  
  // 모터 번호를 배열 인덱스로 변환
  uint8_t index = motorIdToIndex(motorId);
  
  // 드라이버 번호 및 드라이버 내 모터 인덱스 가져오기
  uint8_t driverId = getDriverId(motorId);
  uint8_t motorIndex = getMotorIndexInDriver(motorId);
  
  // 드라이버 오류 상태 확인
  if (speed && driverError_[driverId]) {
    DebugLog::warn("Motor M%d: driver #%d has error - motor control disabled", motorId, driverId);
    return false;
  }
  
  // 방향 결정
  bool forward = (speed > 0);
  bool reverse = (speed < 0);

  
  // 드라이버별 핀 설정
  // 방향 핀 제어 (드라이버별)
  if (driverId == 0) {
    // TB6612FNG #1
    if (motorIndex == 0) {
      // 모터 A (M1: 그리퍼)
      digitalWrite(PIN_AIN1_1, forward ? HIGH : LOW);
      digitalWrite(PIN_AIN2_1, reverse ? HIGH : LOW);
    } else {
      // 모터 B (M2: 손목)
      digitalWrite(PIN_BIN1_1, forward ? HIGH : LOW);
      digitalWrite(PIN_BIN2_1, reverse ? HIGH : LOW);
    }
  } else if (driverId == 1) {
    // TB6612FNG #2
    if (motorIndex == 0) {
      // 모터 A (M3: 팔꿈치)
      digitalWrite(PIN_AIN1_2, forward ? HIGH : LOW);
      digitalWrite(PIN_AIN2_2, reverse ? HIGH : LOW);
    } else {
      // 모터 B (M4: 어깨)
      digitalWrite(PIN_BIN1_2, forward ? HIGH : LOW);
      digitalWrite(PIN_BIN2_2, reverse ? HIGH : LOW);
    }
  } else {
    // TB6612FNG #3
    if (motorIndex == 0) {
      // 모터 A (M5: 베이스)
      digitalWrite(PIN_AIN1_3, forward ? HIGH : LOW);
      digitalWrite(PIN_AIN2_3, reverse ? HIGH : LOW);
    } else {
      // 모터 B는 미사용 — 이 코드는 실행되지 않아야 함 (motorId 1~5만 유효)
      DebugLog::error("Invalid motor configuration: driver #%d motor B (M6 not used)", driverId);
      return false;
    }
  }

  // PWM 출력 — PWM_CHANNELS[] 배열 사용 (산술 의존 없음, emergencyStop/update와 동일 패턴)
#if MOTIONBRAIN_DUAL_VIEW_TIMER
  if (!writeBoundedPwm(motorId, speed, bounded::OutputReason::DriverWrite)) {
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
    // 첫 PWM 승인 전에 만료된 축에는 방향을 남기지 않는다. 이미 구동된
    // 자율 축은 독립 타이머의 차단 기록을 보존하고 종료 경로에서 정리한다.
    if (!actionOrdinal_ || !currentSpeed_[index]) forceMotorOutputOff(motorId);
#endif
    return false;
  }
#else
#if MOTIONBRAIN_ENABLE_WHOLE_ARM_POLICY
  if (!WholeArmService::writePwm(motorId,PWM_CHANNELS[index],speed)) return false;
#else
  const uint8_t pwmValue = static_cast<uint8_t>(speed < 0 ? -speed : speed);
  ledcWrite(PWM_CHANNELS[index], pwmValue);
#endif
  recordActualWrite(motorId, speed, bounded::OutputReason::DriverWrite, actionOrdinal_);
#endif
  
  // 상태 업데이트
  currentSpeed_[index] = speed;
  enabled_[index] = (speed != 0);
  
  // 로그 출력
  if (speed == 0) {
    DebugLog::motor("setSpeed", "M%d: stopped", motorId);
  } else if (speed > 0) {
    DebugLog::motor("setSpeed", "M%d: forward - speed: %d", motorId, speed);
  } else {
    DebugLog::motor("setSpeed", "M%d: reverse - speed: %d", motorId, -speed);
  }
  
  return true;
}

/**
 * 개별 모터 출력을 즉시 차단
 */
void MotorControl::forceMotorOutputOff(uint8_t motorId) {
#if MOTIONBRAIN_ENABLE_ELBOW_TIMER
  WholeArmService::cancelTimedOutput();
#endif
  uint8_t index = motorIdToIndex(motorId);

  ++controlEpoch_[index];
  targetSpeed_[index] = 0;
  currentSpeed_[index] = 0;
  enabled_[index] = false;
  lastUpdateTime_[index] = 0;
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  if (motorId == MOTOR_1) manualGripRenewed_ = false;
#endif

#if MOTIONBRAIN_DUAL_VIEW_TIMER
  writeBoundedPwm(motorId, 0, bounded::OutputReason::ForcedOff);
#else
  ledcWrite(PWM_CHANNELS[index], 0);
  recordActualWrite(motorId, 0, bounded::OutputReason::ForcedOff, actionOrdinal_);
#endif

  uint8_t driverId = getDriverId(motorId);
  uint8_t motorIndex = getMotorIndexInDriver(motorId);

  if (driverId == 0) {
    if (motorIndex == 0) {
      digitalWrite(PIN_AIN1_1, LOW);
      digitalWrite(PIN_AIN2_1, LOW);
    } else {
      digitalWrite(PIN_BIN1_1, LOW);
      digitalWrite(PIN_BIN2_1, LOW);
    }
  } else if (driverId == 1) {
    if (motorIndex == 0) {
      digitalWrite(PIN_AIN1_2, LOW);
      digitalWrite(PIN_AIN2_2, LOW);
    } else {
      digitalWrite(PIN_BIN1_2, LOW);
      digitalWrite(PIN_BIN2_2, LOW);
    }
  } else {
    digitalWrite(PIN_AIN1_3, LOW);
    digitalWrite(PIN_AIN2_3, LOW);
  }
}

/**
 * 모터 번호로 드라이버 번호 가져오기
 */
uint8_t MotorControl::getDriverId(uint8_t motorId) const {
  // M1(1), M2(2) -> 드라이버 0
  // M3(3), M4(4) -> 드라이버 1
  // M5(5) -> 드라이버 2
  uint8_t index = motorIdToIndex(motorId);
  return index / 2;
}

/**
 * 모터 번호로 드라이버 내 모터 인덱스 가져오기 (A=0, B=1)
 */
uint8_t MotorControl::getMotorIndexInDriver(uint8_t motorId) const {
  // M1(1), M3(3), M5(5) = 모터 A (0)
  // M2(2), M4(4) = 모터 B (1)
  uint8_t index = motorIdToIndex(motorId);
  return index % 2;
}

/**
 * 현재 시스템 상태 가져오기
 */
SystemState MotorControl::getCurrentState() const {
  // 전역 객체 systemState 참조
  return systemState.getState();
}

/**
 * 속도 비율을 실제 속도로 변환
 */
uint8_t MotorControl::percentToSpeed(uint8_t percent) const {
  return motor_pwm::fromPercent(percent > 100 ? 100 : percent, defaultSpeed_);
}

bool MotorControl::beginM4Goal(int16_t pwm) {
#if MOTIONBRAIN_ENABLE_WHOLE_ARM_POLICY
  if (WholeArmService::owns()) return false;
#endif
  if (m4GoalOwned_ || hasPendingOutput() || isEnabled() || (pwm != 127 && pwm != -89)) return false;
#if MOTIONBRAIN_ENABLE_FINITE_PROFILE_DRIVER
  if (finiteProfileOwned()) return false;
#endif
  if (!MOTIONBRAIN_ENABLE_M4_GOAL_GUARD || !checkSafety("M4 goal")) return false;
  targetSpeed_[3]=pwm; enabled_[3]=true;
  lastUpdateTime_[3]=millis();
  systemState.resetTimeout();
  m4GoalOwned_ = true;
  return true;
}
void MotorControl::endM4Goal() {
  m4GoalOwned_ = false;
  hardStopAll();
}


#if MOTIONBRAIN_ENABLE_WHOLE_ARM_POLICY
bool MotorControl::beginPolicyOutput(uint8_t motorId,int16_t pwm) {
  const bool standard=(motorId==MOTOR_1 || motorId==MOTOR_4) && (pwm==70 || pwm==-70);
#if MOTIONBRAIN_ENABLE_ELBOW_DOWN_ONCE
  const bool elbowOnce=motorId==MOTOR_3 && pwm==50;
#else
  constexpr bool elbowOnce=false;
#endif
  const bool wristUp=MOTIONBRAIN_ENABLE_POSE_GRASP && motorId==MOTOR_2 && pwm==50;
  if ((!standard && !elbowOnce && !wristUp)
      || getDefaultSpeed()!=100 || hasPendingOutput() || !checkSafety("whole arm policy")
      || m4GoalOwned_ || m4_goal::activeWindow() || driverError_[getDriverId(motorId)]) return false;
  uint8_t i=motorIdToIndex(motorId);
  ++controlEpoch_[i];
  targetSpeed_[i]=pwm;
  enabled_[i]=true;
  lastUpdateTime_[i]=millis();
  systemState.resetTimeout();
  return true;
}

bool MotorControl::writePolicyCorrection(int16_t pwm) {
  if (pwm>=0 || pwm < -50 || getDefaultSpeed()!=100 || m4GoalOwned_
      || m4_goal::activeWindow() || !checkSafety("whole arm correction")) return false;
  const uint8_t i=motorIdToIndex(MOTOR_4);
  if (!setMotorSpeedInternal(MOTOR_4,pwm)) return false;
  // The demonstration supplies each ramp step. The regular ramp loop must
  // see the already-applied target and therefore emit no intervening write.
  targetSpeed_[i]=pwm;
  ++controlEpoch_[i];
  return true;
}

#if MOTIONBRAIN_ENABLE_ELBOW_WAVE
bool MotorControl::writePolicyElbowStep(int16_t pwm) {
  if (pwm<10 || pwm>50 || pwm%10 || getDefaultSpeed()!=100 || m4GoalOwned_
      || m4_goal::activeWindow() || !checkSafety("whole arm elbow wave")) return false;
  const auto i=motorIdToIndex(MOTOR_3);
  if (pwm==10 && (hasPendingOutput() || isEnabled())) return false;
  if (currentSpeed_[i]+10!=pwm || !setMotorSpeedInternal(MOTOR_3,pwm)) return false;
  targetSpeed_[i]=pwm;
  ++controlEpoch_[i];
  return true;
}
#endif

#if MOTIONBRAIN_ENABLE_ELBOW_TIMER
bool MotorControl::prepareTimedElbow() {
  if (getDefaultSpeed()!=100 || hasPendingOutput() || isEnabled() || m4GoalOwned_ || m4_goal::activeWindow()
      || driverError_[getDriverId(MOTOR_3)] || !checkSafety("timed elbow")) return false;
  // Current duty is zero; establish direction once before handing PWM to the timer.
  digitalWrite(PIN_AIN1_2,HIGH);
  digitalWrite(PIN_AIN2_2,LOW);
  ++controlEpoch_[motorIdToIndex(MOTOR_3)];
  return true;
}
void MotorControl::clearTimedPins(uint8_t motor) {
  const bool elbow=motor==MOTOR_3;
  digitalWrite(elbow ? PIN_AIN1_2:PIN_BIN1_2,LOW);
  digitalWrite(elbow ? PIN_AIN2_2:PIN_BIN2_2,LOW);
}
void MotorControl::publishTimedWrite(uint8_t motor,uint32_t at,int16_t pwm,bounded::OutputReason reason) {
  const auto i=motorIdToIndex(motor);
  outputLog_.append(at,actionOrdinal_,motor,pwm,reason);
  currentSpeed_[i]=pwm;
  if (motor!=MOTOR_4 || !pwm) targetSpeed_[i]=pwm;
  enabled_[i]=pwm!=0;
}
#endif

bool MotorControl::endPolicyOutput(uint8_t motorId) {
  // A normal model STOP is explicitly recorded as a zero driver write. Faults
  // use hardStop() and retain the distinct forced_off record.
  uint8_t i=motorIdToIndex(motorId);
  ++controlEpoch_[i];
  targetSpeed_[i]=0;
  return setMotorSpeedInternal(motorId,0);
}
#endif
