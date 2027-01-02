#ifndef MOTOR_DRIVER_H
#define MOTOR_DRIVER_H

#include <Arduino.h>
#include "control/whole_arm_service.h"
#include <stdint.h>
#include "system/system_init.h"
#include "applied_output_log.h"
#include "pwm_scale.h"
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
#include "output_readback.h"
#endif

#ifndef MOTIONBRAIN_ENABLE_FINITE_PROFILE_DRIVER
#define MOTIONBRAIN_ENABLE_FINITE_PROFILE_DRIVER 0
#endif
#if MOTIONBRAIN_ENABLE_FINITE_PROFILE_DRIVER
#if !defined(MOTIONBRAIN_ENABLE_FINITE_PROFILE_CORE) || !MOTIONBRAIN_ENABLE_FINITE_PROFILE_CORE
#error "Finite profile driver requires MOTIONBRAIN_ENABLE_FINITE_PROFILE_CORE=1"
#endif
#endif
#include "finite_profile_output_evidence.h"

// 전방 선언 (순환 참조 방지)
class SystemStateManager;

/**
 * MotionBrain Motor Control Module
 * 
 * Phase 1-5: TB6612FNG 연동
 * - 3개 TB6612FNG로 5개 모터 제어 (로봇팔용)
 * - PWM 출력 및 방향 핀 제어
 * - 안전 규칙 강제
 * 
 * 모터 번호 체계 (Gripper Robot Arm):
 * - M1: 그리퍼 (Gripper) - 물체 잡기/놓기
 * - M2: 손목 관절 (Wrist Tilt) - 손목 상하 움직임
 * - M3: 팔꿈치 관절 (Elbow Joint) - 팔꿈치 상하 움직임
 * - M4: 어깨 관절 (Shoulder Joint) - 어깨 상하 움직임
 * - M5: 베이스 회전 (Base Rotation) - 로봇팔 전체 좌우 회전
 * 
 * TB6612FNG 드라이버 매핑:
 * - TB6612FNG #1: M1 (모터 A), M2 (모터 B)
 * - TB6612FNG #2: M3 (모터 A), M4 (모터 B)
 * - TB6612FNG #3: M5 (모터 A), 미사용 (모터 B)
 * 
 * 안전 규칙:
 * - SystemState가 ARMED일 때만 제어 가능
 * - BOOT/IDLE/FAULT 상태에서는 모든 명령 거부
 * - 모터 정지는 PWM=0, 방향 핀=LOW로 처리
 */
class MotorControl {
public:
  // 모터 및 드라이버 개수
  static const uint8_t NUM_MOTORS = 5;  // 로봇팔: 5개 모터
  static const uint8_t NUM_DRIVERS = 3;
  
  // 모터 번호 상수 (1-based: M1 ~ M5)
  static const uint8_t MOTOR_1 = 1;  // 그리퍼 (Gripper) - TB6612FNG #1 - A
  static const uint8_t MOTOR_2 = 2;  // 손목 관절 (Wrist Tilt) - TB6612FNG #1 - B
  static const uint8_t MOTOR_3 = 3;  // 팔꿈치 관절 (Elbow Joint) - TB6612FNG #2 - A
  static const uint8_t MOTOR_4 = 4;  // 어깨 관절 (Shoulder Joint) - TB6612FNG #2 - B
  static const uint8_t MOTOR_5 = 5;  // 베이스 회전 (Base Rotation) - TB6612FNG #3 - A
  
  /**
   * 생성자
   */
  MotorControl();
#if MOTIONBRAIN_ENABLE_FINITE_PROFILE_DRIVER
  MotorControl(const MotorControl&) = delete;
  MotorControl& operator=(const MotorControl&) = delete;
#endif
  
  /**
   * 모터 제어 모듈 초기화
   * @return 초기화 성공 여부
   */
  bool init();
  
  /**
   * 기본 속도 설정
   * forward()/reverse() 호출 시 이 속도를 사용
   * @param speed 기본 속도 (0 ~ 255)
   * @return 성공 여부
   */
  bool setDefaultSpeed(uint8_t speed);
  
  /**
   * 기본 속도 가져오기
   * @return 기본 속도 (0 ~ 255)
   */
  uint8_t getDefaultSpeed() const;
  
  /**
   * 개별 모터 속도 설정
   * @param motorId 모터 번호 (1 ~ 5, M1 ~ M5)
   * @param speed 속도 (-255 ~ 255, 음수: 역방향)
   * @return 성공 여부 (상태 체크 실패 시 false)
   */
  bool setSpeed(uint8_t motorId, int16_t speed);
  
  /**
   * 모든 모터 속도 설정 (동일한 속도)
   * @param speed 속도 (-255 ~ 255, 음수: 역방향)
   * @return 성공 여부 (상태 체크 실패 시 false)
   */
  bool setSpeedAll(int16_t speed);
  // Software command ownership epoch, not measured motion. Target changes and
  // STOP/OFF from every API invalidate HTTP manual lease snapshots.
  uint64_t controlEpoch(uint8_t motorId) const {return motorId>=1&&motorId<=NUM_MOTORS?controlEpoch_[motorId-1]:0;}

  
  /**
   * 모터 정방향 구동 (기본 속도 사용)
   * @param motorId 모터 번호 (1 ~ 5, M1 ~ M5)
   * @return 성공 여부
   */
  bool forward(uint8_t motorId);
  
  /**
   * 모터 정방향 구동 (속도 비율 지정)
   * @param motorId 모터 번호 (1 ~ 5, M1 ~ M5)
   * @param percent 속도 비율 (0 ~ 100, 일반·V2는 PWM 255 기준)
   * @return 성공 여부
   */
  bool forward(uint8_t motorId, uint8_t percent);
  
  /**
   * 모터 역방향 구동 (기본 속도 사용)
   * @param motorId 모터 번호 (1 ~ 5, M1 ~ M5)
   * @return 성공 여부
   */
  bool reverse(uint8_t motorId);
  
  /**
   * 모터 역방향 구동 (속도 비율 지정)
   * @param motorId 모터 번호 (1 ~ 5, M1 ~ M5)
   * @param percent 속도 비율 (0 ~ 100, 일반·V2는 PWM 255 기준)
   * @return 성공 여부
   */
  bool reverse(uint8_t motorId, uint8_t percent);
  
  /**
   * 개별 모터 정지
   * @param motorId 모터 번호 (1 ~ 5, M1 ~ M5)
   * @return 성공 여부 (상태 체크 실패 시 false)
   */
  bool stop(uint8_t motorId);
  
  /**
   * 모든 모터 정지
   * @return 성공 여부 (상태 체크 실패 시 false)
   */
  bool stopAll();

  /**
   * 개별 모터 즉시 정지 (상태 무시, PWM=0, 방향 핀=LOW)
   * @param motorId 모터 번호 (1 ~ 5, M1 ~ M5)
   * @return 성공 여부
   */
#if MOTIONBRAIN_ENABLE_WHOLE_ARM_POLICY
  bool beginPolicyOutput(uint8_t motorId, int16_t pwm);
#if MOTIONBRAIN_ENABLE_ELBOW_WAVE
  bool writePolicyElbowStep(int16_t pwm);
#endif
#if MOTIONBRAIN_ENABLE_ELBOW_TIMER
  bool prepareTimedElbow();
  void publishTimedWrite(uint8_t motor,uint32_t writtenAt,int16_t pwm,bounded::OutputReason reason);
  void clearTimedPins(uint8_t motor);
#endif
  bool writePolicyCorrection(int16_t pwm);
  bool endPolicyOutput(uint8_t motorId);
  uint8_t pwmChannel(uint8_t motorId) const { return PWM_CHANNELS[motorId-1]; }
#endif
  bool hardStop(uint8_t motorId);
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  // 주 루프의 진단용 순차 읽기. 핀 전압이나 축의 회전 여부는 알 수 없다.
  using OutputRegisters = output_readback::Sample;
  OutputRegisters outputRegisters(uint8_t motorId) const;
  void checkDriverOutputs();
  bool confirmDriverOff();
  bool driverBlocked() const { return firstFault_.reason != nullptr; }
  const output_readback::Fault& firstDriverFault() const { return firstFault_; }
  uint8_t checkedDriveMask() const { return checkedDriveMask_; }
#if !MOTIONBRAIN_MANUAL_ONLY
  // 하위 3비트 순서는 M1의 AIN1, AIN2, PWMA. 출력 제어에는 사용하지 않는다.
  struct GripperPins {
    unsigned gpioEnable, inputEnable, inputHigh, openDrain;
    unsigned mux[3], route[3], channel, timer;
  };
  GripperPins gripperPins() const;
#endif
#endif

  /**
   * 모든 모터 즉시 정지 (상태 무시, PWM=0, 방향 핀=LOW)
   */
  void hardStopAll();
  
  /**
   * 비상 정지 (상태 무시하고 즉시 정지)
   * 모든 모터 정지 (PWM=0, 방향 핀=LOW)
   */
  void emergencyStop();
  
  /**
   * 모터 활성화 여부 확인
   * @param motorId 모터 번호 (1 ~ 5, M1 ~ M5)
   * @return 활성화 여부
   */
  bool isEnabled(uint8_t motorId) const;
  
  /**
   * 모든 모터 활성화 여부 확인 (하나라도 활성화되어 있으면 true)
   * @return 활성화 여부
   */
  bool isEnabled() const;
  
  /**
   * 현재 모터 속도 가져오기
   * @param motorId 모터 번호 (1 ~ 5, M1 ~ M5)
   * @return 현재 속도 (-255 ~ 255)
   */
  int16_t getSpeed(uint8_t motorId) const;
  
  /**
   * 모터 제어 업데이트 (주기적으로 호출)
   * 점진적 속도 변경 처리
   * loop()에서 주기적으로 호출해야 함
   */
  void update();
#if MOTIONBRAIN_WRIST_RAMP_PROBE
  void updateBoundedWrist(uint32_t ordinal);
#endif

  // Applied signed PWM writes, not measured shaft speed. Ordinal 0 is legacy/
  // unowned output; the bounded executor owns attribution while an action runs.
  void setActionOrdinal(uint32_t ordinal) {
#if MOTIONBRAIN_ENABLE_FINITE_PROFILE_DRIVER
    if (finiteLease_ != 0) return;
#endif
    actionOrdinal_ = ordinal;
  }
#if MOTIONBRAIN_DUAL_VIEW_TIMER
  bool initBoundedDeadline();
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  bool armManualDeadline(uint8_t motor, uint32_t acceptedAt, bool start);
#endif
  bool armBoundedDeadline(uint8_t motor, uint32_t startMs, uint32_t durationMs);
  bool serviceBoundedDeadline();
  void releaseBoundedDeadline();
#endif
#if MOTIONBRAIN_ENABLE_ELBOW_TIMER || MOTIONBRAIN_DUAL_VIEW_TIMER
  const bounded::AppliedOutputLog& outputLog() const;
#else
  const bounded::AppliedOutputLog& outputLog() const { return outputLog_; }
#endif
  bool hasPendingOutput() const;
  bool beginM4Goal(int16_t pwm);
  void endM4Goal();
  bool m4GoalOwned() const { return m4GoalOwned_; }

#if MOTIONBRAIN_ENABLE_FINITE_PROFILE_DRIVER
  // Offline adapter boundary only. All calls (including legacy calls) must be
  // externally serialized; this is not a lock or an electrical OFF proof.
  // One lease owns every motor. IDs are never reused during this object's life.
  bool finiteProfileReady() const;
  bool finiteProfileOwned() const;
  void invalidateFiniteProfileLease();
  bool acquireFiniteProfileLease(uint32_t ordinal, uint32_t& lease);
  bool bindFiniteProfileEvidence(uint32_t lease, const char* bootId,
                                 const char* commandId, uint32_t requestEpoch);
  const finite_profile::DriverOutputEvidence* findFiniteProfileEvidence(
      const char* bootId, const char* commandId) const;
  const finite_profile::DriverOutputEvidence* finiteProfileEvidence(uint32_t lease) const;
  size_t finiteProfileEvidenceCount() const;
  bool finiteProfileLeaseMatches(uint32_t lease) const;
  bool finiteProfileLeaseSealed(uint32_t lease) const;
  bool finiteProfileAllowed(uint32_t lease) const;
  bool finiteProfileSoftwareOff(uint32_t lease) const;
  bool applyFiniteProfile(uint32_t lease, uint8_t motorId, int16_t pwm, uint32_t& writtenAt);
  // Returns M2's PWM-zero write time; the call also completes the other OFF writes.
  bool stopFiniteProfile(uint32_t lease, uint32_t& writtenAt);
  bool releaseFiniteProfileLease(uint32_t lease);
#endif

private:
#if MOTIONBRAIN_DUAL_VIEW_TIMER
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2 && !MOTIONBRAIN_MANUAL_ONLY
  bool pulseTargetsMatch() const;
#endif
  bool writeBoundedPwm(uint8_t motor, int16_t speed, bounded::OutputReason reason);
  void publishBoundedCutoff();
#endif
  bool m4GoalOwned_ = false;
#if MOTIONBRAIN_ENABLE_FINITE_PROFILE_DRIVER
  bool finiteInitialized_ = false;
  uint32_t finiteLease_ = 0;
  uint32_t finiteLeaseCounter_ = 0;
  uint32_t finiteM2OffWriteAt_ = 0;
  bool finiteLeaseSealed_ = false;
  finite_profile::DriverEvidenceStore finiteEvidence_;
  void sealFiniteProfileAndStop();
#endif
  uint32_t actionOrdinal_ = 0;
  bounded::AppliedOutputLog outputLog_;
  uint32_t recordActualWrite(uint8_t motorId, int16_t pwm,
                             bounded::OutputReason reason, uint32_t ordinal);
  // TB6612FNG 핀 정의
  // TB6612FNG #1 (모터 M1, M2)
  static const uint8_t PIN_AIN1_1 = 16;     // 모터 A 방향 1
  static const uint8_t PIN_AIN2_1 = 17;     // 모터 A 방향 2
  static const uint8_t PIN_PWMA_1 = 18;     // 모터 A PWM
  static const uint8_t PIN_BIN1_1 = 19;     // 모터 B 방향 1
  static const uint8_t PIN_BIN2_1 = 21;     // 모터 B 방향 2
  static const uint8_t PIN_PWMB_1 = 22;     // 모터 B PWM
  
  // TB6612FNG #2 (모터 M3, M4)
  static const uint8_t PIN_AIN1_2 = 23;     // 모터 A 방향 1
  static const uint8_t PIN_AIN2_2 = 25;     // 모터 A 방향 2
  static const uint8_t PIN_PWMA_2 = 26;     // 모터 A PWM
  static const uint8_t PIN_BIN1_2 = 27;     // 모터 B 방향 1
  static const uint8_t PIN_BIN2_2 = 32;     // 모터 B 방향 2
  static const uint8_t PIN_PWMB_2 = 33;     // 모터 B PWM
  
  // TB6612FNG #3 (모터 M5)
  static const uint8_t PIN_AIN1_3 = 4;      // 모터 A 방향 1 (M5) — GPIO12에서 변경 (strapping pin 회피)
  static const uint8_t PIN_AIN2_3 = 13;     // 모터 A 방향 2 (M5)
  static const uint8_t PIN_PWMA_3 = 14;     // 모터 A PWM (M5)
  static const uint8_t PIN_UNUSED = 0xFF;   // 미사용 핀 센티넬 (절대 pinMode 호출 금지)
  static const uint8_t PIN_BIN1_3 = 15;     // 모터 B 방향 1 (미사용 — 상수 정의만 존재, pinMode/digitalWrite 호출 없음)
  static const uint8_t PIN_BIN2_3 = PIN_UNUSED;  // 모터 B 방향 2 (미사용 — GPIO0 부트핀 회피)
  static const uint8_t PIN_PWMB_3 = PIN_UNUSED;  // 모터 B PWM (미사용 — GPIO35 입력전용 회피)
  
  // PWM 채널 정의
  static const uint8_t PWM_CHANNEL_M1 = 0;  // 모터 M1 (그리퍼) PWM 채널
  static const uint8_t PWM_CHANNEL_M2 = 1;  // 모터 M2 (손목) PWM 채널
  static const uint8_t PWM_CHANNEL_M3 = 2;  // 모터 M3 (팔꿈치) PWM 채널
  static const uint8_t PWM_CHANNEL_M4 = 3;  // 모터 M4 (어깨) PWM 채널
  static const uint8_t PWM_CHANNEL_M5 = 4;  // 모터 M5 (베이스) PWM 채널
  // PWM 채널 배열 — emergencyStop/update 루프에서 산술 의존 방지
  static const uint8_t PWM_CHANNELS[NUM_MOTORS];
  static const uint8_t PWM_PINS[NUM_MOTORS];
  
  // PWM 설정
  static const uint32_t PWM_FREQUENCY = 1000;  // 1kHz
  static const uint8_t PWM_RESOLUTION = 8;      // 8-bit (0-255)
  
  // 점진적 속도 변경 설정
  static const uint8_t RAMP_STEP_SIZE = 10;      // 속도 변경 단계 크기 (한 번에 변경할 속도)
  static const uint32_t RAMP_INTERVAL_MS = 50;   // 속도 변경 간격 (밀리초)
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  bool manualGripRenewed_ = false;  // 현재 M1 조작에서 유지 요청까지 승인됐는지
#endif
  
  // 모터 상태 배열
  bool enabled_[NUM_MOTORS];           // 각 모터 활성화 여부
  int16_t currentSpeed_[NUM_MOTORS];   // 각 모터 현재 속도 (-255 ~ 255)
  int16_t targetSpeed_[NUM_MOTORS];    // 각 모터 목표 속도 (-255 ~ 255)
  uint64_t controlEpoch_[NUM_MOTORS];
  uint32_t lastUpdateTime_[NUM_MOTORS]; // 각 모터 마지막 업데이트 시간 (밀리초)
  
  // 기본 속도 설정
  uint8_t defaultSpeed_;               // 기본 속도 (0 ~ 255)
  
  // 드라이버별 오류 상태 추적
  bool driverError_[NUM_DRIVERS];  // 해당 드라이버의 제어기 출력 경로 오류
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  output_readback::Fault firstFault_{};
  uint8_t checkedDriveMask_ = 0;
  void latchDriverError(uint8_t motor, int16_t expected, OutputRegisters observed, const char* reason);
#endif
  
  /**
   * 안전 검사 (private)
   * @param action 동작 이름 (로그용)
   * @return 안전 여부 (ARMED 상태면 true)
   */
  bool checkSafety(const char* action);
  
  /**
   * 현재 시스템 상태 가져오기
   * 전역 객체 systemState 참조
   */
  SystemState getCurrentState() const;
  
  /**
   * 모터 ID 유효성 검사 (1-based: 1 ~ 5)
   * @param motorId 모터 번호 (1 ~ 5)
   * @return 유효 여부
   */
  bool isValidMotorId(uint8_t motorId) const;
  
  /**
   * 모터 번호를 배열 인덱스로 변환 (1-based → 0-based)
   * @param motorId 모터 번호 (1 ~ 5)
   * @return 배열 인덱스 (0 ~ 4)
   */
  uint8_t motorIdToIndex(uint8_t motorId) const;
  
  /**
   * 배열 인덱스를 모터 번호로 변환 (0-based → 1-based)
   * @param index 배열 인덱스 (0 ~ 4)
   * @return 모터 번호 (1 ~ 5)
   */
  uint8_t indexToMotorId(uint8_t index) const;
  
  /**
   * 개별 모터 제어 (내부 헬퍼)
   * @param motorId 모터 번호 (1 ~ 5)
   * @param speed 속도 (-255 ~ 255)
   * @return 성공 여부
   */
  bool setMotorSpeedInternal(uint8_t motorId, int16_t speed);

  /**
   * 개별 모터 출력을 즉시 차단 (내부 헬퍼)
   * @param motorId 모터 번호 (1 ~ 5)
   */
  void forceMotorOutputOff(uint8_t motorId);
  
  /**
   * 모터 번호로 드라이버 번호 가져오기
   * @param motorId 모터 번호 (1 ~ 5)
   * @return 드라이버 번호 (0 ~ 2)
   */
  uint8_t getDriverId(uint8_t motorId) const;
  
  /**
   * 모터 번호로 드라이버 내 모터 인덱스 가져오기 (A=0, B=1)
   * @param motorId 모터 번호 (1 ~ 5)
   * @return 드라이버 내 모터 인덱스 (0=A, 1=B)
   */
  uint8_t getMotorIndexInDriver(uint8_t motorId) const;
  
  /**
   * 속도 비율을 실제 속도로 변환
   * @param percent 속도 비율 (0 ~ 100)
   * @return 실제 속도 (0 ~ 255)
   */
  uint8_t percentToSpeed(uint8_t percent) const;
};

#endif // MOTOR_DRIVER_H
