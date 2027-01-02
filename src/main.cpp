#include "control/whole_arm_service.h"
#include "control/wrist_stage_trace.h"
#include "control/m4_motion_trace.h"
#include "control/m4_goal_service.h"
#include <Arduino.h>
#include <esp_system.h>
#include "control/finite_profile_runtime.h"
#include "control/finite_profile_trial_catalog.h"
#include "system/system_init.h"
#include "motor/motor_driver.h"        // MotorControl 사용
#include "motion/robot_arm.h"          // RobotArm 사용 (Phase 2-A)
#include "motion/motion_sequence.h"    // MotionSequence 사용 (Phase 2-B)
#include "input/m4_stage_service.h"
#include "input/serial_command.h"      // SerialCommand 사용
#include "input/teleop_adapter.h"      // TeleopAdapter 사용
#include "network/wifi_ap.h"           // WiFiAP 사용
#include "network/wifi_provisioning.h" // Wi-Fi NVS provisioning
#include "network/web_server.h"        // MotionBrainWebServer 사용
#if MOTIONBRAIN_V2_READ_STREAM
#include "network/v2_read_stream.h"
#endif
#include "peripheral/search_light.h"   // SearchLight 사용
#include "peripheral/shoulder_angle_sensor.h"
#include "bridge/stm32_bridge.h"
#include "control/angle_controller.h"
#include "control/command_bus.h"
#include "control/event_log.h"
#include "control/dispatcher.h"
#include "control/bounded_action_service.h"
#include "control/guarded_routine_executor.h"
#include "control/hardware_feedback.h"
#include "control/safety_gate.h"
#include "control/shoulder_angle_controller.h"
#include "safety/safety_monitor.h"
#include "debug/debug_log.h"

#ifndef MOTIONBRAIN_CONTROLLER_HOSTNAME
#define MOTIONBRAIN_CONTROLLER_HOSTNAME "motionbrain"
#endif

// 전역 객체 생성
SystemStateManager systemState;
MotorControl motorControl;        // MotorControl 객체 생성
RobotArm robotArm(&motorControl); // RobotArm 객체 생성 (Phase 2-A)
MotionSequence motionSequence;    // MotionSequence 객체 생성 (Phase 2-B)
SerialCommand serialCommand;      // SerialCommand 객체 생성
TeleopAdapter teleopAdapter;      // 유선 handheld teleop adapter
WiFiAP wifiAP;                    // WiFiAP 객체 생성
MotionBrainWebServer webServer;   // MotionBrainWebServer 객체 생성
SearchLight searchLight;          // SearchLight 객체 생성
ShoulderAngleSensor shoulderAngleSensor; // M4 AS5600 I2C feedback + VP diagnostic
Stm32Bridge stm32Bridge;          // STM32 센서 브리지
SafetyMonitor safetyMonitor;      // 센서 기반 safety 모니터
AngleController angleController;  // base 상대각 폐루프 제어
ShoulderAngleController shoulderAngleController; // M4 AS5600 절대각 폐루프
EventLog eventLog;                // 최근 시스템 이벤트 로그
CommandBus commandBus;            // 공통 명령 버스
Dispatcher dispatcher;            // 공통 명령 디스패처
SafetyGate safetyGate;            // 공통 safety 정책 게이트
WifiProvisioningConfig wifiConfig;
bool homeWifiMode = false;

namespace {
#if MOTIONBRAIN_ENABLE_FINITE_PROFILE_RUNTIME
bool issueFiniteToken(finite_profile::Token& token) {
  esp_fill_random(token.bytes, sizeof(token.bytes));
  return true;
}
#endif


void buildFallbackApCredentials(char* ssid, size_t ssidSize, char* password, size_t passwordSize) {
  const uint64_t mac = ESP.getEfuseMac();
  const uint16_t suffix = static_cast<uint16_t>(mac & 0xFFFFU);
  snprintf(ssid, ssidSize, "MotionBrain-%04X", suffix);
  snprintf(password, passwordSize, "mb%012llX", static_cast<unsigned long long>(mac));
}

bool motorReady = false;

const SensorSnapshot& getActiveSafetySnapshot() {
  if (stm32Bridge.isSimulationEnabled() || stm32Bridge.isConnected()) {
    return stm32Bridge.getSnapshot();
  }
  if (teleopAdapter.hasEmbeddedSafetySnapshot()) {
    return teleopAdapter.getEmbeddedSafetySnapshot();
  }
  return stm32Bridge.getSnapshot();
}

} // namespace

/**
 * setup() - ESP32 부팅 시 한 번만 실행
 * 
 * 초기화 작업을 수행합니다.
 */
void setup() {
  // 1. 로그 시스템 초기화 (가장 먼저)
  DebugLog::init(115200);
  DebugLog::info("=== MotionBrain System Boot ===");
  
  // 2. SystemStateManager 객체는 이미 생성됨 (전역 변수)
  // 생성자는 자동으로 호출됨 (BOOT 상태로 시작)
  DebugLog::stateChange("BOOT", systemState.getStateString(), "System initialized");
  
  // 3. 현재 상태 확인 및 로그 출력
  SystemState currentState = systemState.getState();
  const char* stateString = systemState.getStateString();
  
  DebugLog::debug("Current state (enum): %d", (int)currentState);
  DebugLog::info("Current state (string): %s", stateString);
  
  // 4. 타임아웃 설정 (기본값은 생성자에서 5000ms로 설정됨)
  systemState.setTimeout(30000);
  DebugLog::debug("Safety timeout: 30000ms");
  
  // 5. TB6612FNG 기반 5축 모터 제어 모듈 초기화
  if (!motorControl.init()) {
    DebugLog::error("Motor control initialization failed");
    // 오류 발생 시 시스템을 FAULT 상태로 전환
    systemState.transitionTo(SystemState::FAULT);
    return;  // 더 이상 진행하지 않음
  }

  motorReady = true;

  // M4 shoulder AS5600 feedback (temporary I2C pins) and VP analog diagnostic.
  shoulderAngleSensor.init();
  
  // 6. BOOT → IDLE 자동 전환 (시스템 초기화 완료)
  if (systemState.getState() == SystemState::BOOT) {
    systemState.transitionTo(SystemState::IDLE);
  }
  
  // 7. 서치라이트 초기화
  searchLight.init();

  // 8. STM32 센서 브리지 및 safety 모니터 초기화
  stm32Bridge.init();
  safetyMonitor.init(&systemState, &motorControl, &motionSequence);
  angleController.init(&systemState, &robotArm, &safetyMonitor);
  shoulderAngleController.init(&systemState, &robotArm, &motorControl,
                               &safetyMonitor, &shoulderAngleSensor);
  HardwareFeedback::initBaseYawReference();

  // 9. 모션 시퀀스 초기화 (base angle step 지원)
  motionSequence.init(&robotArm, &systemState, &angleController,
                      &shoulderAngleController);

  safetyGate.init(&systemState, &safetyMonitor);
  dispatcher.init(&systemState, &motorControl, &robotArm, &motionSequence, &searchLight,
                  &safetyGate, &angleController, &shoulderAngleController);

  // 10. 시리얼 명령 모듈 초기화
  serialCommand.init(&systemState, &motorControl, &robotArm, &motionSequence, &searchLight,
                     &commandBus, &dispatcher);

  // 10-B. 유선 handheld teleop adapter 초기화
  teleopAdapter.init(&systemState, &motorControl, &motionSequence, &safetyMonitor,
                     &angleController, &shoulderAngleController, &commandBus, &dispatcher);
  
  // 11. Wi-Fi 초기화
  WifiProvisioning::clearRequestedOnBoot();
  homeWifiMode = WifiProvisioning::promptIfMissing(wifiConfig);
  if (homeWifiMode &&
      wifiAP.initStation(wifiConfig.ssid, wifiConfig.password, MOTIONBRAIN_CONTROLLER_HOSTNAME)) {
    DebugLog::info("Wi-Fi STA: Ready");
    DebugLog::info("Access controller at: http://%s.local or http://%s",
                   MOTIONBRAIN_CONTROLLER_HOSTNAME, wifiAP.getIP().toString().c_str());
  } else {
    homeWifiMode = false;
    DebugLog::warn("Wi-Fi STA unavailable; falling back to MotionBrain-AP");
    char apSSID[33] = {0};
    char apPassword[32] = {0};
    buildFallbackApCredentials(apSSID, sizeof(apSSID), apPassword, sizeof(apPassword));
    if (!wifiAP.init(apSSID, apPassword)) {
      DebugLog::error("Wi-Fi AP initialization failed");
      // Wi-Fi AP 실패는 치명적 오류는 아니므로 계속 진행
    } else {
      DebugLog::info("Wi-Fi AP: Ready for connections");
      DebugLog::info("Connect to SSID: %s", apSSID);
      DebugLog::info("AP password: %s", apPassword);
      DebugLog::info("AP IP: %s", wifiAP.getIP().toString().c_str());
    }
  }

  if (wifiConfig.commandToken[0] == '\0') {
    DebugLog::warn("Command token not provisioned; web POST commands will be rejected");
  }

  // 12. 웹 서버 초기화 (Wi-Fi AP 이후에 초기화)
  BoundedActions::init();
  if (!webServer.init(&systemState, &motorControl, &robotArm, &motionSequence, &searchLight,
                      &commandBus, &dispatcher, 80,
                      wifiConfig.commandToken)) {
    DebugLog::error("Web server initialization failed");
    // 웹 서버 실패는 치명적 오류는 아니므로 계속 진행
  } else {
    DebugLog::info("Web Server: Ready");
#if MOTIONBRAIN_V2_READ_STREAM
    v2_read::begin();
#endif
    DebugLog::info("Access dashboard at: http://%s", wifiAP.getIP().toString().c_str());
  }
  
#if MOTIONBRAIN_ENABLE_FINITE_PROFILE_RUNTIME
  const auto* boundedCore = BoundedActions::executor();
  const finite_profile::TrialCatalog finiteCatalog;
  if (!boundedCore || !finite_profile::runtime::init(motorControl,
      finiteCatalog.profiles, finite_profile::TRIAL_PROFILE_COUNT, boundedCore->bootId(), issueFiniteToken))
    DebugLog::error("Finite profile runtime unavailable");
#endif

  DebugLog::info("Boot complete - system is in %s state", systemState.getStateString());
  DebugLog::info("=== MotionBrain Core Ready: 5-axis control + web UI ===");
  eventLog.push("system", "BOOT_COMPLETE", EventSeverity::INFO, systemState.getStateString());
}

/**
 * loop() - setup() 후 무한 반복 실행
 * 
 * Phase 1.5-2: Wi-Fi AP + Web UI
 * - 상태 머신 업데이트 (타임아웃 체크)
 * - 시리얼 명령 처리
 * - Wi-Fi AP 클라이언트 접속 관리
 * - 웹 서버 HTTP 요청 처리
 */
void loop() {
  if (!motorReady) {
    // Arduino는 setup()이 중간에 끝나도 loop()를 호출한다.
    delay(100);
    return;
  }
  WRIST_STAGE(Input);
  M4Diagnostics::trace().loopStarted(M4Diagnostics::nowUs());
  // 상태 머신 업데이트 (타임아웃 체크)
  systemState.update();

  // The finite runtime and all safety/driver calls share this one loop task.
  const bool finiteWindow = finite_profile::runtime::motionPending();
  const bool goalWindow = M4GoalService::pending();
  if (M4GoalService::serialHeld()) {
    serialCommand.clearCommand();
    M4GoalService::pollStop();
  }

  // Bound UART work during the short finite execution window.
  stm32Bridge.update((finiteWindow || goalWindow) ? 128 : 0);

  // 유선 handheld teleop 입력 수신. 출력 적용은 safety 평가 이후에 수행한다.
  teleopAdapter.processInput((finiteWindow || goalWindow) ? 128 : 0);

  // 센서 기반 safety 평가
  WRIST_STAGE(Safety);
  const SensorSnapshot& safetySnapshot = getActiveSafetySnapshot();
  safetyMonitor.update(safetySnapshot);
  finite_profile::runtime::update();
#if MOTIONBRAIN_WRIST_RAMP_PROBE
  BoundedActions::tickAfterSafety(commandBus.hasPendingControlCommand());
#else
  BoundedActions::tick();
#endif

  // M4 AS5600 절대각 갱신 및 폐루프 제어. 모터 출력 업데이트 전에
  // 실행해 목표 도달/센서 고장 시 즉시 M4를 차단한다.
  // M4 I2C diagnostics can block; the finite catalog owns M2 only.
  WRIST_STAGE(Sensor);
  if (!finiteWindow) shoulderAngleSensor.update(motorControl.getSpeed(MotorControl::MOTOR_4));
  BoundedActions::tick();
  WRIST_STAGE(Control);
  M4GoalService::update();
  shoulderAngleController.update();
#if MOTIONBRAIN_M4_MOTION_TRACE
  m4_trace::sample(shoulderAngleSensor);
#endif

  // base 상대각 폐루프 업데이트
  angleController.update(safetySnapshot);

  // Read-only hardware feedback sampling. This never enables physical routine
  // execution by itself.
  HardwareFeedback::updateBaseYawReference();

  // 공통 명령 처리
  dispatcher.dispatchPending(commandBus);

  // 유선 handheld teleop 출력 처리
  teleopAdapter.updateControl();
  
  // 모터 제어 업데이트 (점진적 속도 변경 처리)
  BoundedActions::tick();
  WRIST_STAGE(Motor);
  M4GoalService::update();
#if MOTIONBRAIN_ENABLE_WHOLE_ARM_POLICY
  WholeArmService::update();
#endif
  motorControl.update();

  // 모션 시퀀스 업데이트 (Phase 2-B)
  WRIST_STAGE(Routines);
  motionSequence.update();

  // Guarded routine executor status/timeout scaffold. Physical execution is
  // disabled by firmware policy until explicitly implemented.
  GuardedRoutineExecutor::update();
  // 통신 작업 사이에도 해당 프로필의 정지 시점이 지났는지 확인한다.
#if MOTIONBRAIN_WRIST_FINISH_PROBE
  BoundedActions::finishWristIfDue();
#elif MOTIONBRAIN_DUAL_VIEW_SEQUENCE
  BoundedActions::finishApproachIfDue();
#endif
  
  // 시리얼 명령 처리
  WRIST_STAGE(SerialIO);
  if (!finite_profile::runtime::motionPending() && !M4GoalService::serialHeld() && !goalWindow) serialCommand.update();
#if MOTIONBRAIN_WRIST_FINISH_PROBE
  BoundedActions::finishWristIfDue();
#elif MOTIONBRAIN_DUAL_VIEW_SEQUENCE
  BoundedActions::finishApproachIfDue();
#endif
  
  // Wi-Fi AP 업데이트 (클라이언트 접속 상태 확인)
  WRIST_STAGE(Wifi);
  if (!finite_profile::runtime::motionPending() && !M4GoalService::pending()) wifiAP.update();
#if MOTIONBRAIN_WRIST_FINISH_PROBE
  BoundedActions::finishWristIfDue();
#elif MOTIONBRAIN_DUAL_VIEW_SEQUENCE
  BoundedActions::finishApproachIfDue();
#endif
  
  // 웹 서버 업데이트 (HTTP 요청 처리)
  // Never deliver an output after potentially blocking HTTP handling.
  // The next loop refreshes UART input and safety before the sole runtime tick.
  WRIST_STAGE(Http);
  if (!finite_profile::runtime::motionPending() && !M4GoalService::pending()) webServer.update();
  BoundedActions::tick();
#if MOTIONBRAIN_V2_READ_STREAM
  v2_read::poll();
#endif
  
  // 최소 딜레이 (CPU 부하 완화 + 웹 서버 응답성 개선)
  WRIST_STAGE(Delay);
  delay(1);
}
