#include "teleop_fixture.inc"
#include "control/dispatcher.h"
#define strlcpy(dest, src, size) snprintf(dest, size, "%s", src)
#include "../../src/control/safety_gate.cpp"
#undef strlcpy

HardwareSerial Serial1;
Dispatcher dispatcher;

static std::string frame(unsigned seq, bool healthy, bool deadman = false, bool nonfinite = false) {
  return std::string("{\"type\":\"teleop\",\"ts_ms\":") + std::to_string(seq * 40) +
    ",\"seq\":" + std::to_string(seq) + ",\"session\":1,\"deadman\":" + (deadman ? "true" : "false") +
    ",\"reach\":0,\"lift\":0,\"twist\":0,\"grip_open\":true,\"grip_close\":false,\"led_toggle_seq\":0,"
    "\"imu_ok\":" + (healthy ? "true" : "false") + ",\"range_ok\":false,\"dist_cm\":0,"
    "\"gyro_x\":" + (nonfinite ? "nan" : "0") + ",\"vibe\":0}\n";
}

// main.cpp와 같은 순서. 독립 브리지나 시뮬레이션이 선택되면 그 표본을 사용한다.
static void cycle(const SensorSnapshot* other = nullptr) {
  teleopAdapter.processInput();
  safetyMonitor.update(other ? *other : teleopAdapter.getEmbeddedSafetySnapshot());
  BoundedActions::tick();
  teleopAdapter.updateControl();
  motorControl.update();
}

int main(int argc, char** argv) {
  using namespace bounded;
  assert(argc == 2);
  const std::string mode = argv[1];
  const uint32_t first = mode == "wrap" ? UINT32_MAX - 2U : 1U;
  assert(motorControl.init());
  safetyMonitor.init(&systemState, &motorControl, &motionSequence);
  safetyGate.init(&systemState, &safetyMonitor);
  assert(teleopAdapter.init(&systemState, &motorControl, &motionSequence, &safetyMonitor,
                            &angleController, &shoulderAngleController, &commandBus, &dispatcher));
  assert(systemState.transitionTo(SystemState::IDLE));
  BoundedActions::init();
  Serial1.append(frame(first, true));
  cycle();
  const auto independent = teleopAdapter.getEmbeddedSafetySnapshot();
  assert(!safetyMonitor.isMotionBlocked());
  assert(BoundedActions::beforeLegacyCommand(CommandType::ARM) && systemState.arm());
  Request r;
  std::strcpy(r.bootId, BoundedActions::outputBootId());
  std::strcpy(r.commandId, "seq-v2-00000000000000000000000000000001");
  r.motor = 3; r.pwm = -178; r.durationMs = 1200;
  const auto a = BoundedActions::submit(r);
  assert(a.code == SubmitCode::Accepted);
  motorControl.update();
  assert(duty[2] == 10);
  nowMs += 80;
  Serial1.append(frame(first+1, mode == "healthy" || mode == "nan", false, mode == "nan")
                 + frame(first+2, true, mode == "override"));
  cycle(mode == "other" ? &independent : nullptr);
  assert(!Serial1.available() && !teleopAdapter.getParseErrors() && teleopAdapter.getPacketsReceived() == 3);
  assert(!teleopAdapter.isControlActive() && teleopAdapter.getLastSequence() == first+2);
  assert(teleopAdapter.getEmbeddedSafetyPacketsReceived() == 3);
  assert(teleopAdapter.getEmbeddedSafetySnapshot().sourceTimestampMs ==
         (first + (mode == "healthy" ? 2U : 1U)) * 40U);
  if (mode == "other" || mode == "healthy") {
    assert(!safetyMonitor.isMotionBlocked() && a.record->state == State::Running && duty[2] == 20);
    BoundedActions::cancel(Reason::Cancelled);
    if (mode == "healthy") {
      const auto at = teleopAdapter.getEmbeddedSafetySnapshot().lastUpdateMs;
      nowMs += SafetyMonitor::SENSOR_STALE_MS + 1;
      Serial1.append(frame(3, true) + frame(2, true));
      cycle();
      assert(teleopAdapter.getEmbeddedSafetySnapshot().lastUpdateMs == at);
      assert(safetyMonitor.getBlockReason() == SafetyBlockReason::SENSOR_STALE);
    }
    return 0;
  }
  assert(safetyMonitor.getBlockReason() == SafetyBlockReason::IMU_FAULT);
  assert(systemState.getState() == SystemState::IDLE);
  assert(a.record->state == State::Cancelled && a.record->outputOff);
  assert(a.record->reason == (mode == "override" ? Reason::OperatorOverride : Reason::StateChanged));
  assert(!motorControl.hasPendingOutput() && BoundedActions::executor()->sequenceLocked());
  for (auto value : duty) assert(!value);
  cycle();
  assert(safetyMonitor.isMotionBlocked());
  if (mode == "fault") {
    nowMs += 40;
    Serial1.append(frame(first+1, false));
    cycle();  // 이미 관측한 정상 시각을 재수신된 과거 고장으로 되돌리지 않는다.
  }
  const auto faultAt = teleopAdapter.getEmbeddedSafetySnapshot().lastUpdateMs;
  for (auto repeated : {first+2, first+1}) {
    nowMs += 40;
    Serial1.append(frame(repeated, true));
    cycle();
    assert(safetyMonitor.isMotionBlocked());
    assert(teleopAdapter.getEmbeddedSafetySnapshot().lastUpdateMs == faultAt);
  }
  nowMs += 40;
  Serial1.append(frame(first+3, true) + frame(first+2, true));
  cycle();
  assert(teleopAdapter.getEmbeddedSafetySnapshot().sourceTimestampMs == (first+3)*40U);
  assert(!safetyMonitor.isMotionBlocked() && !motorControl.hasPendingOutput());
  assert(systemState.getState() == SystemState::IDLE && BoundedActions::executor()->sequenceLocked());
  // 정상 복구 뒤에도 늦은 고장은 수용하되 이미 쓴 정상 표본으로 재해제하지 않는다.
  nowMs += 40;
  Serial1.append(frame(first+1, false));
  cycle();
  assert(safetyMonitor.getBlockReason() == SafetyBlockReason::IMU_FAULT);
  nowMs += 40;
  Serial1.append(frame(first+3, true));
  cycle();
  assert(safetyMonitor.getBlockReason() == SafetyBlockReason::IMU_FAULT);
}
