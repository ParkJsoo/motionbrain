#include "v2_read_stream_cases.h"

// 실제 수동 갱신 토큰과 PWM 경로를 연결하고 HTTP 디스패치만 모의한다.
static int manualV2(const bounded::Request& action, const char* mode) {
  using namespace BoundedActions;
  struct WebPort : manual_control::Port {
    bool joint = true, shoulder = false;
    uint8_t axis = 0, percent = 0;
    bool positive = false;
    bool armDeadline(uint8_t motor, uint32_t at, bool start) override {
      return motorControl.armManualDeadline(motor, at, start);
    }
    uint32_t now() const override { return millis(); }
    uint64_t controlEpoch(uint8_t motor) const override { return motorControl.controlEpoch(motor); }
    std::vector<uint8_t> expiredAxes;
    void expired(uint8_t motor) override {
      expiredAxes.push_back(motor);
      motorControl.hardStop(motor);
    }
    bool dispatch() override {
      if (axis) {
        return beforeLegacyCommand(CommandType::MOTOR_RUN, true) &&
               (positive ? motorControl.forward(axis, percent) : motorControl.reverse(axis, percent));
      }
      return beforeLegacyCommand(joint ? CommandType::JOINT_RUN : CommandType::MOTOR_RUN, true) &&
             (shoulder ? robotArm.shoulderUp(100) : joint ? robotArm.baseRight(100) : motorControl.reverse(5, 100));
    }
  } port;
  auto& leases = webServer.leases;
  webServer.port = &port;
  assert(leases.init(action.bootId, port));
  manual_control::Request gesture;
  gesture.motor = 5;
  gesture.percent = 100;
  gesture.start = true;
  std::strcpy(gesture.boot, action.bootId);
  bool sent = false;
  const char* reason = nullptr;
  auto press = [&]() {
    leases.synchronize(port);  // GET /manual_leases
    gesture.generation = leases.state(gesture.motor)->generation;
    return leases.execute(gesture, port, sent, reason);
  };
  auto step = [](unsigned ms) {
    nowMs += ms;
    timer.callback(nullptr);
    BoundedActions::tick();
    motorControl.update();
  };
#if MOTIONBRAIN_OPS_MANUAL
  if (named(mode, "ops")) {
    assert(manual_control::freshOpsRequest("0", 349));
    assert(!manual_control::freshOpsRequest("0", 350));
    assert(manual_control::freshOpsRequest("4294967295", 20));
    for (auto bad : {"", "01", "4294967296", "-1", "201", "12x"})
      assert(!manual_control::freshOpsRequest(bad, 200));
    assert(!press());  // Ordinary ARM is reserved for the autonomous executor.
    assert(!opsManualArmed());
    assert(beforeLegacyCommand(CommandType::DISARM));
    systemState.state = SystemState::IDLE;
    assert(beforeLegacyCommand(CommandType::ARM, true));
    systemState.state = SystemState::ARMED;
    assert(opsManualArmed());
    assert(submit(action).code != bounded::SubmitCode::Accepted);
    assert(press());
    step(60);
    assert(duty[4]);
    step(750);
    assert(!duty[4] && !leases.anyActive());
    safetyGate.allowed = false;
    step(1);
    assert(opsManualArmed());
    safetyGate.allowed = true;
    assert(beforeLegacyCommand(CommandType::DISARM));
    assert(!opsManualArmed());
    systemState.state = SystemState::IDLE;
    assert(beforeLegacyCommand(CommandType::ARM));
    systemState.state = SystemState::ARMED;
    assert(!press());
    return 0;
  }
#endif
  if (!std::strncmp(mode, "driver-", 7)) {
    auto report = []() {
      String json("{");
      appendDriverDiagnostics(json, motorControl);
      json += "}";
      puts(json.c_str());
    };
    report();
    if (named(mode, "driver-expiry")) {
      port.axis = gesture.motor = 1;
      port.positive = gesture.forward = true;
      port.percent = gesture.percent = 80;
      assert(press());
      directionDelayMs = 1;
      step(749);
      step(5);
      assert(!motorControl.driverBlocked() && !motorControl.hasPendingOutput());
      assert(!duty[0] && !pins[16] && !pins[17]);
      GPIO.func_out_sel_cfg[18].inv_sel = true;
      step(3);
      assert(motorControl.driverBlocked());
      return 0;
    }
    if (named(mode, "driver-idle")) {
      systemState.state = SystemState::IDLE;
      duty[4] = 1;
    } else {
      port.axis = gesture.motor = 1;
      port.positive = gesture.forward = true;
      port.percent = gesture.percent = 80;
      assert(press());
      step(0);
      assert(duty[0] == 10);
      GPIO_PIN_MUX_REG[16] = GPIO_PIN_MUX_REG[17] = FUN_IE;
      GPIO.in = 1u << 16;
      duty[0] = 0; // 직전 PWM 주기의 값
      step(1);
      assert(!motorControl.driverBlocked() && !motorControl.checkedDriveMask());
      duty[0] = 10;
      step(1);
      assert(!motorControl.driverBlocked() && motorControl.checkedDriveMask() == 1);
      if (named(mode, "driver-pin")) GPIO.in = 0;
      else if (named(mode, "driver-latch")) GPIO.out = 0;
      else if (named(mode, "driver-route")) GPIO.func_out_sel_cfg[18].inv_sel = true;
      else if (named(mode, "driver-duty")) duty[0] = 1;
      else assert(false);
    }
    step(2);
    assert(systemState.state == SystemState::FAULT && motorControl.driverBlocked());
    assert(!leases.anyActive() && !motorControl.hasPendingOutput());
    String status;
    appendStatusJson(status);
#if MOTIONBRAIN_MANUAL_ONLY
    assert(std::strstr(status.c_str(), "\"manualReady\":false"));
#else
    assert(std::strstr(status.c_str(), "\"sequenceLocked\":true"));
#endif
    for (uint8_t i = 0; i < 5; ++i) assert(!duty[i]);
    report();
    const size_t stopped = writes.size();
    // 신호가 복구되고 FAULT를 해제해도 첫 기록과 재구동 차단을 유지한다.
    GPIO.in = 0;
    GPIO.func_out_sel_cfg[18].inv_sel = false;
    systemState.state = SystemState::IDLE;
    assert(!beforeLegacyCommand(CommandType::ARM));
    systemState.state = SystemState::ARMED;
    assert(!press() && !motorControl.reverse(2, 50) && !motorControl.forward(5));
    assert(submit(action).code == bounded::SubmitCode::SafetyBlocked);
    step(900);
    assert(writes.size() == stopped);
    assert(beforeLegacyCommand(CommandType::STOP));
    motorControl.hardStopAll();
    assert(writes.size() == stopped + 5 && !motorControl.init());
    report();
    return 0;
  }
  if (named(mode, "manual-grip") || named(mode, "manual-grip-stop")) {
    auto start = [&](uint8_t axis, bool forward, uint8_t percent) {
      port.axis = gesture.motor = axis;
      port.positive = gesture.forward = forward;
      port.percent = gesture.percent = percent;
      assert(press());
      auto hold = gesture;
      hold.start = false;
      std::strcpy(hold.leaseId, leases.state(axis)->leaseId);
      step(0);
      return hold;
    };
    auto stop = [&]() {
      leases.invalidate(port.axis, port);
      assert(motorControl.stop(port.axis));
      step(0);
      assert(!duty[port.axis-1] && !motorControl.hasPendingOutput());
    };
    if (named(mode, "manual-grip")) {
      // 1ms 가상 루프에서 같은 버튼을 250ms마다 갱신한다. 첫 구간은 millis 순환을 지난다.
      auto measure = [&](uint8_t axis, int percent) {
        auto hold = start(axis, percent > 0, std::abs(percent));
        const int target = std::abs(percent) * 255 / 100;
        int reached = -1, previous = 0;
        for (int t = 0; t <= 1300; ++t) {
          if (t) step(1);
          if (t && t % 250 == 0) {
            ++hold.sequence;
            assert(leases.execute(hold, port, sent, reason));
          }
          const int value = duty[axis-1];
          assert(value >= previous && value <= previous + 10 && value <= target);
          assert(motorControl.getSpeed(axis) == (percent > 0 ? value : -value));
          if (value == target && reached < 0) reached = t;
          previous = value;
        }
        std::printf("[%d,%d,%d,%d]\n", axis, percent, previous, reached);
        stop();
      };
      for (int percent : {80, 50, 100, 1, 10, -80, -100}) measure(1, percent);
      measure(2, 80);
      return 0;
    }
    // 시작 응답만 전달된 채 갱신이 사라지면 기존 속도와 만료 시각을 지킨다.
    start(1, true, 100);
    for (int t = 1; t < 750; ++t) {
      step(1);
      assert(duty[0] == 10u * (1 + t / 50));
    }
    step(1);
    assert(!duty[0] && !motorControl.hasPendingOutput());
    auto hold = start(1, true, 80);
    assert(duty[0] == 10);
    auto wrong = hold;
    wrong.sequence = 1;
    wrong.forward = false;
    assert(!leases.execute(wrong, port, sent, reason));
    step(49);
    assert(duty[0] == 10);
    step(1);
    assert(duty[0] == 20);
    step(130); // 중간 단계 몰아쓰기 금지
    assert(duty[0] == 30);
    gripWriteDelayMs = 30;
    step(50);
    gripWriteDelayMs = 0;
    assert(duty[0] == 40);
    ++hold.sequence;
    assert(leases.execute(hold, port, sent, reason));
    step(24);
    assert(duty[0] == 40);
    step(1);
    assert(duty[0] == 50);
    stop();
    ++hold.sequence;
    assert(!leases.execute(hold, port, sent, reason));
    hold = start(1, true, 100);
    step(25);
    assert(duty[0] == 10);
    step(25);
    assert(duty[0] == 20);
    ++hold.sequence;
    assert(leases.execute(hold, port, sent, reason));
    step(749);
    assert(duty[0] == 30);
    ++nowMs;
    timer.callback(nullptr);
    assert(!duty[0]);
    step(0);
    ++hold.sequence;
    assert(!leases.execute(hold, port, sent, reason) && !motorControl.hasPendingOutput());
    return 0;
  }
  if (named(mode, "manual-conflict")) {
    auto result = submit(action);
    assert(result.code == bounded::SubmitCode::Accepted);
    step(60);
    assert(duty[2] && !press() && !duty[2] && !duty[4]);
    assert(result.record->state == bounded::State::Cancelled && executor()->sequenceLocked());
    assert(!press() && !leases.anyActive());
    return 0;
  }
  // 수동 갱신 중 실제 드라이버의 다섯 축·양방향 출력을 검사한다.
  for (int motor = 1; motor <= 5; ++motor) {
    for (bool positive : {false, true}) {
      port.axis = gesture.motor = motor;
      port.positive = gesture.forward = positive;
      port.percent = gesture.percent = 100;
      shoulderAngleSensor.sampleAt = nowMs;
      assert(press());
      auto hold = gesture;
      hold.start = false;
      std::strcpy(hold.leaseId, leases.state(motor)->leaseId);
      for (int i = 1; i <= 27; ++i) {
        shoulderAngleSensor.sampleAt = nowMs;
        if (i % 10 == 0) {
          ++hold.sequence;
          assert(leases.execute(hold, port, sent, reason));
        }
        step(50);
        if (motor != 4) shoulderAngleController.update();
        if (motor == 4) {
          shoulderAngleSensor.sampleAt = nowMs;
          shoulderAngleSensor.angle = positive && i > 12 ? 221.f : 220.f;
          shoulderAngleController.update();
          shoulderAngleController.update(); // 같은 측정값을 두 번 세지 않는다.
        }
      }
      assert(duty[motor-1] == 255 && motorControl.getSpeed(motor) == (positive ? 255 : -255));
      const auto regs = motorControl.outputRegisters(motor);
      assert(regs.pwmRouted && regs.dutyRaw == 256 && regs.directionBits == (positive ? 1 : 2));
      leases.invalidate(motor, port);
      assert(motorControl.stop(motor));
      step(1);
      assert(!duty[motor-1] && !motorControl.hasPendingOutput());
      if (motor == 4) {
        shoulderAngleController.update();
        assert(eventLog.entries.back().code == "M4_MANUAL_FEEDBACK");
        assert(eventLog.entries.back().detail == (positive ?
               "peak=255 n=26 first=220.00 last=221.00" : "peak=-255 n=26 first=220.00 last=220.00"));
      }
      const auto stopped = motorControl.outputRegisters(motor);
      assert(stopped.pwmRouted && !stopped.dutyRaw && !stopped.directionBits);
    }
  }
  port.axis = 0;
  gesture.forward = false;
  gesture.motor = 5;
  assert(!beforeLegacyCommand(CommandType::JOINT_RUN));
  assert(press());
  assert(!manualOutputAllowed(4, false) && !manualOutputAllowed(5, true));
  step(50);
  assert(duty[4] == 10 && !pins[4] && pins[13]);
#if MOTIONBRAIN_MANUAL_ONLY
  assert(submit(action).code == bounded::SubmitCode::SafetyBlocked && !executor());
#else
  assert(submit(action).code == bounded::SubmitCode::Busy && !executor()->registry().count());
#endif
  auto renew = gesture;
  renew.start = false;
  renew.sequence = 1;
  std::strcpy(renew.leaseId, leases.state(5)->leaseId);
  step(650);
  assert(leases.execute(renew, port, sent, reason));
  step(749);
  assert(duty[4] && !leases.execute(renew, port, sent, reason));
  ++nowMs;
  timer.callback(nullptr);
  assert(!duty[4]);  // 메인 루프와 HTTP가 멈춰도 갱신 시각부터 750ms에서 차단
  const auto& cutoff = motorControl.outputLog();
  assert(cutoff.at(cutoff.count()-1)->atMs == nowMs);
  step(0);
  assert(!duty[4] && !motorControl.hasPendingOutput());
  leases.tick(port);
  assert(port.expiredAxes == std::vector<uint8_t>{5});
  ++renew.sequence;
  assert(!leases.execute(renew, port, sent, reason));
  port.shoulder = true;
  gesture.motor = 4;
  gesture.forward = RobotArm::SHOULDER_UP_IS_FORWARD;
  // 첫 샘플 이전 STOP, 독립 타이머 OFF 이후의 새 표본 모두 구동 표본에서 제외.
  for (bool timedOut : {false, true}) {
    shoulderAngleSensor.angle = 220.f;
    shoulderAngleSensor.sampleAt = nowMs;
    assert(press());
    step(50);
    assert(duty[3]);
    if (timedOut) {
      nowMs += 700;
      timer.callback(nullptr);
      assert(!duty[3] && motorControl.getSpeed(4));
    } else {
      leases.invalidate(4, port);
      assert(motorControl.hardStop(4));
    }
    shoulderAngleSensor.sampleAt = ++nowMs;
    const auto priorEvents = eventLog.entries.size();
    shoulderAngleController.update();
    assert(eventLog.entries.size() == priorEvents + 1);
    assert(eventLog.entries.back().code == "M4_MANUAL_FEEDBACK");
    assert(eventLog.entries.back().detail.find(" n=0") != std::string::npos);
    step(0);
    assert(!motorControl.hasPendingOutput());
  }
  assert((port.expiredAxes == std::vector<uint8_t>{5, 4}));
  for (bool ready : {false, true}) {
    shoulderAngleSensor.ready = true;
    shoulderAngleSensor.angle = 220.f;
    shoulderAngleSensor.sampleAt = nowMs;
    assert(press() && manualOutputAllowed(4, gesture.forward));
    shoulderAngleSensor.ready = ready;
    if (ready) shoulderAngleSensor.angle = ShoulderAngleController::SOFT_MAX_DEGREES;
    shoulderAngleController.update();
    step(50);
    assert(!duty[3] && !motorControl.hasPendingOutput());
  }
  shoulderAngleSensor.angle = 220.f;
  port.shoulder = false;
  gesture.motor = 5;
  gesture.forward = false;
  port.joint = false;
  assert(press());
  step(55);
  assert(duty[4]);
  leases.invalidate(5, port);
  assert(beforeLegacyCommand(CommandType::MOTOR_STOP) && motorControl.stop(5));
  step(1);
  assert(!duty[4] && !motorControl.hasPendingOutput());
  assert(press());
  step(60);
  assert(duty[4] && beforeLegacyCommand(CommandType::DISARM));
  assert(!duty[4] && !leases.anyActive());
  systemState.state = SystemState::IDLE;
  assert(!press());
  const auto& log = motorControl.outputLog();
  for (size_t i = 0; i < log.count(); ++i) assert(log.at(i)->actionOrdinal == 0);
  assert(beforeLegacyCommand(CommandType::ARM));
  systemState.state = SystemState::ARMED;
  auto result = submit(action);
#if MOTIONBRAIN_MANUAL_ONLY
  assert(result.code == bounded::SubmitCode::SafetyBlocked && !result.record);
#else
  assert(result.code == bounded::SubmitCode::Accepted && result.record->ordinal == 1);
  step(60);
  assert(stopTarget(*result.record) && !press() && !duty[4]);
  assert(beforeLegacyCommand(CommandType::DISARM));
  systemState.state = SystemState::IDLE;
  assert(beforeLegacyCommand(CommandType::ARM));
  systemState.state = SystemState::ARMED;
#endif
  assert(press());
  step(60);
  assert(duty[4]);
  safetyGate.allowed = false;
  step(1);
  assert(!duty[4] && !press());
  return 0;
}

static void rejectDepthVariants(const bounded::Request& request) {
  using namespace bounded;
  for (int i = 0; i < 9; ++i) {
    auto bad = request;
    if (i == 0) bad.targetDegrees = 210.375f;
    if (i == 1) bad.targetDegrees = 218.625f;
    if (i == 2) bad.targetDegrees = 216.0625f;
    if (i == 3) bad.targetDegrees = 219.f;
    if (i == 4) bad.percent = 76;
    if (i == 5) bad.durationMs = 1499;
    if (i == 6) bad.pwm = -153;
    if (i == 7) bad.motor = 3;
    if (i == 8) bad.kind = Kind::Pulse;
    assert(BoundedActions::submit(bad).code == SubmitCode::Invalid);
  }
  auto wrongSpeed = request;
  wrongSpeed.commandId[10] = '4';
  assert(BoundedActions::submit(wrongSpeed).code == SubmitCode::SafetyBlocked);
  assert(!BoundedActions::executor()->registry().count() && writes.size() == 5);
}

static void rejectGraspVariants(const bounded::Request& request) {
  using namespace bounded;
  for (int i = 0; i < 12; ++i) {
    auto bad = request;
    if (i < 4) bad.motor = 2 + i;
    if (i == 4) bad.pwm = -bad.pwm;
    if (i == 5) --bad.pwm;
    if (i == 6) --bad.durationMs;
    if (i == 7) bad.commandId[14] = '3';
    if (i == 8) bad.commandId[38] = 0;
    if (i == 9) bad.commandId[38] = 'G';
    if (i == 10) bad.percent = 75;
    if (i == 11) bad.targetDegrees = 1;
    assert(BoundedActions::submit(bad).code == SubmitCode::Invalid);
  }
  assert(!BoundedActions::executor()->registry().count() && writes.size() == 5);
}

// 실제 실행기·모터·M4 제어기. 센서 각도와 시각만 가상 입력이다.
static int sequenceV2(const char* mode) {
  using namespace bounded;
  const bool stream = named(mode, "stream-stop") || named(mode, "stream-cancel");
  if (stream) mode = named(mode, "stream-stop") ? "base-stop" : "cancel";
  const auto is = [mode](const char* name) { return named(mode, name); };
  if (is("base-gap")) baseWriteDelayMs = 24;
  if (is("grasp-ramp-delay")) gripWriteDelayMs = 24;
  nowMs = UINT32_MAX - 300;
  if (is("route-failure")) {
    GPIO.func_out_sel_cfg[18].inv_sel = true;
    assert(!motorControl.init() && writes.size() == 5);
    assert(motorControl.driverBlocked() && motorControl.firstDriverFault().motor == 1);
    for (const auto& w : writes) assert(!w.pwm);
    return 0;
  }
  assert(motorControl.init());
#if !MOTIONBRAIN_MANUAL_ONLY
  if (is("gripper-pins")) {
    GPIO.enable = 0xffffffff;
    GPIO.in = 0xfffdffff;
    GPIO.func_out_sel_cfg[16].val = GPIO.func_out_sel_cfg[17].val = 256;
    for (int i = 16; i <= 18; ++i) GPIO_PIN_MUX_REG[i] = (2 << MCU_SEL_S) | FUN_IE;
    LEDC.channel_group[0].channel[0].conf0.val = 4;
    LEDC.timer_group[0].timer[0].conf.val = 8 | (80000u << 5);
    const auto first = motorControl.gripperPins();
    assert(first.gpioEnable == 7 && first.inputEnable == 7 && first.inputHigh == 5);
    assert(!first.openDrain && first.channel == 4 && first.timer == (8 | (80000u << 5)));
    assert(first.route[0] == 256 && first.route[1] == 256 && first.route[2] == 71);
    for (auto m : first.mux) assert(m == 2);
    // 방향 래치와 PWM 경로가 바뀌지 않아도 다른 GPIO 설정 이상은 드러나야 한다.
    GPIO.enable &= ~(1u << 17);
    GPIO.func_out_sel_cfg[17].val = 0xf0000c22;
    GPIO.pin[16].pad_driver = true;
    GPIO_PIN_MUX_REG[18] = 1 << MCU_SEL_S;
    LEDC.channel_group[0].channel[0].conf0.val = 0x80000002;
    LEDC.timer_group[0].timer[2].conf.val = 0x80800008;
    const auto old = motorControl.outputRegisters(1);
    assert(old.pwmRouted && !old.directionBits && !old.dutyRaw);
    const auto changed = motorControl.gripperPins();
    assert(changed.gpioEnable == 5 && changed.inputEnable == 3 && changed.inputHigh == 1);
    assert(changed.openDrain == 1 && changed.mux[2] == 1 && changed.route[1] == 0xc22);
    assert(changed.channel == 2 && changed.timer == 0x800008);
    String json("{");
    appendGripperPins(json, motorControl);
    json += "\"speed\":0}";
    puts(json.c_str());
    assert(writes.size() == 5 && GPIO.enable == 0xfffdffff && GPIO.out == 0);
    return 0;
  }
#endif
  systemState.state = SystemState::IDLE;
  const bool stepCase = !std::strncmp(mode, "m4-reentry-", 11);
  const bool depthStep = !std::strncmp(mode, "m4-reentry-depth", 16);
  int eighths = 0;
  float gridStart = 0;
  const bool grid = std::sscanf(mode, "m4-reentry-grid-%d-%f", &eighths, &gridStart) == 2;
  const bool depthBlocked = is("m4-reentry-depth-close") || is("m4-reentry-depth-far") ||
                            is("m4-reentry-depth-reverse") || (grid && std::strstr(mode, "-blocked"));
  const bool miss = is("m4-reentry-miss") || (grid && std::strstr(mode, "-miss"));
  const int initialRaw = is("m4-reentry-depth-first") ? 2754 : is("m4-reentry-depth-next") ? 2745 :
                         is("m4-reentry-depth-far") ? 2764 : is("m4-reentry-depth-reverse") ? 2740 :
                         is("m4-reentry-depth-close") ? 2756 : depthStep ? 2761 :
                         is("m4-reentry-long") ? 2775 : is("m4-reentry-low") ? 2771 :
                         is("m4-reentry-too-close") ? 2768 : 2772;
  const auto angle = [](int raw) { return raw * (360.f / 4096.f) - 24.35f; };
  shoulderAngleSensor.angle = stepCase ? angle(initialRaw) : is("m4-reentry") ? 219.19f : 220.f;
  if (grid) shoulderAngleSensor.angle = gridStart;
  shoulderAngleSensor.sampleAt = nowMs;
  shoulderAngleController.init(&systemState, &robotArm, &motorControl, &safetyMonitor, &shoulderAngleSensor);
  BoundedActions::init();
  assert(BoundedActions::beforeLegacyCommand(CommandType::ARM));
  systemState.state = SystemState::ARMED;
  assert(!BoundedActions::beforeLegacyCommand(CommandType::MOTOR_RUN));
  assert(!BoundedActions::beforeLegacyCommand(CommandType::MOTOR_SET_DEFAULT_SPEED));
  assert(motorControl.getDefaultSpeed() == 255);
  const auto* executor = BoundedActions::executor();
  Request r;
  std::strcpy(r.bootId, BoundedActions::outputBootId());
  std::strcpy(r.commandId, "seq-v2-00000000000000000000000000000001");
  r.motor = 3;
  r.pwm = -178;
  r.durationMs = 1200;
#if MOTIONBRAIN_OPS_MANUAL
  if (is("ops")) return manualV2(r, mode);
#endif
#if MOTIONBRAIN_MANUAL_ONLY
  assert(!executor && !BoundedActions::enabled() && !BoundedActions::active());
  assert(std::strlen(r.bootId) == 32);
  assert(BoundedActions::submit(r).code == SubmitCode::SafetyBlocked);
  assert(!BoundedActions::beforeLegacyCommand(CommandType::SEQUENCE_RUN));
  assert(writes.size() == 5);
  if (is("identity")) {
    String status, outputs;
    BoundedActions::appendStatusJson(status);
    BoundedActions::appendOutputJson(outputs);
    puts(status.c_str());
    puts(outputs.c_str());
    return 0;
  }
  return manualV2(r, mode);
#endif
  for (int i = 0; i < 8; ++i) {
    auto bad = r;
    if (i == 0) bad.motor = 1; // 닫기
    if (i == 1) bad.motor = 4;
    if (i == 2) bad.pwm = 0;
    if (i == 3) bad.pwm = -256;
    if (i == 4) bad.durationMs = 999;
    if (i == 5) bad.durationMs = 1501;
    if (i == 6) bad.commandId[38] = 'g';
    if (i == 7) std::strcpy(bad.commandId, "seq-m3-00000000000000000000000000000001");
    assert(BoundedActions::submit(bad).code == SubmitCode::Invalid);
  }
  assert(writes.size() == 5);
  unsigned pulseMotor = 0, change = 0;
  if (std::sscanf(mode, "pulse-owner-%u-%u", &pulseMotor, &change) == 2) {
    r.motor = pulseMotor;
    r.pwm = pulseMotor == 1 || pulseMotor == 3 ? 15 : -15;
    const auto a = BoundedActions::submit(r);
    assert(a.code == SubmitCode::Accepted);
    if (change) {
      motorControl.update();
      assert(duty[pulseMotor-1] == 10);
      nowMs += 50;
      timer.callback(nullptr);
    }
    if (change == 4) {
      // 즉시 정지 뒤 원래 목표를 재설정해도 기존 원장과 타이머로 재시작할 수 없다.
      assert(motorControl.hardStop(r.motor));
      assert(motorControl.setSpeed(r.motor, r.pwm));
    }
    const auto before = writes.size();
    // 첫 구동 전 역전, 구동 중 과대·다른 축·감속 목표로 교체.
    if (change == 0) assert(motorControl.setSpeed(r.motor, -r.pwm));
    if (change == 1) assert(motorControl.setSpeed(r.motor, 2*r.pwm));
    if (change == 2) assert(motorControl.setSpeed(r.motor == 2 ? 3 : 2, r.pwm));
    if (change == 3) assert(motorControl.setSpeed(r.motor, r.pwm/2));
    if (change == 3) assert(!BoundedActions::stopTarget(*a.record));
    else motorControl.update();
    for (size_t i = before; i < writes.size(); ++i) assert(!writes[i].pwm);
    assert(a.record->state == State::Cancelled && a.record->reason == Reason::StateChanged);
    assert(a.record->outputOff && !motorControl.hasPendingOutput() && executor->sequenceLocked());
    assert(!BoundedActions::active() && writes.size() == before+5);
    for (auto output : duty) assert(!output);
    assert(BoundedActions::submit(r).code == SubmitCode::Duplicate);
    r.commandId[38] = '2';
    assert(BoundedActions::submit(r).code == SubmitCode::SafetyBlocked);
    assert(executor->registry().count() == 1 && writes.size() == before+5);
    return 0;
  }
  if (is("sequence-last-expiry")) {
    r.pwm = -255;
    r.durationMs = 1000;
    const auto a = BoundedActions::submit(r);
    assert(a.code == SubmitCode::Accepted);
    for (unsigned ms = 1; ms <= 850; ++ms) {
      ++nowMs;
      timer.callback(nullptr);
      BoundedActions::tick();
      motorControl.update();
    }
    assert(duty[2] == 170);
    nowMs += sequenceCutoff(r) - 850;
    timer.callback(nullptr);
    motorControl.update(); // 만료 뒤 지연된 램프가 먼저 실행되는 경우
    BoundedActions::tick();
    assert(!motorControl.driverBlocked() && a.record->state == State::Completed);
    assert(a.record->outputOff && !executor->sequenceLocked() && !duty[2]);
    return 0;
  }
  if (is("sequence-first-expiry") || is("sequence-stop-race")) {
    const auto result = BoundedActions::submit(r);
    assert(result.code == SubmitCode::Accepted);
    if (is("sequence-first-expiry")) {
      nowMs += 151;
      timer.callback(nullptr);
      motorControl.update();
      assert(!pins[23] && !pins[25] && !duty[2]);
      nowMs += 3;
      BoundedActions::tick();
      assert(!motorControl.driverBlocked() && result.record->state == State::Cancelled);
    } else {
      motorControl.update();
      assert(duty[2] == 10);
      nowMs += 5;
      stuckDuty = true;
      teleopAdapter.held = true;
      const size_t count = writes.size();
      BoundedActions::tick();
      assert(result.record->state == State::OutcomeUnknown && !result.record->outputOff);
      assert(motorControl.driverBlocked() && writes.size() == count + 5);
    }
    return 0;
  }
  if (is("sequence-readback")) {
    const auto result = BoundedActions::submit(r);
    assert(result.code == SubmitCode::Accepted);
    motorControl.update();
    assert(duty[2] == 10);
    nowMs += 5;
    duty[2] = 0;
    BoundedActions::tick();
    assert(motorControl.driverBlocked() && motorControl.firstDriverFault().driver == 2);
    assert(result.record->state == State::Cancelled && result.record->outputOff);
    assert(!motorControl.hasPendingOutput() && executor->sequenceLocked());
    return 0;
  }
  if (is("off-route") || is("off-stuck") || is("off-settling") || is("running-route")) {
    const auto a = BoundedActions::submit(r);
    assert(a.code == SubmitCode::Accepted);
    const unsigned cutoff = sequenceCutoff(r);
    for (unsigned ms = 1; ms < cutoff; ++ms) {
      ++nowMs;
      timer.callback(nullptr);
      BoundedActions::tick();
      motorControl.update();
    }
    assert(duty[2] && !motorControl.driverBlocked());
    if (is("off-route") || is("running-route")) GPIO.func_out_sel_cfg[26].inv_sel = true;
    stuckDuty = is("off-stuck");
    staleDuty = is("off-settling");
    if (!is("running-route")) {
      ++nowMs;
      timer.callback(nullptr);
    }
    BoundedActions::tick();
    if (staleDuty) {
      assert(!motorControl.driverBlocked() && a.record->state == State::Completed && a.record->outputOff);
      return 0;
    }
    assert(motorControl.driverBlocked() && systemState.state == SystemState::FAULT);
    assert(a.record->state == State::OutcomeUnknown && !a.record->outputOff);
    assert(a.record->reason == Reason::OutputUnconfirmed);
    const auto at = a.record->endedAtMs;
    const auto count = writes.size();
    for (int i = 0; i < 100; ++i) {
      ++nowMs;
      timer.callback(nullptr);
      BoundedActions::tick();
      motorControl.update();
    }
    assert(BoundedActions::submit(r).code == SubmitCode::Duplicate);
    assert(BoundedActions::beforeLegacyCommand(CommandType::STOP));
    assert(writes.size() == count && a.record->endedAtMs == at && !a.record->outputOff);
    return 0;
  }
  if (is("manual") || is("manual-conflict") || is("manual-grip") || is("manual-grip-stop") ||
      !std::strncmp(mode, "driver-", 7))
    return manualV2(r, mode);
  const bool m4 = !std::strncmp(mode, "m4-", 3);
  const bool grasp = !std::strncmp(mode, "grasp-", 6);
  const bool ramp = !std::strncmp(mode, "grasp-ramp", 10);
  const Record* first = nullptr;
  const bool partialOpen = is("grasp-partial-open");
  const bool reserve = is("reserve-release") || is("reserve-partial") || is("reserve-interrupted");
  const unsigned rounds = (is("chain") || reserve) ? 32 : is("m4-return") ? 2 :
                          (is("grasp-cycle") || is("grasp-ramp-cycle")) ? 7 : partialOpen ? 6 : 1;
  for (unsigned i = 0; i < rounds; ++i) {
    if (m4) {
      r.kind = Kind::Shoulder;
      r.motor = 4;
      r.targetDegrees = stepCase || is("m4-reentry") ? 218.5f : (i ? 220.f : 216.f);
      r.percent = 60;
      r.pwm = 0;
      r.durationMs = is("m4-timeout") ? 1000 : 1500;
      if (is("m4-full")) {
        r.targetDegrees = 236.f;
        r.percent = 100;
      }
      if (is("m4-general-angle")) {
        shoulderAngleSensor.angle = 212.f;
        r.targetDegrees = 217.5f;  // 구형 실험과 같은 숫자여도 일반 상승 허용
      }
      if (is("m4-reentry-target")) r.targetDegrees = 218.625f;
      if (depthStep) r.targetDegrees = 217.5f;
      if (is("m4-reentry-depth-first")) r.targetDegrees = 216.875f;
      if (is("m4-reentry-depth-next")) r.targetDegrees = 216.125f;
      if (is("m4-reentry-speed")) r.percent = 76;
      if (is("m4-reentry-duration")) r.durationMs = 1400;
      std::snprintf(r.commandId, sizeof(r.commandId), "auto-m4-255-%032x", i);
      if (depthStep) std::snprintf(r.commandId, sizeof(r.commandId), "auto-m4-255-d3e970a1%024x", i);
      if (grid) {
        r.targetDegrees = eighths / 8.f;
        std::snprintf(r.commandId, sizeof(r.commandId), "auto-m4-255-d3e970a1%024x", i);
        rejectDepthVariants(r);
      }
    } else {
      std::snprintf(r.commandId, sizeof(r.commandId), "seq-v2-%032x", i);
      const uint8_t motors[] = {3,3,2,2,5,5,1};
      r.motor = motors[i%7];
      r.pwm = i%7 == 6 ? 153 : i%2 ? 255 : -178;
      r.durationMs = i%2 ? 1000 : 1500;
      if (!std::strncmp(mode, "base-", 5)) {
        r.motor = 5;
        r.pwm = is("base-left") ? 204 : -204;
        r.durationMs = is("base-extended") ? 1500 : 1420;
      }
      if (is("close-full") || is("open-full") || is("pulse-low")) {
        r.motor = 1;
        r.pwm = is("close-full") ? -255 : is("open-full") ? 255 : 1;
        if (r.pwm < 0) std::snprintf(r.commandId, sizeof(r.commandId), "seq-v2-c105e0ff%024x", i);
      }
      if (grasp && (i == 0 || i == 6)) {
        std::snprintf(r.commandId, sizeof(r.commandId), "seq-v2-c105e001%024x", i);
        if (ramp && !i) r.commandId[14] = '2';
        r.motor = 1;
        r.pwm = -153;
        r.durationMs = 1500;
        if (!i) rejectGraspVariants(r);
      }
      if (grasp && i >= 2 && i <= 5) {
        r.motor = 1;
        r.pwm = i == 3 ? 178 : 153;
        r.durationMs = i == 4 ? 1000 : 1500;
      }
    }
    if (reserve && i == 29) {
      std::snprintf(r.commandId, sizeof(r.commandId), "seq-v2-c105e0ff%024x", i);
      r.motor = 1; r.pwm = -153; r.durationMs = 1500;
    }
    if (is("reserve-partial") && i == 30) {
      r.motor = 1; r.pwm = 153; r.durationMs = 1000;
    }
    if (reserve && i == 31) {
      const size_t written = writes.size();
      // 마지막 한 칸은 온전한 열기만 사용할 수 있다. 거부는 원장에 새 항목을 만들지 않는다.
      r.motor = 1; r.pwm = 153; r.durationMs = 1500;
      for (unsigned axis : {1, 2, 3, 4, 5}) {
        auto blocked = r;
        blocked.motor = axis;
        if (axis == 1) blocked.pwm = 178;
        if (axis == 4) {
          std::snprintf(blocked.commandId, sizeof(blocked.commandId), "auto-m4-255-%032x", i);
          blocked.kind = Kind::Shoulder; blocked.percent = 60;
          blocked.targetDegrees = 216.f; blocked.pwm = 0;
        }
        assert(BoundedActions::submit(blocked).code == SubmitCode::SafetyBlocked);
      }
      auto shortOpen = r;
      shortOpen.durationMs = 1000;
      assert(BoundedActions::submit(shortOpen).code == SubmitCode::SafetyBlocked);
      assert(BoundedActions::submit(first->request).code == SubmitCode::Duplicate);
      assert(executor->registry().count() == 31 && writes.size() == written);
    }
    if (is("chain") && i == 31) {
      auto close = r;
      std::snprintf(close.commandId, sizeof(close.commandId), "seq-v2-c105e001%024x", i);
      close.motor = 1;
      close.pwm = -153;
      close.durationMs = 1500;
      assert(BoundedActions::submit(close).code == SubmitCode::SafetyBlocked);
      close.commandId[14] = '2';
      assert(BoundedActions::submit(close).code == SubmitCode::SafetyBlocked);
      assert(executor->registry().count() == 31);
    }
    const auto begin = nowMs;
    const auto a = BoundedActions::submit(r);
    assert(a.code == SubmitCode::Accepted && a.record->ordinal == i+1);
    assert(executor->graspRampActive(i+1) == (ramp && !i));
    assert(!executor->graspRampActive(i+2));
    if (r.kind == Kind::Pulse) {
      const auto cutoff = sequenceCutoff(r);
      const auto ordinal = a.record->ordinal;
      const int sign = r.pwm > 0 ? 1 : -1;
      assert(executor->pulseOutputAllowed(ordinal, begin, cutoff, r.motor, r.pwm));
      assert(executor->pulseOutputAllowed(ordinal, begin, cutoff, r.motor, sign));
      assert(!executor->pulseOutputAllowed(ordinal, begin, cutoff, r.motor, 0));
      assert(!executor->pulseOutputAllowed(ordinal, begin, cutoff, r.motor, -r.pwm));
      assert(!executor->pulseOutputAllowed(ordinal, begin, cutoff, r.motor, r.pwm+sign));
      assert(!executor->pulseOutputAllowed(ordinal, begin, cutoff, r.motor == 1 ? 2 : 1, r.pwm));
      assert(!executor->pulseOutputAllowed(ordinal+1, begin, cutoff, r.motor, r.pwm));
      assert(!executor->pulseOutputAllowed(ordinal, begin+1, cutoff, r.motor, r.pwm));
      assert(!executor->pulseOutputAllowed(ordinal, begin, cutoff+1, r.motor, r.pwm));
    }
    if (!first) first = a.record;
    else assert(!BoundedActions::stopTarget(*first) && !BoundedActions::cancelTarget(*first));
    assert(BoundedActions::submit(r).code == SubmitCode::Duplicate);
    auto other = r;
    other.durationMs = 1100;
    assert(BoundedActions::submit(other).code == SubmitCode::Conflict);
    std::strcpy(other.commandId, "seq-v2-ffffffffffffffffffffffffffffffff");
    other.motor = 3; other.pwm = 178; other.kind = Kind::Pulse; other.targetDegrees = 0; other.percent = 0;
    assert(BoundedActions::submit(other).code == ((is("m4-reentry-too-close") || depthBlocked)
           ? SubmitCode::SafetyBlocked : SubmitCode::Busy));
    const bool planned = (is("chain") && i%2 == 0) || is("m4-stop") || is("base-stop") ||
                         is("grasp-stop") || is("grasp-ramp-stop") || (grasp && i == 2) ||
                         is("m4-reentry") || (stepCase && !is("m4-reentry-arrive") && !miss);
    bool applied = false;
    for (unsigned ms = 1; ms <= r.durationMs + 1 && a.record->state == State::Running; ++ms) {
      nowMs = begin + ms;
      // 타이머와 제어 루프가 함께 지연돼도 실제 쓰기 시각을 보존한다.
      const unsigned delay = is("base-late") ? 4 : is("base-limit") ? 3 : is("base-jitter") ? 1 : 0;
      if (ms >= 1317 && ms < 1317 + delay) continue;
      timer.callback(nullptr);
      // 첫 제어 루프가 32 ms 뒤 새 AS5600 표본을 읽는 상황. 기동 전에 한 단계
      // 내려간 경우와 이미 정지 창에 들어온 경우를 구분한다.
      if (stepCase && ms < 32) continue;
      if (m4) {
        shoulderAngleSensor.sampleAt = nowMs;
        if (grid && ms == 32)
          shoulderAngleSensor.angle = gridStart - 360.f / 4096.f;
        else if (stepCase && ms == 32)
          shoulderAngleSensor.angle = angle(is("m4-reentry-threshold") ? 2767 :
                                             is("m4-reentry-depth-threshold") ? 2755 : initialRaw - 1);
        if (is("m4-reentry-arrive") && ms == 232) shoulderAngleSensor.angle = angle(2767);
        if (ms == 600 && !i) {
          assert(BoundedActions::submit(r).code == SubmitCode::Duplicate);
          assert(BoundedActions::submit(other).code == SubmitCode::Busy);
        }
        if (ms == 500 && i) shoulderAngleSensor.angle = 220.f;
        if (is("m4-full") || is("m4-general-angle")) {
          if (ms == 600) shoulderAngleSensor.angle += 1.f;
        } else {
          if (ms == 700 && !i && !stepCase && !is("m4-miss")) shoulderAngleSensor.angle = 216.f;
          if (!i && ms >= 650) assert(!duty[3]);
        }
      }
      if (is("stall") && ms < 151) continue;
      if ((is("m4-full") || is("m4-general-angle")) && ms == 1390)
        assert(BoundedActions::stopTarget(*a.record));
      if (ms == (stepCase ? 502u : is("m4-reentry") ? 400u : 250u)) {
        if (stream) applied = stream_test::run(*a.record, planned);
        else if (is("cancel") || is("grasp-cancel") || is("grasp-ramp-cancel") ||
            (is("reserve-interrupted") && i == 31))
          assert(BoundedActions::cancelTarget(*a.record));
        if (is("m4-fault")) shoulderAngleSensor.ready = false;
        if (is("pending")) {
          Command stop;
          assert(commandBus.enqueue(stop));
        }
        if (!stream && (planned || is("pending") || is("m4-fault"))) applied = BoundedActions::stopTarget(*a.record);
      }
      if (is("race") && ms == sequenceCutoff(r)) applied = BoundedActions::stopTarget(*a.record);
      BoundedActions::tick();
      shoulderAngleController.update();
      if (is("base-gap") && ms >= 200 && ms < 300) continue;
      if (partialOpen && i == 5 && ms != 50) continue;
      if (!is("no-drive") && !is("grasp-no-drive")) motorControl.update();
      ms = nowMs - begin;
    }
    assert(a.record->outputOff && a.record->state != State::Running);
    assert(!executor->graspRampActive(a.record->ordinal));
    assert(!executor->pulseOutputAllowed(a.record->ordinal, begin, sequenceCutoff(r), r.motor, r.pwm));
    for (auto output : duty) assert(output == 0);
    assert(!BoundedActions::stopTarget(*a.record) && !BoundedActions::cancelTarget(*a.record));
    assert(executor->find(first->request.bootId, first->request.commandId).record == first);
    assert(BoundedActions::submit(first->request).code == SubmitCode::Duplicate);
    assert(applied == (planned && (!stepCase || a.record->state == State::Completed)));
    if (is("close-full")) {
      auto repeat = r;
      repeat.commandId[38] = 'f';
      assert(BoundedActions::submit(repeat).code == SubmitCode::SafetyBlocked);
    }
    if (grasp && (i != 5 || partialOpen)) {
      // 다른 관절, 계획 정지된 열기, 출력·시간이 다른 열기는 해제 근거가 아니다.
      // 지정된 정상 타이머 열기(i == 5)에서 실제 +153에 도달해야 다음 닫기가 허용된다.
      auto again = first->request;
      again.commandId[38] = 'f';
      const size_t written = writes.size();
      assert(BoundedActions::submit(again).code == SubmitCode::SafetyBlocked);
      again.commandId[14] = ramp ? '1' : '2';
      assert(BoundedActions::submit(again).code == SubmitCode::SafetyBlocked);
      assert(executor->registry().count() == i+1 && writes.size() == written);
    }
    if (executor->sequenceLocked()) {
      assert(BoundedActions::submit(other).code == SubmitCode::SafetyBlocked);
      systemState.state = SystemState::IDLE;
      assert(!BoundedActions::beforeLegacyCommand(CommandType::ARM));
      assert(BoundedActions::beforeLegacyCommand(CommandType::STOP));
    }
    if (rounds == 32 && i == 31) {
      if (is("reserve-interrupted")) {
        assert(executor->sequenceLocked() && executor->releasePending());
        assert(BoundedActions::submit(r).code == SubmitCode::Duplicate);
      } else {
        assert(BoundedActions::submit(other).code == SubmitCode::RegistryFull);
      }
    }
    if (grasp || !i || i == rounds-1 || (reserve && i >= 29)) {
      String status, result, log;
      BoundedActions::appendStatusJson(status);
      BoundedActions::appendRecordJson(result, *a.record, &applied);
      BoundedActions::appendOutputJson(log);
      std::printf("[%s,%s,%s]\n", status.c_str(), result.c_str(), log.c_str());
    }
  }
  return 0;
}
