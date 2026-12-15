// Native replay with fake peripheral clocks. No MCU or serial connection.
static void m3WindowCase(const char* scenario) {
  const auto is = [scenario](const char* name) { return !strcmp(scenario, name); };
  const uint32_t start = is("wrap") ? UINT32_MAX - 200 : 1000;
  nowMs = start;
  auto r = request("m3-window-0123456789abcdef0123456789abcdef");
  r.motor = 3;
  r.pwm = 95;
  r.durationMs = 550;
  auto approach = r;
  strcpy(approach.commandId, "m3-approach-");
  strcat(approach.commandId, r.bootId);
#if MOTIONBRAIN_M3_APPROACH
  assert(BoundedActions::submit(r).code == bounded::SubmitCode::Invalid);
  r = approach;
  auto wrongBoot = r;
  wrongBoot.commandId[12] = r.bootId[0] == '0' ? '1' : '0';
  assert(BoundedActions::submit(wrongBoot).code == bounded::SubmitCode::Invalid);
  if (is("used")) {
    motorControl.hardStopAll();
    const unsigned before = writes;
    assert(BoundedActions::submit(r).code == bounded::SubmitCode::Busy);
    assert(writes == before && !BoundedActions::active());
    return;
  }
#else
  assert(BoundedActions::submit(approach).code == bounded::SubmitCode::Invalid);
#endif
#if MOTIONBRAIN_M3_STOP_WINDOW || MOTIONBRAIN_M3_APPROACH
  for (int i = 0; i < 5; i++) {
    auto bad = r;
    if (i == 0) bad.motor = 2;
    if (i == 1) bad.pwm = -95;
    if (i == 2) bad.durationMs++;
    if (i == 3) strcpy(bad.commandId, "ordinary");
    if (i == 4) bad.commandId[10] = 'Z';
    assert(BoundedActions::submit(bad).code == bounded::SubmitCode::Invalid);
  }
  assert(writes == 5 && !BoundedActions::active());
#else
  strcpy(r.commandId, "ordinary");
#endif
  const auto a = BoundedActions::submit(r);
  assert(a.code == bounded::SubmitCode::Accepted);
  const unsigned steps[] = {21,103,154,204,256,322,373,423,474,530};
  for (auto step : steps) {
    if (is("stall") && step > 373) break;
    nowMs = start + step;
    timer.callback(nullptr);
    BoundedActions::tick();
    if (!is("short-ramp") || step != 530) motorControl.update();
  }
#if MOTIONBRAIN_M3_STOP_WINDOW || MOTIONBRAIN_M3_APPROACH
  const unsigned cutoff = 540;
#else
  const unsigned cutoff = 550;
#endif
  if (is("cancel")) {
    nowMs = start + cutoff - 1;
    assert(BoundedActions::cancelTarget(*a.record));
  } else if (!strncmp(scenario, "edge-", 5)) {
    nowMs = start + cutoff;
    if (is("edge-fault")) safetyGate.allowed = false;
    if (is("edge-manual")) teleopAdapter.active = true;
    if (is("edge-stop") || is("edge-light") || is("edge-late-stop")) {
      Command command;
      command.type = is("edge-light") ? CommandType::LIGHT_ON : CommandType::STOP;
      assert(commandBus.enqueue(command));
    }
    if (is("edge-cost")) m3PostStopDelay = 1;
    if (is("edge-late-stop")) {
      timer.callback(nullptr);
      ++nowMs;
    }
    // HTTP 취소 확인 중에도 이미 도달한 기한과 기존 개입이 우선한다.
    assert(!BoundedActions::cancelTarget(*a.record));
    const auto stopped = writes;
    timer.callback(nullptr);
    motorControl.update();
    assert(writes == stopped && !duties[2]);
  } else if (is("service") || is("service-late") || is("service-manual")) {
    // 차단 경계에서는 타이머 콜백보다 제어 루프의 기한 검사가 먼저 실행된다.
    nowMs = start + cutoff - 1;
    BoundedActions::tick();
    assert(BoundedActions::active() && duties[2] == 95);
    nowMs = start + cutoff;
    if (is("service-manual")) teleopAdapter.active = true;
    m3PostStopDelay = is("service") ? 10 : 11;
    BoundedActions::tick();
    assert(!BoundedActions::active() && !duties[2]);
    const auto stopped = writes;
    timer.callback(nullptr);
    motorControl.update();
    assert(writes == stopped && !duties[2]);
  } else {
    if (is("pending")) {
      Command stop;
      stop.type = CommandType::STOP;
      assert(commandBus.enqueue(stop));
    }
    if (is("deadman")) teleopAdapter.held = true;
    if (is("manual")) teleopAdapter.active = true;
    if (is("fault")) safetyGate.allowed = false;
    if (is("unknown")) shoulderAngleController.active = true;
    nowMs = start + (is("stall") ? 523 : cutoff + (is("late") ? 11 : 1));
    timer.callback(nullptr);
    assert(!duties[2]);
    motorControl.update();
    assert(!duties[2]);
    if (is("blocked")) nowMs = start + 552;
    if (!strncmp(scenario,"cost-",5)) m3PostStopDelay = atoi(scenario + 5);
    else m3PostStopDelay = 1;
    BoundedActions::tick();
  }
  if (is("short-ramp")) {
    assert(BoundedActions::active() && a.record->outputOff);
    assert(a.record->state == bounded::State::OutcomeUnknown);
  } else if (is("unknown")) {
    assert(BoundedActions::active() && !a.record->outputOff);
    shoulderAngleController.active = false;
    BoundedActions::tick();
    assert(BoundedActions::active());
  } else {
    assert(!BoundedActions::active() && a.record->outputOff);
  }
  const auto saved = writes;
  assert(BoundedActions::submit(r).code == bounded::SubmitCode::Duplicate);
  auto conflict = r;
  conflict.pwm = -95;
  assert(BoundedActions::submit(conflict).code == bounded::SubmitCode::Conflict);
#if MOTIONBRAIN_M3_STOP_WINDOW
  r.commandId[10] = 'f';
  assert(BoundedActions::submit(r).code == bounded::SubmitCode::SafetyBlocked);
#endif
  assert(writes == saved);
  dump(*a.record);
}
