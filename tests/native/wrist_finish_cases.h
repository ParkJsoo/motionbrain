// 동일한 메인 루프 일정과 실제 서비스·드라이버에 가상 시계를 공급한다.
static void finishCheckpoint() {
#if MOTIONBRAIN_WRIST_FINISH_PROBE
  BoundedActions::finishWristIfDue();
#endif
}

static void wristFinishCase(const char* scenario) {
  const auto is = [scenario](const char* s) { return !strcmp(scenario, s); };
  const bool phase = !strncmp(scenario, "phase-", 6);
  const bool slot = !strncmp(scenario, "slot-", 5);
  const uint32_t start = is("wrap") ? UINT32_MAX - 200 : 1000;
  nowMs = start;
  auto r = request("wrist-finish");
  r.motor = 2;
  r.pwm = -119;
  r.durationMs = 550;
#if MOTIONBRAIN_WRIST_FINISH_PROBE
  for (unsigned i = 0; i < 3; ++i) {
    auto invalid = r;
    if (i == 0) invalid.motor = 3;
    if (i == 1) invalid.pwm = 119;
    if (i == 2) invalid.durationMs = 551;
    assert(BoundedActions::submit(invalid).code == bounded::SubmitCode::SafetyBlocked);
  }
#endif
  const auto a = BoundedActions::submit(r);
  assert(a.code == bounded::SubmitCode::Accepted && a.record->ordinal == 1);
  // 마지막 구간의 일반 tick 사이에 통신 전 확인 지점 3개를 가정한다.
  const unsigned next = phase ? 550 + atoi(scenario + 6) : 554;
  const unsigned check = slot ? 550 + atoi(scenario + 5) : 550;
  assert(next <= 557 && check <= 554);
  for (unsigned t = 1; t <= next; ++t) {
    nowMs = start + t;
    if (!is("late-cut") || t < 550 || t >= 552) timer.callback(nullptr);
    for (unsigned write : benchWristWrites) {
      if (t != write || (is("stall") && t > 395)) continue;
      BoundedActions::tick();
      motorControl.update();
    }
    if (phase && t == next - 8) BoundedActions::tick();
    if (t == 549 && is("cancel")) assert(BoundedActions::cancelTarget(*a.record));
    if (t == 550) {
      if (is("pending")) {
        Command stop;
        stop.type = CommandType::STOP;
        assert(commandBus.enqueue(stop));
      }
      if (is("deadman")) teleopAdapter.held = true;
      if (is("manual")) teleopAdapter.active = true;
      if (is("fault")) safetyGate.allowed = false;
      if (is("unknown")) shoulderAngleController.active = true;
      if (is("slow-stop")) offDelay = 1;
    }
    if (phase) {
      if (t > next - 8 && t <= next - 5) finishCheckpoint();
    } else if (is("stall") || t == 549 ||
               (t == check && !is("blocked") && !is("late-cut") && !is("regular-fault"))) {
      finishCheckpoint();
    }
    if (t == 550 && is("regular-fault")) {
      safetyGate.allowed = false;
      BoundedActions::tick();
    }
    if (t == 550 && is("pending")) {
      Command stop;
      assert(commandBus.dequeue(stop) && BoundedActions::beforeLegacyCommand(stop.type));
    }
    if (t == 550 && is("stop-after-check")) {
      // 통신 처리 중 STOP이 처음 판독됐다고 가정한다. 수신기 자체를 모의하지 않는다.
      assert(BoundedActions::beforeLegacyCommand(CommandType::STOP));
      motorControl.emergencyStop();
    }
    if (t == next && a.record->state == bounded::State::Running) BoundedActions::tick();
    if (t >= 550 && !is("late-cut")) assert(!duties[1]);
    // 5축 쓰기에 걸린 가상 시간도 유지한다. 다음 반복에서 시계를 되돌리지 않는다.
    if (a.record->state != bounded::State::Running) break;
  }
  assert(!motorControl.hasPendingOutput());
  for (auto duty : duties) assert(duty == 0);
  if (is("unknown")) {
    assert(BoundedActions::active() && !a.record->outputOff);
    assert(a.record->state == bounded::State::OutcomeUnknown);
    shoulderAngleController.active = false;
    ++nowMs;
    BoundedActions::tick();
    assert(BoundedActions::active() && a.record->outputOff);
    assert(a.record->state == bounded::State::OutcomeUnknown);
  } else {
    assert(!BoundedActions::active() && a.record->outputOff);
  }
  const unsigned stopped = writes;
  assert(BoundedActions::submit(r).code == bounded::SubmitCode::Duplicate);
  nowMs += 600;
  timer.callback(nullptr);
  finishCheckpoint();
  BoundedActions::tick();
  motorControl.update();
  assert(writes == stopped && !motorControl.hasPendingOutput());
  dump(*a.record);
}
