// 실제 출력 시각과 같은 결과를 내는 가상 일정 하나다. 내부 지연의 실측값은 아니다.
static void wristTraceCase(const char* scenario) {
  const auto is = [scenario](const char* s) { return !strcmp(scenario, s); };
  const bool preempt = is("preempt") || is("preempt-driver");
  nowMs = 1000;
  auto r = request("trace-test");
  r.motor = 2; r.pwm = -119; r.durationMs = 550;
  const auto a = BoundedActions::submit(r);
  assert(a.code == bounded::SubmitCode::Accepted);
#if MOTIONBRAIN_WRIST_STAGE_TRACE
  char buf[8192];
  systemState.state = SystemState::IDLE;
  assert(!wrist_trace::snapshot(r.bootId, r.commandId, buf, sizeof(buf)));
  systemState.state = SystemState::ARMED;
#endif
  // 가정한 첫 37ms 중 HTTP 응답에 20.25ms, 나머지는 입력과 센서 처리에 배분한다.
  nowMs = 1020;
#if MOTIONBRAIN_WRIST_STAGE_TRACE
  fractionUs = 250;
#endif
  WRIST_STAGE(Input);
#if MOTIONBRAIN_WRIST_STAGE_TRACE
  fractionUs = 0;
#endif
  nowMs = 1024;
  WRIST_STAGE(Safety);
  nowMs = 1027;
  BoundedActions::tick();
  WRIST_STAGE(Sensor);
  const unsigned decisions[] = {37,127,198,248,298,367,418,470,526};
  for (unsigned t : decisions) {
    if (preempt && t > 390) break;
    nowMs = 1000 + t;
    BoundedActions::tick();
    WRIST_STAGE(Motor);
    pwmDelay = t == 248 ? 1 : 0;
    motorControl.update();
    pwmDelay = 0;
    WRIST_STAGE(Http);
  }
  assert(duties[1] == (preempt ? 60 : 90));
  nowMs = preempt ? 1390 : (is("emergency") ? 1549 : 1550);
  if (preempt) {
    // 390ms에 서비스 잠금을 놓은 직후 주 루프만 선점된다.
    pauseAfterService = is("preempt") ? 1 : 2;
  } else if (is("emergency")) {
    motorControl.emergencyStop();  // 안전 감시기가 일반 tick보다 먼저 정지하는 경로
    safetyGate.allowed = false;
  } else if (is("bench")) {
    mutexDelay = 1;
    timer.callback(nullptr);
    assert(!duties[1] && nowMs == 1551);
    nowMs = 1553; WRIST_STAGE(Input);
    nowMs = 1554; WRIST_STAGE(Safety);
    wristOffDelay = 1;
  } else if (is("driver")) {
    // 콜백과 일반 확인이 모두 늦어져 다음 단계의 쓰기 경로에서 만료를 먼저 처리한다.
    nowMs = 1576;
    motorControl.update();
    assert(!duties[1]);
  } else if (is("overflow")) {
#if MOTIONBRAIN_WRIST_STAGE_TRACE
    epochUs += uint64_t(1) << 32;
#endif
  } else assert(is("service") || is("replace"));
  BoundedActions::tick();
  assert(!BoundedActions::active() && a.record->outputOff && !motorControl.hasPendingOutput());
  assert(BoundedActions::submit(r).code == bounded::SubmitCode::Duplicate);
  const unsigned stopped = writes;
  timer.callback(nullptr);
  motorControl.update();
  assert(stopped == writes);
  if (is("replace")) {
    auto next = r;
    strcpy(next.commandId, "trace-next");
    const auto other = BoundedActions::submit(next);
    assert(other.code == bounded::SubmitCode::Accepted && other.record->ordinal == 2);
    assert(BoundedActions::cancelTarget(*other.record));
#if MOTIONBRAIN_WRIST_STAGE_TRACE
    systemState.state = SystemState::IDLE;
    assert(!wrist_trace::snapshot(r.bootId, r.commandId, buf, sizeof(buf)));
    systemState.state = SystemState::ARMED;
#endif
    dump(*other.record);
  } else dump(*a.record);
}
