// Drive the same service from the host integration test, one virtual timestamp
// at a time. No serial device, sockets or wall-clock timers are involved.
static void sequenceFeedback() {
  using namespace bounded;
  const Record* last = nullptr;
  unsigned at;
  char op, id[129];
  while (scanf("%u %c %128s", &at, &op, id) == 3) {
    assert(nowMs <= at && at <= 10000);
    while (nowMs < at) {
      ++nowMs;
      timer.callback(nullptr);
      BoundedActions::tick();
      motorControl.update();
    }
    bool applied = false;
    if (op == 'S') {
      auto r = request(id);
      r.motor = 3;
      r.pwm = 95;
      r.durationMs = 550;
      const auto result = BoundedActions::submit(r);
      assert(result.code == SubmitCode::Accepted);
      last = result.record;
    } else if (op == 'C') {
      assert(last && !strcmp(id, last->request.commandId));
      applied = BoundedActions::cancelTarget(*last);
    } else {
      assert(op == 'R');
    }
    String status, record, log;
    BoundedActions::appendStatusJson(status);
    if (last) BoundedActions::appendRecordJson(record, *last, op == 'C' ? &applied : nullptr);
    BoundedActions::appendOutputJson(log);
    printf("[%s,%s,%s]\n", status.c_str(), last ? record.c_str() : "null", log.c_str());
    fflush(stdout);
  }
}

// Actual service, registry, driver, and timer. Only the clock and peripherals are fake.
static void sequenceCase(const char* scenario) {
  if (!strcmp(scenario, "feedback")) return sequenceFeedback();
  using namespace bounded;
  const bool setup = !strncmp(scenario, "wrist-", 6);
  if (setup) scenario += 6;
  const auto is = [scenario](const char* name) { return !strcmp(scenario, name); };
  nowMs = (is("wrap") || is("before-io-wrap")) ? UINT32_MAX - 200 : 1000;
  if (!strncmp(scenario, "cal-", 4)) {
    if (is("cal-wrap")) nowMs = UINT32_MAX - 100;
    const auto start = nowMs;
    auto cal = request("cal-m4-sample");
    cal.kind = Kind::Shoulder;
    cal.motor = 4;
    cal.percent = 75;
    cal.targetDegrees = 45;
    cal.pwm = 0;
    assert(BoundedActions::submit(cal).code == SubmitCode::Invalid);
    cal.durationMs = 2000;
    if (is("cal-ordinary")) strcpy(cal.commandId, "ordinary");
    const auto a = BoundedActions::submit(cal);
    assert(a.code == SubmitCode::Accepted);
    for (unsigned ms = 1; ms < 1850; ++ms) {
      nowMs = start + ms;
      BoundedActions::tick();
      motorControl.update();
      assert(BoundedActions::active());
    }
    if (is("cal-boundary")) {
      offDelay = 1;
      assert(BoundedActions::cancelTarget(*a.record));
      assert(!BoundedActions::active() && a.record->outputOff);
      dump(*a.record);
      return;
    }
    if (is("cal-reached")) {
      shoulderAngleController.active = false;
      shoulderAngleController.reason = ShoulderAngleStopReason::TARGET_REACHED;
    }
    nowMs = start + 1850;
    timer.callback(nullptr);
    if (!is("cal-ordinary")) for (auto duty : duties) assert(!duty);
    if (is("cal-late")) nowMs += 165;
    BoundedActions::finishApproachIfDue();
    if (is("cal-ordinary")) {
      assert(BoundedActions::active());
      assert(BoundedActions::cancelTarget(*a.record));
    }
    assert(!BoundedActions::active() && a.record->outputOff);
    assert(BoundedActions::submit(cal).code == SubmitCode::Duplicate);
    dump(*a.record);
    return;
  }
  auto r = request("seq-m3-00000000000000000000000000000000");
  r.motor = 3;
  r.pwm = 95;
  r.durationMs = 550;
  for (int i = 0; i < 5; ++i) {
    auto bad = r;
    if (i == 0) bad.motor = 2;
    if (i == 1) bad.pwm = 94;
    if (i == 2) bad.durationMs++;
    if (i == 3) strcpy(bad.commandId, "ordinary");
    if (i == 4) strcpy(bad.commandId, "m3-approach-00000000000000000000000000000000");
    assert(BoundedActions::submit(bad).code == SubmitCode::Invalid);
  }
  if (setup) {
    snprintf(r.commandId, sizeof(r.commandId), "seq-m2-%s", r.bootId);
    r.motor = 2;
    r.pwm = 120;
    r.durationMs = 800;
    for (int i = 0; i < 4; ++i) {
      auto bad = r;
      if (i == 0) bad.motor = 1;
      if (i == 1) bad.pwm = -120;
      if (i == 2) bad.durationMs++;
      if (i == 3) bad.commandId[8] = 'z';
      assert(BoundedActions::submit(bad).code == SubmitCode::Invalid);
    }
  }
  assert(writes == 5);
  const auto first = r;
  const unsigned rounds = is("capacity") ? 32 : 2;
  for (unsigned i = 0; i < rounds; ++i) {
    if (i == 1 && !is("capacity")) {
      r = request("another-joint");
      r.motor = 2;
      r.pwm = -25;
    } else if (!setup) {
      snprintf(r.commandId, sizeof(r.commandId), "seq-m3-%032x", i);
    }
    const auto start = nowMs;
    auto a = BoundedActions::submit(r);
    assert(a.code == SubmitCode::Accepted && a.record->ordinal == i+1);
    auto other = request("busy");
    assert(BoundedActions::submit(other).code == SubmitCode::Busy);
    const unsigned cutoff = setup && !i ? 790 : r.motor == 3 ? 540 : r.durationMs;
    for (unsigned ms = 1; ms < cutoff; ++ms) {
      nowMs = start + ms;
      timer.callback(nullptr);
      BoundedActions::tick();
      if (!is("stall") || ms < 120) motorControl.update();
      if (ms == cutoff - 1) {
        BoundedActions::finishApproachIfDue();
        assert(BoundedActions::active());
      }
      if (is("cancel") && !i && ms == 320) break;
    }
    if (is("cancel") && !i) {
      assert(BoundedActions::cancelTarget(*a.record));
      assert(a.record->state == State::Cancelled);
    } else {
      nowMs = start + cutoff;
      if (is("late")) m3PostStopDelay = 11;
      if (is("unsafe")) safetyGate.allowed = false;
      if (is("pending")) {
        Command cmd;
        cmd.type = CommandType::STOP;
        assert(commandBus.enqueue(cmd));
      }
      if (!is("service")) timer.callback(nullptr);
      if (is("before-io") || is("before-io-wrap") || is("pending") || is("unsafe")) {
        BoundedActions::finishApproachIfDue();
        if (!i) assert(!BoundedActions::active());
        else assert(BoundedActions::active());
      }
      if (!i && (is("before-io") || is("before-io-wrap") || is("after-io"))) nowMs += 15;
      BoundedActions::tick();
    }
    const auto stopped = writes;
    timer.callback(nullptr);
    motorControl.update();
    assert(writes == stopped);
    for (auto duty : duties) assert(!duty);
    assert(BoundedActions::submit(first).code == SubmitCode::Duplicate && writes == stopped);
    if (is("stall") || is("pending") || is("late") || is("unsafe") || is("after-io")) {
      assert(a.record->state != State::Completed);
      if (is("stall")) {
        assert(BoundedActions::active() && a.record->outputOff);
        const auto ended = a.record->endedAtMs;
        safetyGate.allowed = false;
        for (int n = 0; n < 40; ++n) {
          ++nowMs;
          BoundedActions::tick();
        }
        assert(a.record->endedAtMs == ended && writes == stopped);
      }
      assert(BoundedActions::submit(other).code != SubmitCode::Accepted && writes == stopped);
      dump(*a.record);
      return;
    }
    assert(!BoundedActions::active() && a.record->outputOff);
    assert(a.record->state == State::Completed || (is("cancel") && !i));
    if (i == 0 || i+1 == rounds) dump(*a.record);
    nowMs += 100;
  }
  if (is("capacity")) {
    const auto before = writes;
    assert(BoundedActions::submit(request("one-too-many")).code == SubmitCode::RegistryFull);
    assert(writes == before);
  }
}
