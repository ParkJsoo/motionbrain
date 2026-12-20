// Synthetic loop timing, actual bounded-action executor, timer and driver.
static void m3OutputCase(const char* name) {
  using namespace bounded;
  const auto is = [name](const char* value) { return !strcmp(name, value); };
  auto r = request("");
#if MOTIONBRAIN_M3_RETURN_MEASUREMENT
  snprintf(r.commandId, sizeof(r.commandId), "return-m3-%s", r.bootId);
  r.pwm = -178;
#elif MOTIONBRAIN_M3_SAMPLE_MEASUREMENT
  snprintf(r.commandId, sizeof(r.commandId), "sample-m3-%s", r.bootId);
  r.pwm = 178;
#else
  snprintf(r.commandId, sizeof(r.commandId), "measure-m3-%s", r.bootId);
  r.pwm = 178;
#endif
  r.motor = 3;
  r.durationMs = 1200;
  const auto status = [] {
    String json;
    BoundedActions::appendStatusJson(json);
    puts(json.c_str());
  };
  assert(writes == 5);
  // The two descent profiles have identical PWM and timing. Their IDs must not mix.
  for (const auto prefix : {"measure-m3-", "return-m3-", "sample-m3-"}) {
    auto foreign = r;
    snprintf(foreign.commandId, sizeof(foreign.commandId), "%s%s", prefix, r.bootId);
    if (!strcmp(foreign.commandId, r.commandId)) continue;
    for (const auto pwm : {178, -178}) {
      foreign.pwm = pwm;
      assert(BoundedActions::submit(foreign).code == SubmitCode::Invalid);
    }
  }
#if !MOTIONBRAIN_M3_OUTPUT_MEASUREMENT
  assert(is("wrong-profile"));
  assert(BoundedActions::submit(r).code == SubmitCode::Invalid);
  assert(writes == 5 && !BoundedActions::active());
  status();
#else
  systemState.state = SystemState::IDLE;
  assert(BoundedActions::beforeLegacyCommand(CommandType::ARM));
  systemState.state = SystemState::ARMED;
  assert(!BoundedActions::beforeLegacyCommand(CommandType::ARM));
  for (auto type : {CommandType::MOTOR_RUN, CommandType::MOTOR_SET_DEFAULT_SPEED,
                    CommandType::JOINT_RUN, CommandType::BASE_ANGLE_RUN, CommandType::SHOULDER_ANGLE_RUN,
                    CommandType::SEQUENCE_ADD, CommandType::SEQUENCE_RUN, CommandType::ROUTINE_RUN})
    assert(!BoundedActions::beforeLegacyCommand(type));
  for (int i = 0; i < 14; ++i) {
    auto bad = r;
    if (i == 0) bad.motor = 2;
    if (i == 1) bad.pwm = -r.pwm;
    if (i == 2) ++bad.pwm;
    if (i == 3) --bad.pwm;
    if (i == 4) ++bad.durationMs;
    if (i == 5) --bad.durationMs;
    if (i == 6) bad.percent = 70;
    if (i == 7) bad.targetDegrees = 1;
    if (i == 8) bad.commandId[M3_PREFIX_LENGTH] = r.bootId[0] == 'f' ? '0' : 'f';
    if (i == 9) bad.commandId[strlen(bad.commandId)-1] = 0;
    if (i == 10) strcpy(bad.commandId, "independent");
    if (i == 11) { strcpy(bad.commandId, "seq-m3-0123456789abcdef0123456789abcdef");
                   bad.pwm = 95; bad.durationMs = 550; }
    if (i == 12) { bad.kind = Kind::Shoulder; bad.motor = 4; bad.pwm = 0;
                   bad.targetDegrees = 220; bad.percent = 100; }
    if (i == 13) strcat(bad.commandId, "0");
    assert(BoundedActions::submit(bad).code == SubmitCode::Invalid);
  }
  auto foreign = r;
  strcpy(foreign.bootId, "wrong");
  assert(BoundedActions::submit(foreign).code == SubmitCode::BootMismatch);
  safetyGate.allowed = false;
  assert(BoundedActions::submit(r).code == SubmitCode::SafetyBlocked);
  safetyGate.allowed = true;
  teleopAdapter.held = true;
  assert(BoundedActions::submit(r).code == SubmitCode::Busy);
  teleopAdapter.held = false;
  assert(!BoundedActions::active() && writes == 5 && BoundedActions::executor()->registry().count() == 0);
  if (is("dirty")) {
    motorControl.hardStopAll();
    assert(BoundedActions::submit(r).code == SubmitCode::Busy && writes == 10);
    systemState.state = SystemState::IDLE;
    assert(!BoundedActions::beforeLegacyCommand(CommandType::ARM));
    status();
    return;
  }
  if (is("idle-driver")) {
    // Even a direct legacy target outside an armed deadline cannot write nonzero PWM.
    motorControl.setSpeed(3, r.pwm);
    nowMs = 1000;
    motorControl.update();
    assert(writes == 5 && !duties[2]);
    status();
    return;
  }
  const uint32_t start = is("wrap") ? UINT32_MAX - 600 : 1000;
  nowMs = start;
  const auto admitted = BoundedActions::submit(r);
  assert(admitted.code == SubmitCode::Accepted && BoundedActions::active());
  const Record& rec = *admitted.record;
  const auto duplicate = [&] {
    const auto before = writes;
    auto conflict = r;
    conflict.pwm++;
    assert(BoundedActions::submit(r).code == SubmitCode::Duplicate);
    assert(BoundedActions::submit(conflict).code == SubmitCode::Conflict);
    assert(BoundedActions::executor()->find(r.bootId, r.commandId).record == &rec);
    strcpy(conflict.commandId, "another");
    assert(BoundedActions::submit(conflict).code != SubmitCode::Accepted);
    assert(writes == before && BoundedActions::executor()->registry().count() == 1);
  };
  duplicate();
  for (uint32_t t = 1; t <= 1201 && rec.state == State::Running; ++t) {
    nowMs = start + t;
    if (is("late-cut") && t == 1100) continue;
    timer.callback(nullptr);
    if (t == 1100) assert(duties[2] == 0);
    if (is("stall") && t >= 100 && t < 275) continue;
    if ((is("stop-at-limit") || is("stop-late")) && t >= 1100 && t < (is("stop-late") ? 1201u : 1200u))
      continue;
    if (is("extra-write") && t == 1050) motorControl.hardStop(1);
    if (t == 376 && is("cancel-ramp")) assert(BoundedActions::cancelTarget(rec));
    if (t == 1099 && is("cancel")) assert(BoundedActions::cancelTarget(rec));
    if (t == 1100) {
      if (is("deadman")) teleopAdapter.held = true;
      if (is("unsafe")) safetyGate.allowed = false;
      if (is("pending")) { Command c; c.type = CommandType::STOP; assert(commandBus.enqueue(c)); }
      if (is("stop")) assert(BoundedActions::beforeLegacyCommand(CommandType::STOP));
      if (is("disarm")) assert(BoundedActions::beforeLegacyCommand(CommandType::DISARM));
      if (is("override")) assert(!BoundedActions::beforeLegacyCommand(CommandType::JOINT_RUN));
      if (is("cancel-due")) assert(!BoundedActions::cancelTarget(rec));
    }
    // Reproduce nine measured writes. After +475 ms only the synthetic cadence changes.
    if (is("jitter") || is("miss")) {
      if (t <= 475) {
        if (t != 26 && t != 76 && t != 130 && t != 180 && t != 232 && t != 288 &&
            t != 343 && t != 393 && t != 475) continue;
        pwmDelay = t == 26 ? 1 : 0;
      } else if (t < 1100 && (t - 475) % (is("miss") ? 82 : 60)) continue;
    }
    BoundedActions::finishApproachIfDue();
    BoundedActions::tick();
    if (t >= 851 && t < (is("peak-before") ? 1099u : 1100u) &&
        (is("peak-before") || is("peak-due"))) continue;
    motorControl.update();
  }
  assert(rec.state != State::Running && rec.outputOff && !motorControl.hasPendingOutput());
  assert(BoundedActions::active() == (rec.state == State::OutcomeUnknown));
  const auto stopped = writes;
  const auto ended = rec.endedAtMs;
  duplicate();
  assert(!BoundedActions::cancelTarget(rec));
  assert(BoundedActions::beforeLegacyCommand(CommandType::DISARM));
  assert(BoundedActions::beforeLegacyCommand(CommandType::STOP));
  systemState.state = SystemState::IDLE;
  assert(!BoundedActions::beforeLegacyCommand(CommandType::ARM));
  ++nowMs;
  timer.callback(nullptr);
  BoundedActions::tick();
  motorControl.update();
  assert(writes == stopped && rec.endedAtMs == ended);
  for (auto duty : duties) assert(!duty);
  dump(rec);
#endif
}
