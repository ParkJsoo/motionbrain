// Included by test_bounded_service.cpp with the fake timer and the real driver.
#include <stdlib.h>

static const unsigned benchWristWrites[] = {23, 77, 127, 179, 230, 292, 343, 395, 460, 512};

static void afterSafety(bool pending = false) {
#if MOTIONBRAIN_WRIST_RAMP_PROBE
  BoundedActions::tickAfterSafety(pending);
#else
  (void)pending;
  BoundedActions::tick();
#endif
}

static void wristRampCase(const char* scenario) {
  nowMs = !strcmp(scenario, "wrap") ? UINT32_MAX - 120 : 1000;
  auto r = request("wrist-ramp");
  r.motor = 2;
  r.pwm = -119;
  r.durationMs = 550;
#if MOTIONBRAIN_WRIST_RAMP_PROBE
  for (unsigned i = 0; i < 4; ++i) {
    auto invalid = r;
    if (i == 0) invalid.motor = 3;
    if (i == 1) invalid.pwm = 119;
    if (i == 2) invalid.pwm = -120;
    if (i == 3) invalid.durationMs = 551;
    assert(BoundedActions::submit(invalid).code == bounded::SubmitCode::SafetyBlocked);
  }
  assert(!BoundedActions::active() && writes == 5);
#endif
  const auto a = BoundedActions::submit(r);
  assert(a.code == bounded::SubmitCode::Accepted && a.record->ordinal == 1);
  assert(!duties[1]);

  if (!strncmp(scenario, "slots-", 6)) {
    // Only the later slots are derived from the bench write times. Earlier
    // safety checks are hypothetical and identical for both compiled variants.
    const unsigned ahead = static_cast<unsigned>(atoi(scenario + 6));
    assert(ahead < benchWristWrites[0]);
    for (unsigned t = 1; t <= 554; ++t) {
      nowMs = 1000 + t;
      timer.callback(nullptr);
      for (unsigned slot : benchWristWrites) {
        if (t == slot - ahead) afterSafety();
        if (t == slot) {
          BoundedActions::tick();
          motorControl.update();
        }
      }
      if (t >= 550) assert(!duties[1]);
    }
    afterSafety();
  } else if (!strcmp(scenario, "periodic") || !strcmp(scenario, "wrap")) {
    // The same 8 ms loop with two checkpoints 4 ms apart in both builds.
    for (unsigned t = 1; t <= 552; ++t) {
      nowMs = a.record->startedAtMs + t;
      timer.callback(nullptr);
      if (t % 8 == 4) afterSafety();
      if (t % 8 == 0) {
        BoundedActions::tick();
        motorControl.update();
      }
      if (t >= 550) assert(!duties[1]);
    }
  } else if (!strcmp(scenario, "write-delay") || !strcmp(scenario, "post-delay")) {
    const bool post = !strcmp(scenario, "post-delay");
    pwmDelay = post ? 0 : 7;
    afterWriteDelay = post ? 3 : 0;
    nowMs = 1010;
    afterSafety();
    pwmDelay = 0;
    assert(nowMs == (post ? 1013u : 1017u) && duties[1] == 10);
    nowMs = post ? 1059 : 1066;
    BoundedActions::tick();
    motorControl.update();
    assert(duties[1] == 10);
    ++nowMs;
    afterSafety();
    assert(duties[1] == 20);
    BoundedActions::cancel(bounded::Reason::Cancelled);
  } else {
    nowMs = 1005;
    afterSafety();
    BoundedActions::tick();
    motorControl.update();
    assert(duties[1] == 10);
    nowMs = 1055;
    if (!strcmp(scenario, "pending-stop")) {
      afterSafety(true);
      assert(duties[1] == 10);
      BoundedActions::beforeLegacyCommand(CommandType::STOP);
    } else if (!strcmp(scenario, "cancel")) {
      assert(BoundedActions::cancelTarget(*a.record));
    } else if (!strcmp(scenario, "fault")) {
      safetyGate.allowed = false;
      afterSafety();
    } else if (!strcmp(scenario, "deadman")) {
      teleopAdapter.held = true;
      afterSafety();
    } else if (!strcmp(scenario, "stall")) {
      nowMs = 1155;
      timer.callback(nullptr);
      assert(!duties[1]);
      nowMs = 1200;
      afterSafety();
    } else {
      assert(false);
    }
  }
  assert(!BoundedActions::active() && a.record->outputOff && !duties[1]);
  unsigned stopped = writes;
  assert(BoundedActions::submit(r).code == bounded::SubmitCode::Duplicate);
  nowMs += 600;
  timer.callback(nullptr);
  afterSafety();
  motorControl.update();
  assert(writes == stopped && !motorControl.hasPendingOutput() && !duties[1]);
  dump(*a.record);
}
