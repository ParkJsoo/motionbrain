// 가상 핀과 AS5600으로 두 구간을 연속 실행한다. 마찰·잔류 속도는 민감도 분석용 가정이다.
// 영상·통신·하중 모델이 없으며 실물에서는 두 번째 단발을 자동 제출하지 않는다.
static int roundTrip(int argc, char** argv) {
  assert(argc == 9);
  const bool empty = named(argv[2], "empty");
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  assert(named(argv[2], "table") || named(argv[2], "table-1500"));
#else
  assert(empty || named(argv[2], "table"));
#endif
  const int raw = std::atoi(argv[3]), friction = std::atoi(argv[4]);
  const double tau = std::atof(argv[5]) / 1000.;
  const unsigned phase = std::atoi(argv[6]);
  const float targets[] = {std::strtof(argv[7], nullptr), std::strtof(argv[8], nullptr)};
  assert(raw >= 0 && raw < 4096 && friction > 0 && tau > 0 && phase < 20);
  constexpr double step = 360. / 4096.;
  constexpr double offset = -24.35;
  const double origin = raw * step + offset;
  double position = origin, velocity = 0;
  assert(motorControl.init() && motorControl.getDefaultSpeed() == motor_pwm::BOOT_SCALE);
  systemState.state = SystemState::ARMED;
  shoulderAngleSensor.angle = origin;
  shoulderAngleSensor.sampleAt = nowMs;
  shoulderAngleController.init(&systemState, &robotArm, &motorControl, &safetyMonitor, &shoulderAngleSensor);
  BoundedActions::init();
  assert(BoundedActions::enabled());

  for (int leg = 0; leg < 2; ++leg) {
    const int sign = (leg == 0) == empty ? -1 : 1;
    const float start = shoulderAngleSensor.angle;
    if (sign * (targets[leg] - start) <= .4 + step + .005) {
      std::puts("hold");
      break;
    }
    bounded::Request request;
    std::strcpy(request.bootId, BoundedActions::executor()->bootId());
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
    std::snprintf(request.commandId, sizeof(request.commandId), "auto-m4-255-%032x", leg);
#else
    std::snprintf(request.commandId, sizeof(request.commandId), "%s%d",
                  empty ? "cal-m4-test-" : "table-test-", leg);
#endif
    request.kind = bounded::Kind::Shoulder;
    request.motor = 4;
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
    request.percent = sign < 0 ? 60 : 80;  // 기존 실험의 PWM 153과 204를 유지
#else
    request.percent = sign < 0 ? 75 : 100;
#endif
    request.targetDegrees = targets[leg];
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
    request.durationMs = leg || named(argv[2], "table-1500") ? 1500 : 1150;
    const unsigned driveBudget = leg ? 650 : request.durationMs;
#else
    request.durationMs = empty ? 2000 : (sign < 0 ? 650 : 1150);
#endif
    writes.clear();
    const auto begin = nowMs;
    const auto submission = BoundedActions::submit(request);
    assert(submission.code == bounded::SubmitCode::Accepted && submission.record);
    const auto* record = submission.record;
    const auto cutoff = empty ? bounded::shoulderCalibrationCutoff(request) : request.durationMs;
#if !MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
    const unsigned driveBudget = cutoff;
#endif
    assert(!empty || cutoff == 1850);
    float first = 0;
    unsigned firstAt = 0;
    // 직전 구간에서 남은 위치·속도와 센서 위상을 보존한다.
    for (;;) {
      const int pwm = (pins[27] ? 1 : -1) * int(duty[3]);
      if (std::abs(pwm) >= friction)
        velocity = (pwm > 0 ? 1. : -1.) * (std::abs(pwm) - friction) * .4;
      else
        velocity *= std::exp(-.001 / tau);
      position += velocity * .001;
      ++nowMs;
      timer.callback(nullptr);
      if (nowMs % 20 == phase) {
        shoulderAngleSensor.angle = std::round((position - offset) / step) * step + offset;
        shoulderAngleSensor.sampleAt = nowMs;
      }
      if (nowMs % 10 == 0) {
        BoundedActions::tick();
        shoulderAngleController.update();
        motorControl.update();
      }
      const unsigned elapsed = nowMs - begin;
      if (elapsed >= driveBudget) assert(duty[3] == 0);
      if (record->state == bounded::State::Running) {
        assert(elapsed < request.durationMs);
        continue;
      }
      assert(record->outputOff && !motorControl.hasPendingOutput() && !shoulderAngleController.isActive());
      for (auto output : duty) assert(output == 0);
      if (shoulderAngleSensor.sampleAt != nowMs || elapsed < record->elapsedMs + 600) continue;
      if (!firstAt) {
        firstAt = nowMs;
        first = shoulderAngleSensor.angle;
        assert(elapsed - record->elapsedMs < 620);
      }
      if (nowMs - firstAt >= 3000) break;
    }
    bool driven = false, reversed = false;
    for (const auto& w : writes) {
      if (!w.pwm) continue;
      const int limit = motorControl.getDefaultSpeed() * request.percent / 100;
      assert(w.motor == 4 && std::abs(w.pwm) <= limit && w.at - begin < driveBudget);
      driven |= sign * w.pwm > 0;
      reversed |= sign * w.pwm < 0;
    }
    const auto last = shoulderAngleSensor.angle;
    const bool verified = record->state == bounded::State::Completed && record->targetReached &&
      !record->overrunMs && record->elapsedMs < cutoff && driven && !reversed &&
      std::fabs(first-last) <= .18 && sign * (last-start) > .18 &&
      std::fabs(first - targets[leg]) <= .4 && std::fabs(last - targets[leg]) <= .4 &&
      (leg == 0 || (std::fabs(first - origin) <= .5 && std::fabs(last - origin) <= .5));
    std::printf("%s %u %.5f %.5f %d %d %d\n", bounded::toString(record->state),
                unsigned(record->elapsedMs), first, last, driven, reversed, verified);
    if (!verified) break;
  }
  return 0;
}
