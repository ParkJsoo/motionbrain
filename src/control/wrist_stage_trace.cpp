#include "control/wrist_stage_trace.h"
#if MOTIONBRAIN_WRIST_STAGE_TRACE
#include "control/bounded_action_service.h"
#include "motor/motor_driver.h"
#include "system/system_init.h"
#include <stdarg.h>
#include <stdio.h>

extern MotorControl motorControl;
extern SystemStateManager systemState;

namespace wrist_trace {
namespace {
constexpr unsigned MAX_STEPS = 12;  // 600ms / 50ms
const char* const names[] = {"submit","http","input","safety","shoulderSensor","control",
                             "motor","routines","serial","wifi","delay","check","stop"};
static_assert(sizeof(names)/sizeof(names[0]) == Count, "stage labels");
struct Window {
  uint32_t total[Count], overdue[Count];
};
struct Step {
  uint32_t decisionMs, decisionUs, writeMs, writeUs;
  int16_t pwm;
  Window window;
};
struct Trace {
  uint64_t origin;
  uint32_t ordinal, startMs, startUs, cursor, durationUs;
  Stage current, checkFrom;
  uint32_t checks, lastCheck, maxGap, stopUs, endUs, endMs;
  uint32_t offMs[5], offUs[5];
  unsigned count, offCount;
  bool recording, invalid, deciding, stopping, cutSeen;
  Cutoff cut;
  Step steps[MAX_STEPS];
  Window tail;
  uint32_t afterDeadline[Count];
} trace;
static_assert(sizeof(Trace) <= 2048, "keep timing storage bounded");

// origin은 millis() 순환을 고려한 startedAtMs의 첫 마이크로초다.
uint32_t offset(uint64_t sample) {
  if (sample < trace.origin || sample - trace.origin > UINT32_MAX) {
    trace.invalid = true;
    return 0;
  }
  return static_cast<uint32_t>(sample - trace.origin);
}

void advance(uint32_t us) {
  if (us < trace.cursor) { trace.invalid = true; return; }
  const Stage s = trace.current;
  trace.tail.total[s] += us - trace.cursor;
  const uint32_t late = trace.cursor > trace.durationUs ? trace.cursor : trace.durationUs;
  if (us > late) trace.afterDeadline[s] += us - late;
  // PWM 사이에서는 직전 판단 + 50ms 이후만 별도로 누적한다.
  if (trace.count) {
    const uint32_t due = trace.steps[trace.count-1].decisionMs * 1000 + 50000;
    const uint32_t from = trace.cursor > due ? trace.cursor : due;
    if (us > from) trace.tail.overdue[s] += us - from;
  }
  trace.cursor = us;
}

struct Writer {
  char* data;
  size_t left;
  bool ok;
  void add(const char* format, ...) {
    if (!ok) return;
    va_list args;
    va_start(args, format);
    int n = vsnprintf(data, left, format, args);
    va_end(args);
    if (n < 0 || size_t(n) >= left) { ok = false; return; }
    data += n;
    left -= n;
  }
  void values(const uint32_t* v, unsigned n) {
    add("[");
    for (unsigned i = 0; i < n; ++i) add("%s%u", i ? "," : "", unsigned(v[i]));
    add("]");
  }
};
}

void begin(uint32_t ordinal, uint32_t startMs, uint32_t durationMs, uint64_t sample) {
  // millis()와 esp_timer_get_time()은 같은 부팅 시계를 사용한다.
  trace = Trace{};
  const uint32_t elapsed = static_cast<uint32_t>(sample / 1000) - startMs;
  trace.origin = sample - sample % 1000 - uint64_t(elapsed) * 1000;
  trace.ordinal = ordinal;
  trace.startMs = startMs;
  trace.durationUs = durationMs * 1000;
  trace.startUs = trace.cursor = trace.lastCheck = offset(sample);
  trace.recording = true;
}

void stage(Stage next) {
  if (!trace.recording) return;
  advance(offset(now()));
  if (next == Check) {
    trace.checkFrom = trace.current;
    const uint32_t gap = trace.cursor - trace.lastCheck;
    if (gap > trace.maxGap) trace.maxGap = gap;
    trace.lastCheck = trace.cursor;
    ++trace.checks;
  }
  trace.current = next;
}

void decision(uint32_t ordinal, uint32_t atMs) {
  if (!trace.recording || trace.ordinal != ordinal) return;
  if (trace.count == MAX_STEPS) { trace.invalid = true; return; }
  Step& step = trace.steps[trace.count];
  step.decisionMs = atMs - trace.startMs;
  step.decisionUs = offset(now());
  trace.deciding = true;
}

void written(uint32_t ordinal, uint8_t motor, int16_t pwm, uint32_t atMs, uint64_t sample) {
  if (!trace.recording || trace.ordinal != ordinal) return;
  const uint32_t us = offset(sample);
  if (!pwm) {
    if (!trace.stopping || motor != trace.offCount + 1 || trace.offCount >= 5) {
      trace.invalid = true;
      return;
    }
    trace.offMs[trace.offCount] = atMs - trace.startMs;
    trace.offUs[trace.offCount++] = us;
    return;
  }
  if (!trace.deciding || trace.stopping || motor != 2 || trace.count >= MAX_STEPS) {
    trace.invalid = true;
    return;
  }
  advance(us);
  Step& step = trace.steps[trace.count++];
  step.pwm = pwm;
  step.writeMs = atMs - trace.startMs;
  step.writeUs = us;
  step.window = trace.tail;
  trace.tail = Window{};
  trace.deciding = false;
}

void cutoff(const Cutoff& value) {
  if (!trace.recording) return;
  if (trace.cutSeen) trace.invalid = true;
  trace.cutSeen = true;
  trace.cut = value;
  trace.cut.entered = offset(value.entered);
  trace.cut.acquired = offset(value.acquired);
  trace.cut.writing = offset(value.writing);
  trace.cut.returned = offset(value.returned);
  trace.cut.atMs -= trace.startMs;
}

void stopping() {
  if (!trace.recording) return;
  stage(Stop);
  trace.stopping = true;
  trace.stopUs = trace.cursor;
}

void finished(uint32_t atMs) {
  if (!trace.recording) return;
  advance(offset(now()));
  trace.endUs = trace.cursor;
  trace.endMs = atMs - trace.startMs;
  trace.recording = false;
}

bool snapshot(const char* boot, const char* command, char* data, size_t capacity) {
  const auto* core = BoundedActions::executor();
  if (!data || !capacity || !core || core->active() || !trace.ordinal || trace.recording ||
      trace.invalid || trace.offCount != 5 || systemState.getState() != SystemState::IDLE ||
      motorControl.hasPendingOutput()) return false;
  const auto result = core->find(boot, command);
  if (result.code != bounded::LookupCode::Found || result.record->ordinal != trace.ordinal ||
      !result.record->outputOff || result.record->elapsedMs != trace.endMs) return false;
  const auto& r = *result.record;
  Writer w{data, capacity, true};
  w.add(R"({"schemaVersion":"motionbrain.wrist_trace.v1","bootId":"%s","commandId":"%s","ordinal":%u,)",
        r.request.bootId, r.request.commandId, unsigned(r.ordinal));
  w.add(R"("startedAtMs":%u,"durationMs":%u,"startUs":%u,"state":"%s","stages":[)",
        unsigned(trace.startMs), unsigned(r.request.durationMs), unsigned(trace.startUs), bounded::toString(r.state));
  for (unsigned i = 0; i < Count; ++i) w.add("%s\"%s\"", i ? "," : "", names[i]);
  w.add(R"(],"steps":[)");
  for (unsigned i = 0; i < trace.count; ++i) {
    const Step& s = trace.steps[i];
    w.add(R"(%s{"pwm":%d,"decisionMs":%u,"decisionUs":%u,"writeMs":%u,"writeUs":%u,"stageUs":)",
          i ? "," : "", int(s.pwm), unsigned(s.decisionMs), unsigned(s.decisionUs),
          unsigned(s.writeMs), unsigned(s.writeUs));
    w.values(s.window.total, Count);
    w.add(R"(,"overdueUs":)"); w.values(s.window.overdue, Count);
    w.add("}");
  }
  w.add(R"(],"cutoff":)");
  if (!trace.cutSeen) w.add("null");
  else {
    const Cutoff& c = trace.cut;
    w.add(R"({"source":"%s","stalled":%s,"enteredUs":%u,"acquiredUs":%u,"writingUs":%u,"returnedUs":%u,"atMs":%u})",
          c.source == Timer ? "timer" : c.source == Service ? "service" : "driver",
          c.stalled ? "true" : "false", unsigned(c.entered), unsigned(c.acquired),
          unsigned(c.writing), unsigned(c.returned), unsigned(c.atMs));
  }
  w.add(R"(,"checks":%u,"maxCheckGapUs":%u,)", unsigned(trace.checks), unsigned(trace.maxGap));
  if (trace.checks)
    w.add(R"("lastCheckUs":%u,"lastCheckFrom":"%s",)", unsigned(trace.lastCheck), names[trace.checkFrom]);
  else w.add(R"("lastCheckUs":null,"lastCheckFrom":null,)");
  w.add(R"("stopUs":%u,"endUs":%u,"terminalMs":%u,"offMs":)",
        unsigned(trace.stopUs), unsigned(trace.endUs), unsigned(trace.endMs));
  w.values(trace.offMs, 5);
  w.add(R"(,"offUs":)"); w.values(trace.offUs, 5);
  w.add(R"(,"tailUs":)"); w.values(trace.tail.total, Count);
  w.add(R"(,"afterDeadlineUs":)"); w.values(trace.afterDeadline, Count);
  w.add("}");
  return w.ok;
}
}
#endif
