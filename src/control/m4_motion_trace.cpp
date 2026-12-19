#include "m4_motion_trace.h"
#if MOTIONBRAIN_M4_MOTION_TRACE
#include "bounded_action_executor.h"
#include "shoulder_angle_controller.h"
#include "peripheral/shoulder_angle_sensor.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>

namespace m4_trace {
namespace {
constexpr unsigned POST_MS = 600;
constexpr unsigned MAX_GAP_MS = 30;
constexpr unsigned MAX_POINTS = (bounded::Executor::MAX_DURATION_MS + POST_MS) / 20 + 2;
constexpr unsigned MAX_PULSES = ShoulderAngleController::MAX_CORRECTION_ATTEMPTS + 1;
struct Point { uint16_t poll, seen; float degrees; };
struct Pulse { uint16_t start, stop; bool deadline; };
// Records are never evicted within a boot. Reset indices only at admission.
struct Capture {
  const bounded::Record* owner;
  unsigned count, pulses;
  bool driving, closed, badSensor, gap, overflow, interrupted, badTime;
} trace{};
Point points[MAX_POINTS];
Pulse pulses[MAX_PULSES];

bool covered() {
  return trace.pulses && !trace.driving && trace.count &&
      points[trace.count-1].poll >= pulses[trace.pulses-1].stop + POST_MS;
}

struct Writer {
  char* data;
  size_t left;
  bool ok;
  void add(const char* format, ...) {
    if (!ok) return;
    va_list args;
    va_start(args, format);
    const int n = vsnprintf(data, left, format, args);
    va_end(args);
    if (n < 0 || size_t(n) >= left) { ok = false; return; }
    data += n;
    left -= n;
  }
  // Use absolute indices even across pages. Reject windows crossing a gap.
  void velocity(unsigned i, unsigned steps) {
    if (i < steps) { add(",null"); return; }
    for (unsigned k = i - steps; k < i; ++k) {
      const unsigned dt = points[k+1].poll - points[k].poll;
      if (dt < 10 || dt > MAX_GAP_MS) { add(",null"); return; }
    }
    const Point& a = points[i-steps];
    const Point& b = points[i];
    const unsigned dt = b.poll - a.poll;
    if (steps == 4 && (dt < 60 || dt > 100)) { add(",null"); return; }
    add(",%.5f", (b.degrees - a.degrees) * 1000.0 / dt);
  }
};
}

void begin(const bounded::Record& record) {
  trace = {};
  trace.owner = &record;
}

void written(uint32_t ordinal, uint8_t motor, int16_t pwm, uint32_t at, bool deadline) {
  if (!trace.owner || trace.closed) return;
  if (motor != 4 || ordinal != trace.owner->ordinal) {
    if (pwm) {
      trace.interrupted = trace.owner->state == bounded::State::Running || !covered();
      trace.closed = true;
    }
    return;
  }
  if (trace.driving == (pwm != 0)) return; // Ramps and repeated forced zeros.
  const uint32_t t = at - trace.owner->startedAtMs;
  if (t > UINT16_MAX) { trace.badTime = trace.closed = true; return; }
  if (pwm) {
    if (trace.pulses == MAX_PULSES) { trace.overflow = trace.closed = true; return; }
    pulses[trace.pulses++] = {uint16_t(t), 0, false};
  } else {
    Pulse& pulse = pulses[trace.pulses-1];
    pulse.stop = uint16_t(t);
    pulse.deadline = deadline;
    if (pulse.stop <= pulse.start) trace.badTime = true;
  }
  trace.driving = pwm != 0;
}

void sample(const ShoulderAngleSensor& sensor) {
  if (!trace.owner || trace.closed) return;
  const auto& r = *trace.owner;
  const uint32_t seen = millis() - r.startedAtMs;
  const bool terminal = r.state != bounded::State::Running;
  // The controller can consume the last settling sample one tick before
  // the executor marks the record terminal. Ignore later sensor faults.
  if (terminal && (!r.outputOff || !trace.pulses || trace.driving || covered())) {
    trace.closed = true;
    return;
  }
  if (seen > UINT16_MAX) { trace.badTime = trace.closed = true; return; }
  const uint32_t poll = sensor.getI2cLastUpdateMs() - r.startedAtMs;
  const uint32_t previous = trace.count ? points[trace.count-1].poll : 0;
  const float angle = sensor.getI2cDegrees();
  if (!sensor.isReadyForMotion(ShoulderAngleController::SENSOR_STALE_MS) ||
      !isfinite(angle) || angle < ShoulderAngleController::SOFT_MIN_DEGREES ||
      angle > ShoulderAngleController::SOFT_MAX_DEGREES) {
    trace.badSensor = true;
  } else if (!trace.count && int32_t(poll) < 0) {
    // Cached reading from before admission. Wait for the next poll.
  } else if (poll > seen || poll < previous) {
    trace.badTime = true;
  } else if (!trace.count || poll != previous) {
    if (trace.count == MAX_POINTS) { trace.overflow = trace.closed = true; return; }
    if (poll - previous > MAX_GAP_MS) trace.gap = true;
    points[trace.count++] = {uint16_t(poll), uint16_t(seen), angle};
  }
  if (!terminal) return; // The existing controller may still correct the angle.
  const unsigned end = pulses[trace.pulses-1].stop + POST_MS;
  if (covered()) trace.closed = true;
  else if (seen > end + ShoulderAngleController::SENSOR_STALE_MS) trace.gap = trace.closed = true;
}

bool snapshot(const char* bootId, const char* commandId, uint32_t offset, char* buffer, size_t capacity) {
  if (!trace.owner || !trace.closed || !bootId || !commandId || !buffer ||
      (offset && offset >= trace.count)) return false;
  const auto& r = *trace.owner;
  if (r.state == bounded::State::Running || !r.outputOff ||
      strcmp(bootId, r.request.bootId) || strcmp(commandId, r.request.commandId)) return false;
  const bool complete = covered() && !trace.badSensor && !trace.gap &&
      !trace.overflow && !trace.interrupted && !trace.badTime;
  Writer out{buffer, capacity, true};
  out.add("{\"bootId\":\"%s\",\"commandId\":\"%s\",\"ordinal\":%u,\"startedAtMs\":%u,"
          "\"elapsedMs\":%u,\"complete\":%s,\"badSensor\":%s,\"gap\":%s,\"overflow\":%s,"
          "\"interrupted\":%s,\"badTime\":%s,\"pulses\":[",
          r.request.bootId, r.request.commandId, unsigned(r.ordinal), unsigned(r.startedAtMs),
          unsigned(r.elapsedMs), complete ? "true" : "false", trace.badSensor ? "true" : "false",
          trace.gap ? "true" : "false", trace.overflow ? "true" : "false",
          trace.interrupted ? "true" : "false", trace.badTime ? "true" : "false");
  for (unsigned i = 0; i < trace.pulses; ++i) {
    const auto& p = pulses[i];
    out.add("%s[%u,", i ? "," : "", unsigned(p.start));
    if (trace.driving && i+1 == trace.pulses) out.add("null,null]");
    else out.add("%u,%s]", unsigned(p.stop), p.deadline ? "true" : "false");
  }
  out.add("],\"count\":%u,\"offset\":%u,\"points\":[", trace.count, unsigned(offset));
  for (unsigned i = offset; i < trace.count && i-offset < PAGE_SIZE; ++i) {
    const auto& p = points[i];
    out.add("%s[%u,%u,%.6f", i == offset ? "" : ",", unsigned(p.poll), unsigned(p.seen), p.degrees);
    out.velocity(i, 1);
    out.velocity(i, 4);
    out.add("]");
  }
  out.add("]}");
  return out.ok;
}
}
#endif
