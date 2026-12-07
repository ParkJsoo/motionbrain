#pragma once

#if MOTIONBRAIN_WRIST_STAGE_TRACE
#if !MOTIONBRAIN_WRIST_FINISH_PROBE || !MOTIONBRAIN_DUAL_VIEW_TIMER
#error "Wrist timing requires the isolated finish probe"
#endif
#include <stdint.h>
#include <stddef.h>
#include <esp_timer.h>

namespace wrist_trace {
enum Stage { Submit, Http, Input, Safety, Sensor, Control, Motor, Routines, SerialIO,
             Wifi, Delay, Check, Stop, Count };
enum Source { Timer, Service, Driver };
// 타이머 작업은 기존 PWM 잠금 아래 이 값만 남긴다. 나머지 기록은 주 루프 전용이다.
struct Cutoff {
  Source source;
  uint64_t entered, acquired, writing, returned;
  uint32_t atMs;
  bool stalled;
};
inline uint64_t now() { return static_cast<uint64_t>(esp_timer_get_time()); }
void begin(uint32_t ordinal, uint32_t startMs, uint32_t durationMs, uint64_t sample);
void stage(Stage next);
void decision(uint32_t ordinal, uint32_t atMs);
void written(uint32_t ordinal, uint8_t motor, int16_t pwm, uint32_t atMs, uint64_t sample);
void cutoff(const Cutoff& value);
void stopping();
void finished(uint32_t atMs);
bool snapshot(const char* boot, const char* command, char* data, size_t capacity);
}
#define WRIST_STAGE(name) wrist_trace::stage(wrist_trace::name)
#else
#define WRIST_STAGE(name) ((void)0)
#endif
