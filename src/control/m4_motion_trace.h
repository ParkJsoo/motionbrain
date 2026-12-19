#pragma once
#if MOTIONBRAIN_M4_MOTION_TRACE
#if !MOTIONBRAIN_DUAL_VIEW_SEQUENCE || !MOTIONBRAIN_DUAL_VIEW_TIMER || !MOTIONBRAIN_ENABLE_BOUNDED_ACTIONS
#error "M4 motion tracing requires the dual-view sequence profile"
#endif
#include "action_registry.h"
class ShoulderAngleSensor;

// Control thread only. No timer callbacks, extra I2C polls or control decisions.
namespace m4_trace {
constexpr unsigned PAGE_SIZE = 32;
constexpr size_t PAGE_BYTES = 3072;
void begin(const bounded::Record& record);
void written(uint32_t ordinal, uint8_t motor, int16_t pwm, uint32_t at, bool deadline);
void sample(const ShoulderAngleSensor& sensor);
bool snapshot(const char* bootId, const char* commandId, uint32_t offset, char* buffer, size_t capacity);
}
#endif
