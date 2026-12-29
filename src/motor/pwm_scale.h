#pragma once
#include <stdint.h>

// 과거 계측·시연 전용 빌드는 기존 입력과 출력의 대응을 보존한다.
// 일반 제어기와 양안 V2는 한 가지 8비트 기준만 사용한다.
#ifndef MOTIONBRAIN_LEGACY_PWM_SCALE
#if !MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2 && (MOTIONBRAIN_ENABLE_BOUNDED_ACTIONS || \
    MOTIONBRAIN_ENABLE_FINITE_PROFILE_DRIVER || MOTIONBRAIN_ENABLE_M4_GOAL_GUARD || \
    MOTIONBRAIN_ENABLE_WHOLE_ARM_POLICY)
#define MOTIONBRAIN_LEGACY_PWM_SCALE 1
#else
#define MOTIONBRAIN_LEGACY_PWM_SCALE 0
#endif
#endif

namespace motor_pwm {
constexpr uint8_t FULL_SCALE = 255;
constexpr uint8_t BOOT_SCALE = MOTIONBRAIN_LEGACY_PWM_SCALE ? 100 : FULL_SCALE;
constexpr uint8_t fromPercent(uint8_t percent, uint8_t scale = FULL_SCALE) {
  return static_cast<uint8_t>(static_cast<uint16_t>(scale) * percent / 100);
}
static_assert(fromPercent(60) == 153 && fromPercent(80) == 204 && fromPercent(100) == 255,
              "8-bit motor PWM scale");
}
