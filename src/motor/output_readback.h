#pragma once
#include <stdint.h>

// ESP32 쪽에서 관측한 값만 비교한다. TB6612FNG 출력 단자 피드백은 없다.
namespace output_readback {
struct Sample {
  uint32_t dutyRaw;
  bool pwmRouted;
  uint8_t directionBits;
  uint8_t inputMask;
  uint8_t inputHigh;
};

inline const char* mismatch(int16_t pwm, const Sample& s) {
  if (!s.pwmRouted) return "pwm_route";
  const uint8_t direction = pwm > 0 ? 1 : pwm < 0 ? 2 : 0;
  if (s.directionBits != direction) return "direction_latch";
  if ((s.inputHigh ^ direction) & s.inputMask) return "direction_pin";
  // 현재 Arduino ESP32 코어의 8비트 LEDC는 255를 256으로 기록한다.
  const unsigned duty = pwm < 0 ? -pwm : pwm;
  if (s.dutyRaw != (duty == 255 ? 256u : duty)) return "pwm_duty";
  return nullptr;
}

struct Fault {
  uint32_t atMs;
  uint8_t driver;
  uint8_t motor;
  int16_t expectedPwm;
  Sample observed;
  const char* reason;
};
} // namespace output_readback
