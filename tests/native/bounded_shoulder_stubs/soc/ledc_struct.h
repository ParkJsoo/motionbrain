#pragma once
#include <stdint.h>
struct FakeLEDC {
  struct { struct { struct { uint32_t val; } conf0; } channel[8]; } channel_group[2];
  struct { struct { struct { uint32_t val; } conf; } timer[4]; } timer_group[2];
};
extern FakeLEDC LEDC;
