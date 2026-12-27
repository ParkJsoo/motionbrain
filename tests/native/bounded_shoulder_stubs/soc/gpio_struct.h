#pragma once
#include <stdint.h>
struct FakeGPIO {
  uint32_t out;
  struct { uint32_t val; } out1;
  struct { int func_sel; bool inv_sel; } func_out_sel_cfg[40];
};
extern FakeGPIO GPIO;
uint32_t ledcRead(uint8_t channel);
