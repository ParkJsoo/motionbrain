#pragma once
#include <stdint.h>
struct FakeGPIO {
  uint32_t out;
  struct { uint32_t val; } out1;
  uint32_t enable, in;
  struct { bool pad_driver; } pin[40];
  union {
    struct { uint32_t func_sel:9, inv_sel:1, oen_sel:1, oen_inv_sel:1; };
    uint32_t val;
  } func_out_sel_cfg[40];
};
extern FakeGPIO GPIO;
uint32_t ledcRead(uint8_t channel);
