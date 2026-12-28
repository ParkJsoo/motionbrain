#pragma once
#include <stdint.h>
extern uint32_t GPIO_PIN_MUX_REG[40];
#define IO_MUX_GPIO16_REG GPIO_PIN_MUX_REG[16]
#define IO_MUX_GPIO17_REG GPIO_PIN_MUX_REG[17]
#define IO_MUX_GPIO18_REG GPIO_PIN_MUX_REG[18]
#define REG_READ(addr) (addr)
#define MCU_SEL_S 12
#define MCU_SEL_V 7
#define FUN_IE (1U << 9)
