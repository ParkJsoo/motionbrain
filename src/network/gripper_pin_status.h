#pragma once
#include "motor/motor_driver.h"
#include <stdio.h>

// 큰 상태 응답 함수의 스택 프레임에 임시 버퍼를 넣지 않는다.
static __attribute__((noinline)) void appendGripperPins(String& json, const MotorControl& driver) {
  const auto p = driver.gripperPins();
  char pins[192];
  snprintf(pins, sizeof(pins),
           "\"pins\":{\"gpioEnable\":%u,\"inputEnable\":%u,\"inputHigh\":%u,\"openDrain\":%u,"
           "\"mux\":[%u,%u,%u],\"route\":[%u,%u,%u],\"channel\":%u,\"timer\":%u},",
           p.gpioEnable, p.inputEnable, p.inputHigh, p.openDrain,
           p.mux[0], p.mux[1], p.mux[2], p.route[0], p.route[1], p.route[2], p.channel, p.timer);
  json += pins;
}
