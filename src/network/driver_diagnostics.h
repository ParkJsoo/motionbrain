#pragma once
#include "motor/motor_driver.h"
#include <stdio.h>

// 상태 조회는 저장된 진단만 반환한다. TB6612FNG의 전력단은 계측하지 않는다.
static __attribute__((noinline)) void appendDriverDiagnostics(String& json, const MotorControl& driver) {
  const auto& fault = driver.firstDriverFault();
  json += "\"driverDiagnostics\":{\"chipFault\":null,\"terminalVoltage\":null,\"checkedDriveMask\":";
  json += String(driver.checkedDriveMask());
  json += ",\"firstFault\":";
  if (!driver.driverBlocked()) {
    json += "null}";
    return;
  }
  const auto& s = fault.observed;
  char record[272];
  snprintf(record, sizeof(record),
           "{\"driver\":%u,\"motor\":%u,\"atMs\":%lu,\"reason\":\"%s\",\"expectedPwm\":%d,"
           "\"pwmDutyRaw\":%lu,\"pwmRouted\":%s,\"directionBits\":%u,\"inputMask\":%u,\"inputHigh\":%u}}",
           fault.driver, fault.motor, static_cast<unsigned long>(fault.atMs), fault.reason,
           fault.expectedPwm, static_cast<unsigned long>(s.dutyRaw), s.pwmRouted ? "true" : "false",
           s.directionBits, s.inputMask, s.inputHigh);
  json += record;
}
