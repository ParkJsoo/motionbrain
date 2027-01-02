#pragma once
class SafetyMonitor {
public:
  static constexpr uint32_t SENSOR_STALE_MS = 1000;
  bool blocked = false;
  bool isMotionBlocked() const { return blocked; }
  const char* getBlockReasonString() const { return "fake-safety-block"; }
};
