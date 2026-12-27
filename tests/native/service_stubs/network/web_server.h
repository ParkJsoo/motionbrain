#pragma once
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
#include "network/manual_control_lease.h"
#endif
class MotionBrainWebServer {
public:
  bool active = true;
  bool manual = false;
  bool isActive() const { return active; }
  unsigned clears = 0;
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
  manual_control::Leases leases;
  manual_control::Port* port = nullptr;
  bool permitsManualOutput(uint8_t motor, bool forward, uint64_t epoch, uint32_t now) const {
    return leases.permits(motor, forward, epoch, now);
  }
  bool hasManualControlLeases() const { return leases.anyActive(); }
  void expireManualLeases() { if (port) leases.tick(*port); }
  void clearManualControlLeases() { ++clears; if (port) leases.clear(*port); }
#else
  bool hasManualControlLeases() const { return manual; }
  void clearManualControlLeases() { ++clears; }
#endif
};
