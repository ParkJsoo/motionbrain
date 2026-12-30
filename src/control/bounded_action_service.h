#ifndef CONTROL_BOUNDED_ACTION_SERVICE_H
#define CONTROL_BOUNDED_ACTION_SERVICE_H

#include <Arduino.h>
#if MOTIONBRAIN_MANUAL_ONLY && (!MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2 || MOTIONBRAIN_ENABLE_FINITE_PROFILE_RUNTIME || MOTIONBRAIN_ENABLE_WHOLE_ARM_POLICY || MOTIONBRAIN_WRIST_STAGE_TRACE)
#error "Manual-only control requires the exclusive V2 manual lease and timer guards"
#endif
#include "control/bounded_action_executor.h"

// Experimental physical entry point is opt-in until the documented bench tests
// are complete. Existing manual and M4 paths retain their existing behavior.
#ifndef MOTIONBRAIN_ENABLE_BOUNDED_ACTIONS
#define MOTIONBRAIN_ENABLE_BOUNDED_ACTIONS 0
#endif

enum class CommandType : uint8_t;
#ifndef MOTIONBRAIN_M2_VISUAL_PILOT
#define MOTIONBRAIN_M2_VISUAL_PILOT 0
#endif

#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE && MOTIONBRAIN_M3_STOP_WINDOW
#error "sequence and single-use bench profiles are incompatible"
#endif
#if MOTIONBRAIN_M3_STOP_WINDOW || MOTIONBRAIN_DUAL_VIEW_SEQUENCE
#if !MOTIONBRAIN_ENABLE_BOUNDED_ACTIONS || !MOTIONBRAIN_DUAL_VIEW_TIMER || MOTIONBRAIN_M2_VISUAL_PILOT || MOTIONBRAIN_WRIST_RAMP_PROBE || MOTIONBRAIN_WRIST_FINISH_PROBE
#error "M3 stop window requires its own dual-view timer profile"
#endif
#endif

namespace BoundedActions {
#if MOTIONBRAIN_OPS_MANUAL
bool opsManualArmed();
#endif
bool beforeLegacyCommand(CommandType type, bool webLease = false);
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
bool manualOutputAllowed(uint8_t motor, bool forward);
#endif
void init();
void tick();
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE
void finishApproachIfDue();
#endif
#if MOTIONBRAIN_WRIST_RAMP_PROBE || MOTIONBRAIN_WRIST_FINISH_PROBE
#if !MOTIONBRAIN_ENABLE_BOUNDED_ACTIONS || !MOTIONBRAIN_DUAL_VIEW_TIMER || MOTIONBRAIN_M2_VISUAL_PILOT
#error "Wrist probes require the dual-view deadline and exclusive bounded profile"
#endif
#if MOTIONBRAIN_WRIST_RAMP_PROBE && MOTIONBRAIN_WRIST_FINISH_PROBE
#error "Compare wrist ramp and finish timing independently"
#endif
#endif
#if MOTIONBRAIN_WRIST_FINISH_PROBE
void finishWristIfDue();
#endif
#if MOTIONBRAIN_WRIST_RAMP_PROBE
void tickAfterSafety(bool pendingControl);
#endif
bool enabled();
bool active();
void cancel(bounded::Reason reason);
#if MOTIONBRAIN_DUAL_VIEW_TIMER
bool cancelTarget(const bounded::Record& target);
#if MOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2
bool stopTarget(const bounded::Record& target);
#endif
#endif
const bounded::Executor* executor();
const char* outputBootId();
bounded::SubmitResult submit(const bounded::Request& request);
void appendStatusJson(String& json);
void appendRecordJson(String& json, const bounded::Record& record, const bool* cancelApplied = nullptr);
void appendOutputJson(String& json, bool paged = false, uint32_t after = 0, size_t limit = 8);
}
#endif
