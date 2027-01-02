# Build and Operations

[한국어](OPERATIONS.md) · [README](README.en.md) · [Pin map](PIN_MAP.en.md)

These are general repository reproduction steps. Device addresses, credentials and joint calibration belong to each installation. Passing builds/tests does not upload firmware or actuate motors.

## Running without the arm

| Goal | Requirements and scope |
| --- | --- |
| [Compare inference engines (Korean)](services/vision/README.md) | Supply a matched ONNX model and training metadata. This local, unauthenticated API processes one image at a time and cannot command hardware. |
| [Run host tests or build firmware](#builds) | [Run selected tests](#checks-without-hardware) with Python and a C++ compiler. Use PlatformIO for firmware. |

## Choose an entry point

| Task | Guide |
| --- | --- |
| Check or recover a device | [Health checks](#health-checks-and-diagnostics) · [Command status and recovery](#command-states-and-recovery) |
| Review control paths | [Manual operation](#starting-holding-and-releasing-a-manual-control) · [Whole-arm trial](#whole-arm-model-trial) · [Dual-view approach](#output-and-deadlines-for-autonomous-dual-view-approach) |
| Inspect virtual arms, saved evaluations and model metrics | [Five-tool setup (Korean)](docs/robot-visualization.md) |
| Reprocess single-action sources, train by context and evaluate frozen models | [Repeatable experiment pipeline (Korean)](docs/experiment-pipeline.md) |
| Preview both cameras, part contours, landmarks and the measured M4 angle live | [Read-only Rerun preview (Korean)](docs/live-observation.md) |
| Collect, replay and learn from physical actions | [Manual collection (Korean)](docs/manual-data-collection.md) · [Supervised collection (Korean)](docs/supervised-action-collection.md) |
| Synchronize host/Pi sources and apply services | [Source synchronization](#source-synchronization-and-device-application) · [Pi services](#pi-service-configuration) |
| Inspect dimensions, recording references and a coarse M4 anchor | [Physical calibration (Korean)](docs/arm-calibration.md) |

Physical execution follows each collector's scope, journal and stop procedure. [Finite output profiles (Korean)](docs/finite-output-profile.md) belong to the separate `esp32dev_m2_finite_trial` build and remain disabled in default builds. Read the measurement conditions alongside [stationary repeatability (Korean)](docs/stationary-repeatability.md). Software checks, completed outputs and training-data eligibility are separate results.

The [M4 device goal guard (Korean)](docs/m4-device-goal-guard.md) is disabled by default. The opt-in `esp32dev_m4_goal_guard` build connects HTTP, sensor, main-loop and driver hard-OFF handling to a distinct host execution policy. HTTP is deferred during motion and must not be treated as an immediate STOP channel. The separate v3 development policy adds explicit UP goals while preserving v1/v2. Software validation is distinct from firmware deployment, physical stopping distance and completion of a fully model-selected task cycle.

## Starting, holding and releasing a manual control

**Console access** requires the V2-based `esp32dev_ops_manual` firmware and the [gateway on the Mac (Korean)](web/ops/README.md#현장-설정). This firmware returns HTTP 410 for the controller’s own control page. Configure `OPS_CAMERAS` and [start the gateway (Korean)](web/ops/README.md#실행과-종료). Open [http://motionbrain.localhost:18479/](http://motionbrain.localhost:18479/) in Chrome on the same Mac.

PostgreSQL and the authentication API start with Docker unless manually stopped. Start the gateway separately on the Mac. Docker startup does not connect the cameras or arm the controller.

1. Check controller state and the current operator in **Operations overview**. Viewing the dashboard does not acquire control.
2. As an operator or administrator, open **Manual control** and connect the controller and cameras. The connection persists across menu changes while idle. You can switch the light on and off in IDLE or ARMED with all five outputs confirmed off. The panel displays the controller’s reported setting.
3. To monitor while operating, open the **read-only overview window** before ARM. Return focus to the control window and check both feeds. Only one axis can move at a time, and both frames must be less than 690 ms old. While armed, the gateway requests DISARM if the control window loses focus or either feed loses confirmation.
4. Investigate interruptions in **Event history** and **Incidents**. The gateway stores commands and incidents in a private SQLite database. Verify output shutdown and mechanical stopping separately. After a controller reboot, recheck the boot ID and V2 registration.

**Response deadlines** for standalone monitoring and initial connection are 650 ms per request and 1 s overall. Idle operator checks allow 500 ms per request and 750 ms overall. Pre-ARM and motion checks, commands and STOP/DISARM checks allow 300 ms per request. After a joint release is acknowledged, the gateway has 600 ms total to verify inactive leases, all five outputs off and unchanged lease generations. Each lease check allows up to 300 ms and the intervening status read up to 400 ms. A read timeout while armed triggers a DISARM request. Motion never resumes automatically.

**Validation** covered the physical controller connection and both live feeds in both windows. Before the address change, manual operation logs confirmed both light settings, all five outputs off after each M3 release (up and down), and IDLE after DISARM. Brightness, travel and mechanical stopping time were not measured. See [console checks (Korean)](web/ops/README.md#검증-범위).

Build the manual-only firmware with `pio run -e esp32dev_manual_only`. On `GET /actions`, `profile=manual_only_v1` and `enabled=false` indicate that the autonomous executor is absent. `manualReady=true` indicates initialization of the manual timer and PWM scale. Motion still requires ARM and a valid manual lease. This build retains the V2 renewal deadline of 750 ms, five-axis stop checks and output history. It omits detailed M1 pin diagnostics. Serial M4 samples and `/m4_diagnostics` are unavailable. Read the M4 angle from `/status`. Autonomous operation requires installing the V2 firmware and verifying the new boot.

The standard controller and dual-view V2 use the [same conversion](src/motor/pwm_scale.h) for percentage inputs. The target duty is the integer part of `255 × percent / 100`. At 60%, 80% and 100% the targets are 153, 204 and 255. Use STOP for zero. The slider shows the requested percentage and the controller reports PWM. Early stops or braking near the target may prevent the ramp from reaching that duty. Legacy measurement and demonstration builds retain their relative scales for reproducibility.

Check `fullScalePwm=255` in V2 `/actions`. Ordinary pulses take a signed PWM magnitude of 1–255. M1 closing requires `graspPwm=c105e0ff` and `seq-v2-c105e0ff` followed by 24 lowercase hex digits. The single-close lock and stop checks remain active. Ordinary M4 targets accept 1–100%. A target angle alone no longer selects a tabletop descent. AS5600 validity, the observed travel envelope and braking margins still apply. [Tabletop descent](learning/table_depth.py) has a dedicated command. Old commands bound to 204 are never silently remapped on a new boot.

[Virtual driver tests](tests/test_bounded_shoulder_native.py) verified PWM 255 writes on all five manual axes in both directions, autonomous M1 in both directions and autonomous M4 ascent. Voltage, available torque and physical travel under load remain unverified.

The manual-only and dual-view V2 control loops compare each axis's **last applied value** with ESP32 PWM routing, duty and direction registers. M1 also checks the logic levels of direction pins with input enabled. Periodic checks skip an axis for the first 2 ms after a PWM write and while the loop reconciles an earlier timer cutoff. At the end of an autonomous V2 command, the controller separately checks all five axes for zero output. If only duty remains nonzero, it reads again after 1.1 ms. This delay counts toward the stop time.

A runtime mismatch triggers a stop request on all five axes and blocks further motion for the current boot. STOP remains available. On `GET /status`, `driverDiagnostics.firstFault` reports the first affected driver and motor, time since boot, reason, expected PWM and observed values. Bits 0–4 of `checkedDriveMask` indicate that at least one nonzero sample matched on the corresponding axis M1–M5. A null `firstFault` means no discrepancy was detected. The controller cannot measure the actual TB6612FNG fault state or motor terminal voltage, so `chipFault` and `terminalVoltage` are always `null`. Fault detection and shutdown have been tested with simulated registers. Detection of physical faults remains unverified.

V2 checks PWM setup, output routing, zero duty and direction bits on all five axes at boot. In `/status`, each motor reports the GPIO matrix selection (`pwmRouted`), LEDC duty readback (`pwmDutyRaw`) and direction output register bits (`directionBits`). Direction 0 means both LOW, 1 forward and 2 reverse. The current ESP32 core may report 256 internally for PWM 255. Outputs can change between these sequential reads. In `/events`, `M4_MANUAL_FEEDBACK` records the peak signed PWM observed during manual travel in one direction, the count of valid AS5600 samples and the first and last angles in degrees. With no samples it omits the angles. These diagnostics cannot establish motor terminal voltage, gripper travel or settled pose.

V2 reports a read-only snapshot in `motors.M1.pins` on `/status`. Bits 0–2 of `gpioEnable` (GPIO output enable register), `inputEnable`, `inputHigh` (sampled HIGH with input enabled) and `openDrain` correspond to GPIO16, 17 and 18. A zero with input disabled has no level information. The `mux` and `route` arrays follow the same order. GPIO matrix selection uses `mux` 2 and the low nine bits of `route` select 256, 256 and 71 for the two direction pins and PWM. Bits 9, 10 and 11 indicate output inversion, GPIO enable selection and enable inversion. When the peripheral controls output enable, `gpioEnable` alone is inconclusive. `channel` contains the low four configuration bits of high-speed LEDC channel 0. Bits 0–1 select the timer and bit 2 enables the signal. `timer` contains the selected timer's low 26 configuration bits. One sequential sample cannot establish the PWM waveform or mechanical motion.

On press, the UI reads the controller boot ID and the axis generation from `GET /manual_leases` and includes them in the start request. Once the controller accepts the start, the UI renews that hold using its `leaseId` and an increasing `leaseSeq`. On release, the UI sends STOP immediately, even if the start response is still pending. The hold ends when the controller processes STOP or 750 ms elapse since the last accepted request. A later renewal cannot restart the output. Network delay applies between releasing the button and the controller receiving STOP.

When opening M1 manually in V2, PWM changes by at most 10 per step. The minimum interval after each completed write starts at 50 ms and drops to 25 ms once the controller accepts the first renewal of that hold. The controller skips missed steps and applies no startup boost above the requested percentage. Each new hold starts at 50 ms. In a [virtual clock test](tests/test_bounded_shoulder_native.py) with a 1 ms loop and renewals every 250 ms, the time from the first PWM of 10 to the 80% target of 204 fell from 1,000 ms to 625 ms. Manual closing still took 1,000 ms. The onset of physical jaw motion needs separate verification.

For builds with an embedded control page, reload it after updating the firmware. Direct clients must also identify starts and renewals explicitly. STOP can be sent without a lease ID. Moving the joystick to neutral or reversing direction stops the axis. Release it and start a new drag to move again.

## Whole-arm model trial

`pio run -e esp32dev_whole_arm_policy` builds a separate firmware profile for one sequence of approach, close, lift, lower, release and retreat per boot. The host runs the model and processes both cameras. This profile limits the shoulder and gripper to the absolute PWM of 70 observed in demonstrations. `GET /whole_arm_action` reports the phase, trial ID, sequence number and failure reason.

The host renews an action only when fresh observations support the same choice. The device checks the 750 ms renewal deadline, phase duration, shoulder angle limits and sensor status. The output journal distinguishes normal STOP from fault-driven OFF. Evaluate each model choice against actual output and OFF, then check the object's pose after release.

After a completed lower, the host can select one optional `lower_correction` before release. A single START runs the demonstrated M4 down waveform locally, with ten driver writes over a nominal 554 ms and peak absolute PWM 50. The firmware stops automatically. A step delayed by 15 ms faults the trial. The independent timer checks deadlines every 5 ms. The host checks the output journal and fresh images from both cameras before evaluating release. Following simulated output tests, physical trial 3 recorded the correction and its stop. In trial 5 the object returned to the table reference in the image during the regular lower, so no correction ran. [Physical results and termination criteria (Korean)](docs/whole-arm-cycle.md)

## M3 elbow stop deadline

The controller measures elapsed time from command start through the stop routine for all five axes. All times below use the controller clock. First zero is the first zero write to the M3 driver. Each row represents one separate development trial.

| Date | Profile and motor supply | Deadline | First zero | End time | Result |
| --- | --- | ---: | ---: | ---: | --- |
| 2026-12-13 | `dual_view_timer_v1` · connected | 550 ms | 551 ms | 552 ms | Timed out |
| 2026-12-13 | Same profile, shorter command · connected | 540 ms | 541 ms | 548 ms | Timed out |
| 2026-12-15 | `m3_stop_window_v1` · physically disconnected | 550 ms | 540 ms | 544 ms | Completed |

The [bench build](platformio.ini) requires a disconnected motor supply. It starts stopping M3 at 540 ms and checks that all five axes are off by 550 ms. In the last trial the controller logged zero on all five axes at 543 ms and recorded no further writes for three seconds after completion. Both the motor supply and firmware changed, so these trials cannot establish an improvement under power. Electrical cutoff and physical joint stopping were not independently measured.

Run `python3 -m unittest tests.test_m3_stop_window` to check the [boundary cases with a simulated clock](tests/test_m3_stop_window.py). This test runs without connecting to the device.

### Missing output evidence during M3 descent

If the last of ten ramp steps is missing in a sequential approach, the controller can report both `outcome_unknown` and `outputOff: true`. It keeps `active: true` latched. Disconnect the motor supply cable first. Before restarting, preserve the last command, the output log, two idle readings and evidence that all five outputs were off on the same boot. Verify physical isolation and software stop separately.

The [journal tool](tools/manage_action_journal.py) provides a read-only `inspect-m3` check for this case. Supply the preserved evidence and its digest with `--before` and `--before-sha256`. After authorized maintenance, include both `--after-controller-url` and `--output-dir` to verify the dedicated profile, zero commands and initial five-axis stop on a new boot. The check leaves the unknown history and motion block intact. Never erase the journal or treat a restart alone as resolution.

### Single M3 output measurement

The dedicated `esp32dev_m3_output_measurement` build accepts one M3 descent on a fresh boot. It targets +178/255, cuts M3 at 1,100 ms and checks all five outputs by 1,200 ms. In [virtual-clock tests](tests/test_m3_output_native.py), a delayed ramp peaking at +160 or a cutoff just 1 ms late left the outcome unknown. Driver records alone cannot establish terminal voltage or motion.

The separate `esp32dev_m3_return_measurement` build accepts one M3 ascent targeting −178/255 with the same time limits. The host [verifies cancellation of the previous descent and all five outputs off](learning/m3_return_review.py), then checks the [starting pose](learning/m3_return_vision.py) of the open, empty gripper on a new boot. It requests cancellation when the gripper tip or marker in the external view shifts by at least 2 px horizontally or vertically from the starting median, the last pre-dispatch observation or the preceding observation. It also checks vertical shifts relative to the fixed reference. Motion can continue between image receipt and cutoff, so travel can exceed 2 px. Post-stop images serve only to compare heights. There is no automatic retry.

The separate `esp32dev_m3_sample_measurement` build accepts a single descent from a different starting pose. It targets +178/255, cuts M3 at 1,100 ms and checks all five outputs by 1,200 ms. The host verifies both prior cancellations and their stop records, checks the fresh boot and monitors [the starting pose and movement in both views](learning/m3_sample_vision.py). The unresolved command and general motion lock remain in place. Keep cancellations, tracking failures and unknown outcomes separate from completed samples. The optional powered IDLE check uses four pairs to fix the median anchor coordinates and the starting range for the forearm marker spacing. Only the median spacing is rounded to the nearest pixel. The first frame’s anchor pattern stays fixed. Four separate pairs must confirm the pose. After a pre-ARM capture failure, a new authorization requires the original evidence, zero commands on the same boot, the initial output log and an unchanged journal. One supervised descent followed the build, simulation tests and replay of recorded stationary views.

For a [return from the lowered pose](learning/m3_pose_return_vision.py), `returnCurrentView` uses four initial IDLE pairs, four independent IDLE pairs and four pairs after ARM. It checks the jaw, tip marker, fixed anchor and both fingers. During motion, a 2 px range across observations also triggers cancellation. The ascent retains the −178 target, 1,100 ms cutoff and 1,200 ms deadline to confirm all five outputs off. After cancellation on the first detected rise, inspect the subsequent images separately to assess return to the original height. A separate single descent requires verified command history and shutdown, a new boot and a fresh match to the descent start pose.

Use `sampleCurrentView` to collect a single descent in the current view. After motor power is connected, the collector freezes the background and anchor pattern from the first IDLE frame and the jaw and marker positions from the first four pairs. It checks four separate IDLE pairs and another four after arming. Starting jaw and distal marker coordinates must be within 1 px of both the nominal pose and the current reference. In each of the first four frames, the designated anchor pixel must belong to the detected yellow marker. The jaw-to-marker offset computed from the median coordinates of the first four pairs must be within 1 px of nominal on each axis. These checks cannot establish whether the camera or anchor moved before capture. This mode uses original pixels without estimating scale, rotation or corner displacement against an earlier view from two markers. Background displacement or relative vertical drift of at least 0.5 px within the measurement region from the first frame, a jaw or marker reversal of at least 4 px, or loss of tracking triggers cancellation. This mode reads no earlier images and cannot be combined with `sampleRegistration`. Before motion, marker spacing is checked with a Gaussian filter (σ 1 px) applied only to the green forearm marker region of each frame. The original spacing is retained. The two measurements must differ by less than 2 px and each must span less than 2 px within a group. Motion and cancellation checks use the original pixels.

After dispatch, `sampleCurrentView` tracks [both black jaw edges and the yellow heart](learning/m3_sample_marker.py). The distance from the leftmost visible jaw tip to the marker varied from 32.03 to 42.84 px in 36 pairs from one descent. During tracking, the ratio to projected jaw width and the marker center’s distances from the end face and lower edge replace the 36 px ceiling. The detector checks shape and containment in the same contour. A single pixel outside must overlap the estimated edge, touch the contour and lie outside the marker core. Before dispatch, both detectors must agree on the marker center. The 36 px ceiling still applies at the start and in the earlier-image registration mode. The detector found the marker in all 36 pairs used for development. This replay of one movement cannot establish independent hardware performance or a pass of all control checks.

In the current view, the collector records the horizontal centroid of the original yellow anchor and of the same component after a 3×3 cross-shaped morphological opening removes narrow protrusions. The filtered position must stay within 0.5 px of the filtered median of the first four IDLE pairs. Raw and filtered positions must differ by less than 0.5 px. During motion, a change of 0.5 px or more from the last pre-dispatch raw position triggers cancellation. Vertical position, patch and background checks remain active. The previous full-frame corner check rejected the last five of the 36 pairs from the earlier descent.

The [background check](learning/m3_sample_registration.py) fixes a rectangle around the moving parts and anchor search areas (x 550–1665, y 80–879). It estimates the background transform from the first IDLE frame and measures the maximum displacement of the four corners and the range of their vertical displacements. Both must stay below 0.5 px. A rotation can cause more relative vertical drift between two points than the displacement of either point alone. The collector also records the full-frame corner displacement and leaves the original coordinates unchanged.

On replay, all 36 pairs passed the visual checks. Maximum displacement within the measurement region was 0.458 px and the largest relative vertical drift was 0.391 px. Applying the inverse of the earlier background transform for comparison changed the median jaw height difference between the first four starting pairs and the last five pairs from 95 px to 94.86 px. This tests the sensitivity of the image estimate. Physical position error remains unknown. The trial remains cancelled and excluded from training.

For small changes in scale and rotation in the same view, the collector’s `sampleRegistration` option aligns the first live IDLE frame with four earlier external stills. The fit excludes the moving arm, gripper camera, object and anchor regions. The four estimates must agree within limits of 0.5% scale change, 0.15° rotation and 6 px corner displacement. The transform stays fixed. Subsequent background drift of 0.5 px or more at any corner stops the run. Loss of tracking or reversal of at least 4 px in either the original or corrected view triggers cancellation. Both coordinate systems must indicate descent to classify the sample as a descent. The earlier stills never count as live control observations.

The [supervised measurement](learning/m3_trial.py) checks maintenance evidence from the same controller and the initial stop history while preserving the original unknown outcome. Ordinary autonomous execution and training on the trial stay blocked. Confirm the gripper is open and empty and the full path is clear on site. Track the gripper tip and a stationary marker in the external view alongside the finger opening in the close view. Compare pixel positions before motion and after stopping. Loss of tracking or detected reversal triggers a cancellation request without a retry.

The [fixed marker check](learning/m3_visual_measurement.py) retains the absolute starting limits. During motion it compares a stationary region from the last frame before submission against offsets of ±9 px. Zero offset must have a normalized correlation of at least 0.99 and lead the next match by at least 0.01. If the yellow centroid crosses the horizontal boundary, it must remain less than 0.5 px from its pre-submission position. The registered coordinate and color centroid are recorded separately. Vertical position, occlusion, displacement from the start and image deadlines are also checked.

In one supervised development descent, the driver reached +178 at 980 ms. The previous marker check triggered cancellation and all five outputs reached zero at 994 ms. Eight image pairs taken about 125 seconds later showed the tip 33 px right and 66 px down from the four starting pairs. At that point, the revised check had only been tested offline. This trial could establish neither the automatic 1,100 ms cutoff nor the coasting distance.

If tracking or frame timing fails during motion, the system retains the first failure and both frame IDs and requests cancellation. Recording continues while the cameras and storage remain available. After the stop check, it waits up to six seconds for four fresh pairs. Frames following a tracking failure are for retrospective analysis only. Reacquiring the marker cannot resume motion or turn a failure into a successful measurement. This path was checked with simulated cameras and one cancellation on hardware.

The single `sampleCurrentView` descent with an open, empty gripper was cancelled after a tracking failure. The driver reached +178 at 948 ms and all five outputs reached zero at 1,069 ms. The image distance from the jaw tip to the yellow marker center increased from 35.96 px to 36.46 px, exceeding the 36 px limit. Retrospective analysis of five pairs captured more than 500 ms after output-off verification placed the median jaw tip 58 px right and 95 px below the median of the four starting pairs. Estimated background corner drift in these frames also exceeded the within-session limit at 0.52–0.60 px. The trial yielded no completed samples eligible for training (0/1). This trial cannot establish the automatic cutoff time or travel after output cutoff.

A `returnCurrentView` test followed this descent. Two camera sessions stopped before ARM due to marker detection. The updated ascent detector checks diagonally connected yellow pixels but uses edge-connected pixels to identify the heart notch. It retains the original component center for position. In the one supervised ascent, the target was −178. Cancellation on the first detected rise limited the peak to −110. The controller recorded zero output on M3 at 582 ms and on all five axes at 583 ms.

The median starting jaw Y coordinate across four pairs was 700 px. The frame triggering cancellation showed 696 px. All five pairs captured more than 500 ms after output-off verification showed 684 px. All five passed the background check, but only one also passed the horizontal anchor checks. A separate stationary capture showed 684 px in all 12 pairs, still 82 px below the preceding descent's starting height of 602 px. No further descent was issued. The 12 px following the triggering image may include travel during image delivery and cancellation. Travel after output cutoff remains unknown. The trial yielded no completed return or training sample (0/1).

### Output and deadlines for autonomous dual-view approach

Ordinary autonomous dual-view approach uses the [supervised collection limits](learning/attended_collection_profile.py) for both directions of all five axes. Plan for 60–100% of 255, normally preferring 70–100%, with a deadline of 1,000–1,500 ms. Output ramps up and may stop early on target arrival, cancellation or a safety stop. Never delay a stop to fill the time budget. Check actual output against driver writes and motion against observations before and after the action.

| Axes | [Preflight checks](learning/autonomous_output.py) |
| --- | --- |
| M1 gripper, M2 wrist, M3 elbow, M5 base | Require the correct sign and a PWM magnitude of 153–255. Approach plans block closure. Only a separate V2 tabletop trial can close under the conditions below. |
| M4 shoulder | New V2 plans use 60–100% of 255. Both 75% of the former 204 scale and 60% of 255 yield PWM 153. |

Run `python3 tools/run_dual_view_policy.py --plan plan.json` offline. Inspect `autonomousOutput.directions` for registration, planned PWM, deadline and violations. A single incompatible registered command returns exit code 1 and an empty `commissioned` list. The same check stops `--execute` before capture. Historical development pulses remain available for observation and replay. The runner never increases output or substitutes a different direction. A V1 `responsePolicy` displacement prediction applies only to its associated command. Changing it requires response evidence under matching conditions.

With the default disk recorder, add `--yolo-observer config.json` to `--observe` to detect the pillar and gripper in a separate process using the same external frames. Setup refits the gripper SVM. After capture, the observer matches detections to dual-view decisions. Detections cannot drive the arm. The option is incompatible with `--execute` and `--live-observation`. [Configuration and recorded replay results (Korean)](docs/evidence/2026-12-28-robot-yolo.md#집게-위-카메라-오탐과-양안-판단-대조)

During standard V2 approach observation, the policy also evaluates the same frame with the combined detector’s pillar box and logs `yoloAdvice` in `decisions.jsonl`. Late results are excluded. Only matching candidates produce a `supportedAction`, which never enters motor commands. [Comparison on 28 recorded pairs and live delivery before and after optimization (26 and 27 pairs) (Korean)](docs/evidence/2026-12-28-robot-yolo.md#판단-시각에-맞춘-기둥-위치-대조)

For M4, include the integer `motorDefaultSpeed` alongside `command` in the plan entry and, for V1 with `responsePolicy`, in the corresponding model entry. Both directions must use the same speed. For plans registering M4, the host checks the default speed and requires `shoulderSpeedBinding: true` from `/actions` before the first action and again before M4 dispatch. The controller rechecks the three-digit speed encoded in `auto-m4-DDD-<32 hex digits>` at admission. It never changes default speed automatically. Dedicated measurements, manual setup and historical fixed demonstrations retain their separate limits.

The [ordinary timer test](tests/test_bounded_service_native.py) ran the control loop every 1 ms on a simulated clock. All eight directions on M1, M2, M3 and M5 reached PWM magnitude 178 at 851 ms with a 1,200 ms budget. A separate M3 request for +255 over 1,000 ms peaked at +200. These tests cover the driver ramp and cutoff. Physical displacement and grasp performance remain unverified.

### V2 transport comparison and hardware limits

Confirm supervision and permission to read, release control and verify IDLE, DISARM and all five outputs OFF on the registered boot. With the `esp32dev_ops_v2_read_stream` build, the [stationary comparison](tools/compare_v2_reads.py) alternates HTTP and MBR1 status reads on TCP 8082, including initial connection time. Run `python3 tools/compare_v2_reads.py --help` from the repository root for arguments. The controller's 115200 baud USB diagnostics cover M4 only. Opening the port may reset the controller and the interface lacks V2 command lookup.

Like the status GET, MBR1 allows unauthenticated reads. Use it only on a trusted local network. Commands, STOP and cancellation retain their HTTP routes and authentication rules. HTTP remains the host default. The experimental `v2ReadStream` option requires asynchronous V2 lookup. A missed 160 ms deadline or mismatched reply retires the connection without retry. A lookup failure during motion triggers cancellation and a journal lock. Physical tests cover stationary reads. Motion-time failures and maintenance were tested with a simulated controller and a temporary journal.

Use persistent reads only for separately authorized, supervised V4 or V10 approach trials. The [plan check](learning/v2_stream_maintenance.py) requires the six specified bidirectional M2, M3 and M5 pulses, pose-aware candidates, ACK-aligned HTTP gripper capture, concurrent pose checks and capture, and local originals. Maximum image age and skew are each 690 ms. At least 400 ms must remain before dispatch. Dispatch is blocked if shoulder readings differ by more than 0.4° or if the 128-entry output log cannot retain prior history plus the full ramp and stop. V10 also requires a verified V4 round trip from the same gripper camera boot.

Call `compare` in the [gripper camera comparison](tools/compare_gripper_transports.py) only with permission for both camera feeds and for a USB open that may reset the camera. Keep one physical handle open, exclude one probe frame and alternate HTTP and MB1 UART (460800 baud) on the same boot. If the boot changes, verify camera identity and boot registration before resuming console service. Count open failures and resets per open attempt. Report missing frames, freshness and decision latency by transport. The fraction without a fresh dual-view decision within 500 ms simulates timing cancellations in a stationary scene. It does not measure cancellations during motion. Exclude the trial from actuation and training.

### Dual-view alignment up to the point before closure

Build the dedicated application with `pio run -e esp32dev_dual_view_sequence_v2`. In the [runner](tools/run_dual_view_policy.py), set `controllerProfile` to `dual_view_sequence_v2`, `responsePolicy.approachEvaluation` to `close_coordinates`, and `poseAwareCandidates`, `useDevicePoseLimits`, `asyncActionLookup` and `ackAlignedGripperCapture` to `true`. Maximum age and skew are each 0.69 s. Require at least 0.4 s of remaining validity before dispatch. Use `--observe` for IDLE observation only.

An optional [workbench check (Korean)](docs/evidence/2026-12-31-vlm-start.md) runs before a single standard V2 approach. With `vlmStart` enabled, Grounding DINO checks for a hand, a pink pillar and other specified objects before a fresh all-off check and new paired observations. It blocked all 35 frames showing a hand in one recorded clip but passed a separate frame where paper obscured the gripper. Live actuation remains untested. This check cannot monitor people during motion.

The V2 runner checks `taskInstruction` and all `profiles` against the [registered Korean instructions and directions](learning/instruction_guard.py) as soon as it reads the plan. For example, adding close to `열린 빈 집게로 분홍 기둥에 접근하고 닫기 전에 멈추기` (approach and stop before closing) blocks the entire plan. Missing or unknown instructions and conflicting directions return `hold`, an empty `commissioned` list and exit code 1, including observation and replay modes. This check only restricts directions. Existing checks for ordering, counts, current pose and authorization still apply. Return to the tenth session’s start pose is for offline analysis only.

The [V2 policy](learning/sequence_approach.py) uses learned directions of change and relative coordinates from pre-close demonstrations. The plan independently constrains new command power and duration. When lateral error is large and the jaws appear to overlap the prism, the policy first seeks upward clearance. During motion it only continues, requests a planned stop or cancels for a fault. A planned stop requires both an applied `/actions/stop` response and a `completed/planned_stop` record. Pulses reserve the last 100 ms for shutdown and require all five outputs OFF within the deadline. After shutdown the policy checks stability and observed progress in two fresh frame pairs before choosing again. Both pairs must match the same optical profile and learned goal for `preclose_ready`. Contact and grip remain unverified.

V2 HTTP approach starts the external camera and action lookup worker in parallel. Once the external camera is ready, the host checks all five outputs and pose, publishes eligible actions and then requests the first gripper image. Observation-only runs still verify IDLE before recording. The first decision uses both views captured after the OFF check. The two-second request deadline, frame age and skew limits, and two fresh pairs before dispatch still apply. This avoids unnecessary startup requests. Late or failed responses do not trigger automatic retries.

After checking the first HTTP gripper image and timestamps following command acknowledgment, V2 can request the next gripper frame while waiting for the external image and evaluating the first pair. Only one camera HTTP request runs at a time. Each pair retains the command and candidate context at request time. The first decision is published before evaluating the next pair. Acquisition or decision failures stop the run. The original freshness deadlines still apply.

During a V2 pre-dispatch refresh, if only the older pair expires during the final pose check, the host verifies that the two pairs are unchanged and the scene is stable before resuming capture. Within the original three seconds, two new pairs captured after the latest five-axis OFF confirmation must support the same action. The host rechecks pose and freshness and withholds the command if the decision changes or time runs out. Submitted commands are never retried.

V2 pulses start automatic cutoff 103 ms before the command deadline. The timestamp recorded after writing zero duty must fall between 103 and 100 ms before the deadline. Even a 1 ms overrun leaves the outcome unknown.

For autonomous V2 commands, M5 uses a 25 ms PWM ramp interval when the target is nonzero. M1 uses 35 ms only for the `seq-v2-c105e002` close command. All other cases retain the default 50 ms interval. Each update changes PWM by at most 10 toward the target, with no catch-up bursts. Check peak duty duration in the controller log and rotation in the images separately.

Set the top-level V2 approach plan field `"jointTiming": "approach_onset_v1"` to require each explicit `durationMs` to match [`pulse_timing(label)["durationMs"]`](learning/joint_timing.py). Omitting the field preserves existing plans. Inspect allowances and cutoff times in `autonomousOutput.directions` from `--plan`.

| Direction | Startup allowance (ms) | Deadline (ms) | Automatic cutoff begins (ms) |
| --- | ---: | ---: | ---: |
| M2 up / down | 680 / 510 | 1,200 / 1,050 | 1,097 / 947 |
| M3 up / down | 440 / 590 | 1,000 / 1,100 | 897 / 997 |
| M5 left / right | 1,050 / 1,050 | 1,500 / 1,500 | 1,397 / 1,397 |

Allowances use the time from the first nonzero write to the first frame showing a change over 2 px. M2 and M3 use external jaw-tip positions from one prior response per direction. M5 uses relative prism position in the gripper view from one manual left movement. Missing rightward footage requires a provisional estimate from the left. Different poses, power settings and sampling intervals leave physical onset uncertain.

Add 400 ms for observation and 103 ms for shutdown, round up to 50 ms and apply the existing 1,000–1,500 ms limits. The M5 cap leaves 347 ms for observation, with no guarantee of two pairs. During motion, frame timing after acknowledgment is recorded separately. Stops and cancellation remain available throughout. M5 also requests a planned stop once lateral error has decreased by over 2 px and the distance to the alignment band has at least halved. Two fresh frame pairs after OFF determine progress and alignment. M1 and M4 keep their own controls.

V2 accepts `"jointTiming": "approach_m5_brake_v2"` with the same timing table and M5 PWM of +178 left and −204 right. The host checks for new visual decisions every 20 ms without increasing controller polling. It requests a planned stop when the object center shifts at least 0.5 px relative to the jaws in the commanded direction and both margin changes agree. One margin may be unchanged. The combined change in the expected directions must reach 1 px. A shift over 2 px triggers a stop regardless of margin change. A small shift alone cannot authorize another command.

After a confirmed planned stop and all five outputs off, two fresh, stable pairs must show the object beyond the opposite edge of the alignment band, the same scene and sufficient sweep clearance before correcting an overshoot. M5 may reverse once per session. Below the demonstrated lateral range, only a leftward return is available, subject to the object size, jaw gap, relative positions in both views and clearances from the [observed crossing](learning/sequence_approach.py). The model bounds and admission criteria for other axes remain unchanged.

Replaying one recorded rightward movement at its original feedback cadence advanced the stop decision by one pair (120 ms). The new stopping position and correction remain unverified on hardware.

`"jointTiming": "approach_near_brake_v3"` keeps M5 correction and the timing table above. It adds a near-approach stop for M2 down at −178 and M3 down at +178. If the tip starts no more than half a prism height above the top edge or starts lower, the host requests a planned stop when both the tip and its position relative to the prism move down by over 2 px and the gripper view agrees by at least 1 px. For starts no more than 35 px above the edge or lower, even a valid continue vote leads to a stop request for reassessment from 510 ms for M2 or 590 ms for M3 after acknowledgment. Check the controller log for actual cutoff timing.

For a single lateral alignment trial in V2, keep all six directions (both directions on M2, M3 and M5) in the `approach_near_brake_v3` plan. Set `"lateralOnlyTrial": true` and `"maxActions": 1`. Include `--lateral-only-trial` for both plan inspection and execution. An M2 or M3 selection ends the trial before dispatch with `lateral_trial_requires_base`. No other action replaces it. After at most one M5 command, normal completion and confirmed five-axis OFF, the policy assesses fresh observations from both cameras without sending another command. This limit grants no execution permission and does not establish approach success.

For the left edge only, `"lateralOnlyTrial": "left_review_v1"` uses the pinned wireless v3 plan and the same single-trial flag. The model must select M5 left. Both admission pairs must show the object up to 2 px beyond the left edge of the center band, adequate jaw margins, verified tip depth and clearance for rotation. After lookup preparation, recheck the capture pause, both observations, at least 400 ms of remaining visual validity and the review deadline before dispatch. Earlier visual braking and cancellation remain active. Even with a valid continue decision, the host requests a planned stop 500 ms after the initial admission check, including lookup preparation and the wait for acknowledgment. Missing or invalid new observations cause cancellation. This review does not bound actual cutoff time or travel. Verify motion and centering separately after stopping.

At or below the top edge, the policy compares distal depths at three brightness thresholds in the external view. Missing or inconsistent depth during descent triggers cancellation. At selection and immediately before dispatch, depth changes between fresh pairs must also stay within 2 px at each threshold. Once the object exceeds the shallow height range, the policy accounts for the deep target’s distal depth. Two fresh pairs after OFF must match the same optical profile and learned goal before declaring preclose readiness. Saved frames and simulated control were verified. Actual near-approach stopping positions remain unverified.

**General approach and near-field correction** are evaluated separately. V10 assesses a single withdrawal using verified round-trip evidence. The [approach preparation tool](tools/prepare_dual_view_approach.py) builds a separate V4 plan from a stationary local V4 or V10 capture without references, retaining the model, six pulse profiles and original action budget. Use `--capture DIR --plan-sha256 HASH --decisions-sha256 HASH` to compare recorded and general approach votes from the original images. With `--output DIR` it saves `approach.json` and `comparison.json` in a new private directory. Adjacent two-pair windows are correlated. Archived frames cannot authorize dispatch.

The new plan’s `approachSelection` excludes directions whose latest V2 pulse was unresolved or did not complete normally, both at selection and submission. Unsent proposals leave the previous outcome intact. At ordinary V4 execution entry, a mismatch with the journal blocks the run. The model ranks demonstrated directions allowed at the stopped pose. Entering the side inspection region during descent requests a planned stop. Lost observations and reversed motion trigger cancellation. After all five outputs are OFF and physical standstill and settling have been confirmed, two new pairs are required for the next decision. A side clearance veto cannot fall through to ordinary ranking. A changed plan requires a new hash and separate hardware authorization. Verification covers replay and simulation.

`"jointTiming": "approach_side_clearance_v4"` retains the V3 output and duration limits. With lateral alignment in the gripper view and an object taller than 50 px there, it evaluates reentry into the deep profile when the side-view tip is at or right of the object center and no more than 60 px above its top. This route requires less horizontal travel per unit of vertical travel for demonstrated M2 descent than for M3 ascent and descent. From the room left to the 35 px side limit, it subtracts the depth deficit multiplied by the M2 horizontal-to-vertical ratio. This guides action selection without assuming a fixed displacement per command.

With less than 2 px of room, M3 raises the arm unless the tip is already more than 35 px above the object, in which case the policy holds. For this side clearance maneuver, the host requests a planned stop on upward or leftward progress, or at 440 ms after acknowledgment with valid continuation feedback. After OFF, two fresh pairs must each show more than 2 px of leftward and upward progress in both absolute and object-relative tip coordinates.

During withdrawal from overlap, leaving the alignment band stops motion. A planned stop requires a center shift of at most 2 px, absolute error of at most 8 px, and margins and jaw spacing within the deep profile limits. Leftward and upward movement and a decrease in distal depth in the side view, and a decrease in vertical offset in the gripper view, must each exceed 2 px. A later valid frame cannot clear an unsafe observation. If misalignment persists after OFF, the policy withdraws first. M5 requires the tip at least 35 px above the top and the distal end clear of the object.

M2 descent requires alignment, sufficient room and valid descent checks. Missing or inconsistent depth blocks reentry even above the object. Loss of room or 510 ms after acknowledgment with valid continuation feedback triggers a planned stop. Missing observations and reverse motion trigger abnormal cancellation. Physical testing confirmed M3 withdrawal. Reentry with M2 after realignment and arrival at the preclose pose were verified in simulation.

`"jointTiming": "approach_wrist_clearance_v5"` allows only M2 upward (+178, up to 1200 ms) and downward (−178, up to 1050 ms) motion and M5 lateral corrections after clearance is verified. With valid continuation feedback, the host requests a planned stop 680 ms after acknowledgment for ascent or 510 ms for descent. If either final image pair before M2 ascent places the center error within 2 px of either side of the alignment boundary, the host reviews ascent for a stop at 500 ms. Unsafe observations from the active command block the next command even if they arrive after the stop request. The actual cutoff can occur later than the stop review. Observed motion or loss of room can trigger an earlier stop.

When M2 rises and the center moves into the alignment band from outside, an absolute error reduction of more than 2 px from the start triggers a planned stop for alignment. Even a smaller return triggers a stop if any tracked change exceeds 2 px in jaw position, object position, distal depth, gripper-view vertical offset, jaw gap, either margin, object dimensions or relative top-edge height. Only a small return with both views stable is ignored. Checks for leaving the band, reversal and expired images remain in force. Progress and the next action are assessed after stopping.

After ascent and output OFF, both fresh image pairs must show leftward and upward jaw travel, decreasing distal depth in the external view and decreasing vertical error in the gripper view. Reentry room after accounting for the width needed to descend must also increase by more than 2 px. After descent, distal depth and the gripper-view vertical offset must each increase by more than 2 px in both pairs. Once descent starts, the sequence cannot raise the wrist again. In one physical round trip, lateral error changed from 28 to 15 and back to 26.5–28 px. Distal depth changed from 30 to 15 to 31 px. Descent consumed nearly all the lateral room gained during ascent. The arm did not reach the preclose pose.

`"jointTiming": "approach_shoulder_reentry_v6"` keeps the same M2 ascent and M5 corrections and excludes M2 descent. A single M4 descent becomes a candidate when the jaw tip is above the object, the gripper view is centered and lateral room is available. Demonstrated directions and estimated room only screen candidates. The downward difference to 218.5° must exceed 0.4° + 360°/4096 + 0.005° and be at most 1°. The command uses 60% of default speed 255 (PWM limit 153), a 1500 ms deadline and a 650 ms downward drive cutoff. With valid continuation feedback the host requests a planned stop 400 ms after acknowledgment. Visual changes can trigger an earlier stop.

At least 600 ms after M4 output OFF, verify an actual drop exceeding the same minimum angle and two fresh image pairs. Both pairs must show more than 2 px of downward jaw travel and distal depth gain in the external view while preserving lateral room and gripper alignment. The vertical offset in the gripper view must not reverse by more than 2 px. The sequence ends here, with preclose assessed separately. In one physical trial, eight pairs selected M4 descent after M2 ascent. M4 logged its first OFF at 32 ms with no nonzero writes. A one-step drop in the first AS5600 sample reproduced this behavior in simulation. The first physical sample was unavailable.

For this close approach within 1°, the updated V2 reduces the stopping lead and checks the minimum angular difference again at startup. If the first sample enters the 0.35° stop window, it immediately cuts output. Simulated tests verified drive onset and planned stopping after a one-step change, stopping at the target and the 650 ms cutoff. In one physical trial with the update, absolute PWM reached 80 over 463 ms of nonzero output. The angle was 219.28° both immediately before submission and after stopping. Do not retry an M4 cancellation or timeout. The pulse cancellation maintenance procedure cannot clear an M4 lock.

`"jointTiming": "approach_shoulder_onset_v7"` keeps the V6 commands and output limits. The first stop review is due at the earlier of 400 ms after M4 descent acknowledgment and 550 ms after the final pre-dispatch check. Waiting requires two fresh, distinct pairs for the same command that both support continuation by that first review deadline. Changes in jaw position, distal depth, center, margins and other tracked geometry must stay within 2 px between each pair and the start, and between the two pairs. The next stop review is due at the earlier of 500 ms after acknowledgment and 550 ms after the final pre-dispatch check. The latter reserves 100 ms before the 650 ms device cutoff. Visual braking and cancellation take precedence. Post-settling progress checks are unchanged. In one replay, the planned stop request shifted from 409 ms to about 485 ms after acknowledgment. In one physical V7 trial, the host requested a planned stop 454 ms after acknowledgment. Output lasted 513 ms and the angle fell from 219.19° to 218.32°. Across three settled pairs, distal depth increased from 19 px to 30–31 px, but the external jaw tip shifted 3 px right, exceeding the 2 px limit. The trial stopped short of pre-close readiness.

`"jointTiming": "approach_shoulder_depth_v8"` permits one M4 descent once the tip has reached or passed the top edge of the object. Set `maxActions` to 1 and register only `shoulder/down`. This plan requests 217.5°, 60% and 1500 ms. Both host and device require a starting angle more than 0.4° + 360°/4096 + 0.005° and at most 1° above target. Default speed 255, the 650 ms cutoff, V7 review timing and the 2 px in-motion braking threshold remain unchanged.

The last descent moved 3 px right for at least 11 px of depth gain. Reserve lateral space at that ratio for the remaining depth to 70 px. Subtract the current horizontal offset and this reserve from the 35 px external limit and require at least 2 px left. Also check clearance based on the demonstrated direction, gripper centering and jaw margins. At least 600 ms after output OFF, verify the angle and two fresh stable pairs. In each pair, rightward motion of the tip in both absolute and object-relative coordinates must stay within 3/11 of the measured depth gain to count as progress. This planning rule comes from one observation and guarantees neither physical clearance nor the next displacement. In one physical V8 trial, the angle fell from 218.32° to 217.70°. Across three settled pairs, depth increased from 32 to 39 px and horizontal offset increased by 0.5–1.5 px. The trial met the side clearance criterion and stopped short of pre-close readiness.

`"jointTiming": "approach_centered_depth_v9"` sets `maxActions` to 3 and registers only M2 up and M4 down. Gripper-view center error increased by up to 0.66 px and 0.59 px in the two preceding descents. Before descending, require 0.7 px of headroom inside the existing centering band. If headroom is insufficient and the demonstrated M2 upward direction reduces the error, the controller can withdraw once. M2 retains PWM +178, a 1200 ms limit and a stop review 500 ms after acknowledgment near the centering boundary. After stopping, both views must confirm withdrawal, increased side clearance and restored headroom before descent. Sufficient initial headroom skips withdrawal.

For M4 down, set `command.targetDegrees` to 216.875° and `nextTargetDegrees` in the same profile to 216.125°. Both targets use the V8 starting angle difference, speed and output time limits. During descent, remaining headroom below 0.7 px triggers a planned stop, subject to existing cancellation checks. A second descent requires all five outputs OFF, at least 600 ms to settle, an actual angular decrease, progress and clearance in two new stable pairs, and a valid starting angle for the second target. Neither withdrawal nor a previous target repeats. Recovering only the depth lost in withdrawal yields `net_depth_unverified`. The 0.7 px criterion comes from two observations and does not guarantee a bound on the next error. Physical V9 motion remains unverified.

V2 controllers with the near-descent grid return `d3e970a1` in `depthDescentGrid` on `/actions`. Commands with `auto-m4-255-d3e970a1` followed by 24 lowercase hexadecimal digits accept targets from 214.5° to 218.5° at 0.125° intervals by default. Only V2 firmware also advertising `depthDescentMinEighths=1684` extends the grid down to 210.5°. Existing approach plans retain the 214.5° minimum. The V8 starting-angle, output and timing limits apply. The host refuses to send these commands without the matching capability. Existing M4 round trips and manual control remain available.

For the single V2 M3 pilot, set `phase1M3Pilot` to `early_review_v1` in the pinned v3 plan and use `--phase1-m3-pilot` to advance the stop review. In both admission pairs the jaw tip must be above the object by at least 35 px and at most half its height. Earlier visual braking and cancellation remain active. At 590 ms after acknowledgment the host requests a planned stop even if the current observation supports continued motion. Missing valid post-acknowledgment observations cause cancellation. Verify actual output cutoff and final displacement separately from this host review time.

To recover room at the bottom of the gripper view before reapproaching, use the separately pinned v4 single-action plan with `phase1M3Pilot` set to `edge_clearance_v1` and pass `--phase1-m3-pilot`. The external camera measurement window follows the jaw located from the forearm markers. All three brightness thresholds must agree on the tip. Withdrawal requires 3–16 px between the pillar and the lower detection boundary in the gripper view. The demonstrated directions and both views must support a single M3 upward movement. Visual braking and cancellation remain active, with a stop review 440 ms after acknowledgment. After a planned stop and verified five-axis OFF, two stable pairs must show upward and lateral clearance, a change in distal height, reduced vertical error in the gripper view and increased bottom margin. This mode does not issue a subsequent descent. The image measurements do not establish physical distance or contact.

After capture ends, the clearance pilot compares both pre-dispatch external frames with both frames of the first stable pair after output OFF. All four comparisons require a stable pillar in both grayscale and the pink silhouette, and agreement between ECC alignment and forward-backward optical flow in the jaw region. Both methods must show more than 2 px of upward and leftward motion on each axis, both in the image and relative to the pillar. The two-view progress checks also apply. The session records the result in `edge-motion.json`. Insufficient evidence vetoes an otherwise successful outcome. This review cannot override a hold or cancellation or authorize reentry.

`"jointTiming": "dual_view_visual_servo"` uses the five directions from `learning.joint_timing.servo_profiles()` with `maxActions` from 1 to 8. With clearance above the object, M5 centers the gripper and M3 approaches. Near the object, the policy distinguishes the demonstrated M5 alignment residual from the optical preclose criteria. It checks lateral room for the remaining visible depth in the external view, plus centering and both jaw margins in the gripper view. It attempts M2 withdrawal only when room is insufficient and blocks another withdrawal after reentry. M4 selects an allowed grid point near 0.8° below the measured angle. The same target must remain valid before dispatch.

Include a `descentResponses` array in the demonstration model and pin its hash in the plan. Each entry needs a unique `source` and two stable dual-view feature pairs each in `before` and `after` for a verified M4 descent. The largest observed lateral shift per depth gain, center shift and jaw margin loss inform subsequent admission and braking. They do not bound future errors. Confirm termination and five outputs OFF after each action. For M4, wait at least 600 ms and verify angular decrease and visual progress. Two fresh observations matching the same demonstrated goal profile stop the sequence at `preclose_ready` independently of the clearance for another descent. This mode excludes closing and contact detection. One physical development run starting near the object reached this condition after three M4 descents. Other starting poses and repeatability remain unverified.

When multiple forearm marker pairs are visible, they must all agree with the wrist on the jaw tip. If a bright groove interrupts the upper surface, V2 checks the lower slope and the yellow marker. This check requires a continuous path of 6×6 pixel patches inside the dark jaw past the marker. Clipped candidates and thin wire connections are rejected. If only the twelfth column of the upper edge rises two rows above the expected slope, V2 checks the first eleven columns and the slope. The original image must show the yellow marker and a continuous jaw surface with 4×4 pixel patches from the edge to the interior and 6×6 patches from there to the wrist.

At the edge of the forearm search window, V2 accepts a sloping jaw only if the original markers, the cleaned green markers and the wrist give the same tip. Thin tips must match the regular upper slope. All tips on this path require a continuous 6×6 pixel connection from the interior to the wrist. Around the yellow marker, it includes at most one additional layer of original jaw pixels adjacent to the same surface.

If thin projections along the green markers prevent wrist detection, V2 applies a 3×3 morphological opening to the marker mask only. Both checks must agree on one unclipped pair and the same jaw tip, with a continuous thick surface reaching the wrist rim. A single interior pixel near the brightness threshold on the lower face is tolerated only when all eight neighbors belong to the same jaw. Thickness and connectivity are checked on the original image.

The controller retains up to 32 IDs per boot. Duplicate IDs cannot repeat motion. Cancellation, timeout or uncertain output blocks subsequent commands. The [M3 maintenance tool](tools/maintain_m3_v2.py) checks the historical unknown and supervised trials. The original maintenance path requires disconnected motor power, a fresh V2 boot with no commands, IDLE and five outputs OFF. The original outcome remains unknown. Only new V2 commands on the reviewed boot can qualify. If a report of disconnected motor power is withdrawn, use `withdraw_setup(journal, boot, maintenance_sha256)` to preserve the original record and block V2 entry and command reservation for that boot. New maintenance rechecks historical outputs without certifying past power isolation.

For a supervised check of an already running fresh boot with motor power connected, use the same tool with `--append --controller-url URL --devices-connected --powered-idle-boot ID --attended`. The journal and prior evidence arguments still apply. The last V2 command must have completed with outputs off. For trailing unsent proposals, verify that each belongs to the preceding boot and had no dispatch attempt, then check the last actual command on that same boot. The maintenance record includes the count and digest of the entire journal, including unsent proposals. Within four seconds, two checks on the same boot must show zero commands, five initial OFF writes, valid sensors and idle status. Between checks, all manual leases must be inactive and the sequence queue empty. Four shoulder readings must span at most 0.4°. The separate record stores `motorDisconnected=false` and is checked again at entry and reservation. Previously registered or withdrawn boots are rejected. This check neither restarts nor drives the device and cannot verify output during reset. It excludes firmware installation and recovery from a new cancellation, unknown outcome or uncertain output.

For a confirmed cancellation, compare the final cancellation receipt with the controller record, output sequence and all five outputs off before rebooting. With motor power disconnected, reboot only the controller. Verify the new boot and pass `cancelled_before` to `append_maintenance`. Maintenance preserves the cancellation and neither authorizes execution nor resends the command.

HTTP runs using the same six V4 or V10 pulses, pose, storage and capture requirements with exactly 690 ms/690 ms/400 ms also retain lookup times and submission and cancellation round trips. When the journal has `lookupFailure.stage` set to `http-v2`, follow the MBR1 procedure below. A confirmed HTTP visual cancellation with `known_terminal` uses the existing `cancelled_before` procedure. Only the [legacy validator](learning/v2_http_cancel_v1.py) checks historical HTTP rows without these timestamps. Missing timestamps on new rows cannot be inferred or accepted under historical exceptions.

**For a lock after an MBR1 cancellation or HTTP v2 lookup failure**, preserve [cancellation evidence](learning/v2_stream_evidence.py) in this order. The applied cancellation receipt must match the acknowledged boot, command, ordinal and start time. Stop maintenance if evidence is missing or changed.

1. Verify DISARM, all five outputs OFF, released control and physical standstill. Close the run logs and immediately call `save_after_disarm(reader, request, output_dir)` once on the same Mac. Use a read-only `ResolutionReader`, the last journal row’s `request.action` and a new private directory under `.local`. Keep the returned SHA-256 separately.
2. Immediately before reboot, use `preserve_cancelled(reader, journal_path, capture_dir, output_dir, after_sha256)` to reread the controller and compare the journal, run logs and original images from both cameras. Keep the returned binding SHA-256 separately and verify offline with `recheck_cancelled(journal_path, capture_dir, output_dir, bindings_sha256)`. Expired pairs marked as holds after lookup failure never count as continuation evidence.
3. After verification, disconnect motor power under on-site supervision and reboot only the controller. Keep `--journal`, `--prior` and `--post-sha256`. Add `--append --controller-url URL --devices-connected --motor-disconnected --stream-capture DIR --stream-evidence DIR --stream-bindings-sha256 SHA256`, specifying the capture session and output directories in that order. Registration rechecks originals under the journal lock and verifies a new boot, empty command list, initial five outputs OFF and IDLE twice within four seconds, with a control release check between reads. Do not use `--powered-idle-boot`. The original `outcome_unknown` and the ban on retransmission remain in effect.

A separate maintenance path covers a V6 M4 descent locked as `outcome_unknown/output_unconfirmed` with only zero writes throughout its output window. Compare the raw command record, continuous output history and five outputs OFF on the same boot immediately after DISARM and just before reboot. After `verify_m4_before` succeeds, keep motor power disconnected, verify a fresh V2 boot and pass `m4_before` to `append_maintenance`. Any nonzero write or missing entry disqualifies this path. The unresolved row and general execution lock remain in place. Maintenance does not authorize a retry or motion.

If a status lookup times out while waiting for response headers during a V2 M3 pulse or an M2 upward pulse (requested PWM +178, 1200 ms), the host may retain an unresolved row. Include the matching execution log entry as `hostAction` and the immediate post-DISARM snapshot as `afterDisarm` in the final pre-reboot evidence. Both cancellation receipts must agree with the terminal record on the same boot, the full output history and all five outputs off. The host keeps the original unresolved row and does not infer missing cancellation timing. General execution stays blocked. Only new V2 proposals on the verified replacement boot may be reviewed.

For a V2 M3 descent (requested PWM +178, 1100 ms), the same cancellation checks apply when the second or a later lookup exceeds the 160 ms total budget after the body has been read (`over_budget/validate`). At least one post-acknowledgment camera pair must be associated with this command. The late response cannot guide motion. The failure label does not identify which part of the lookup caused the delay.

If the first M2 ascent lookup failed before the executor used any new pair, include both admission pairs followed by both late pairs in `captureDecisions`. Dispatch and cancellation history, image identities, timestamps and outputs must agree. Late pairs serve only as maintenance evidence.

A late cancellation request still ends the V2 session. A new session may count the pulse as complete only when the full planned duration elapsed between the acceptance receipt and the cancellation request on the same host clock, and the controller recorded normal timer completion and contiguous OFF writes for all five axes. Applied cancellations and uncertain replies remain blocked.

If the pulse timer wins a planned stop race, the matching response must include both `cancelApplied=false` and `completed/duration_elapsed`. The stop is recorded as unapplied. Driver history, five outputs OFF, observation deadlines, two fresh stationary pairs and observed progress are still required. For a previously unresolved pulse, two matching same-boot checks of timer completion and output history are retained separately from the original row. Missing or contradictory evidence blocks continuation.

On the standard V2 build, reload the embedded control page and press ARM to use the motor buttons, joystick and joint buttons. Manual and autonomous percentages both use a scale of 255. Manual commands require authentication and a 750 ms renewable lease. Their output records use ordinal zero. Wired teleoperation remains disabled.

Each ARM session uses one control path. A manual start during an autonomous movement cancels the movement and rejects manual output. STOP and DISARM remain available. After manual use, DISARM and call [`append_manual_checkpoint`](learning/m3_sequence_maintenance.py) on the host to verify continuous output history and five outputs OFF on the same boot before switching to autonomous control. Missing history blocks re-entry. Use fresh images and separate authorization for the next run.

The original tabletop experiment limits M1 closure to one pulse at −153 PWM for up to 1500 ms with the dedicated identifier and capability `c105e001`. The host journal blocks another close even after reboot. Reset requires a 1500 ms opening command that reached +153 PWM, timer expiry and five verified outputs OFF. This evidence alone cannot establish physical opening or grasp.

An opening timer may expire before a planned stop takes effect. This counts as a completed opening output only with explicit evidence that the stop was not applied, consistent request and response times on the same clock, +153 PWM and five outputs OFF. An applied early stop, cancellation or ambiguous response cannot clear the lock.

The new `seq-v2-c105e002` close requires V2 capability `graspRamp=c105e002`. Each PWM change is at most 10 with at least 35 ms after each completed write. The original autonomous close and autonomous opening retain 50 ms. Both experimental close formats share the output ceiling, deadline, release criteria and repeat lock. With no injected delay the [virtual clock](tests/test_bounded_shoulder_native.py) measured 525 ms from −10 to −153, down from 750 ms. Actual jaw travel requires visual verification.

Use a separate V2 plan for the [tabletop trial](learning/table_grip.py) with the object supported by the table. Omit `jointTiming` and set `maxActions` to 1. Specify `action`, `tableSupported=true`, the stationary `openReference` and `shoulderDeg`, and the opening `release` profile in `tableGrip`. Register only the selected `grip_profile` in `profiles`. Closing requires two available command slots and two fresh image pairs showing alignment, clearance at both jaws and two adjacent columns of external overlap at three brightness thresholds. Brake as contours approach and cancel on observation loss or reversal. Wait at least 600 ms after all five outputs turn OFF. Both new pairs must show three-column overlap, close contours on both sides and a demonstrated holding geometry to report `grasp_candidate`. Force and lifting remain unverified. There is no automatic lift or retry. A separate opening plan requires a verified `closeId` from the same boot. `table_released_close_locked` indicates visual release while another closure remains blocked. [Simulated tests](tests/test_table_grip.py) cover this path. Physical V2 grasping is unverified.

During a single close, the [extended search](tests/test_closing_jaw.py) checks for a jaw tip below the original range in the external view. The forearm and jaw markers must identify the same tip. Both views must show a stationary object, and both near contours must move with the external jaw. Once the extended search takes over, reverting to the original detector or sustained motion in only one view blocks continuation. Replay confirmed tracking and preserved the earlier braking frame. A physical close using this detector remains unverified.

A [partial release](learning/partial_release.py) plan can address a cancelled single close that only partly narrowed the jaws. It permits only the first command on a fresh boot immediately after maintenance with motor power disconnected. Set `taskInstruction` to the full Korean text of [`PARTIAL_RELEASE`](learning/instruction_guard.py). This instruction and the cancellation recovery plan require each other and allow opening only. In a single tabletop opening plan, supply the cancelled `closeId` and use the final admission observation as `openReference`. Include the prior boot, maintenance and journal hashes, cancellation receipt, two admission pairs, two settled pairs and before/after capture snapshots in `tableGrip.cancelledClose`. Use source-verified evidence in the format of the [test fixture](tests/test_partial_release.py). Two fresh pairs must match the partial pose and stationary object with at least 20 px remaining to the original opening. Compare both contours with external tip motion and request braking within 6 px of the original gap. Further travel after braking has no verified bound. Reversal checks continue after output OFF. `table_released_close_locked` means visual separation was observed but the full release output requirement was unmet. The reclose lock remains in force with no automatic opening or closing retry. Validation used simulated maintenance and reversed close footage. In one physical trial, the gap increased by 21.97 px before settling after cancellation due to conflicting progress estimates. A complete opening and reclose remain unverified.

For a partial release timing comparison, set `sideSampleFps=16` with `--observe` only. Use the HTTP gripper camera, disk recording, `poseAwareCandidates=true`, `ackAlignedGripperCapture=true` and a duration of 2–40 seconds. After OFF verification, both external timestamp bounds must fall within the gripper request-to-receipt interval. The wait for a new external frame is capped at 125 ms and ends by observation expiry or recording end. `release-pairing.jsonl` records matches and misses. Matched pairs retain the policy proposal in `timingProposal` and always yield a hold. This comparison does not establish simultaneous optical exposure. Exclude it from control and training.

If both closing and partial opening were cancelled and a manual close and open followed disconnected maintenance, use the [recovery review](tools/review_v2_grip_recovery.py). Run `python3 -m tools.review_v2_grip_recovery --journal "$JOURNAL" --cancelled-plan "$PLAN"` with the existing private journal and the cancelled partial opening plan. Manual output cannot establish a normal opening. Without new observations after manual operation the review holds with `fresh_post_manual_observations_required`.

Use source-verified observations from the same maintenance boot in the JSON format of the [test fixture](tests/test_v2_grip_recovery.py). Supply stationary checks and two new pairs after manual operation via `--before`. Supply the separate opening receipt, observations during motion and two new settled pairs via `--release`. Exit status 0 requires both normal opening output and visual clearance. The tool sends no commands and cannot clear the lock. Physical recovery remains unverified.

The separate [tabletop realignment plan](learning/table_regrip.py) uses `action=release_align_close`, `maxActions=6` and `regrip_profiles()`. Opening requires an empty new boot, matching maintenance and journal digests, the last completed closure on the previous boot and two stable image pairs matching the closed reference. Opening must reach +153, finish on its timer and show actual separation. After each five-axis OFF and visual settling check, the plan can raise M2 and then lower M3 up to twice each as needed. Rotation is excluded. Both tabletop plans limit pre-close center error to 4.25 px and contour distance imbalance to 10 px. Realignment allows one closure and uses the previous gap change from braking observation to rest to set the brake margin. [Simulated tests](tests/test_table_regrip.py) passed. Physical realignment and grasping remain unverified.

During opening, the four object edges in each view must remain within 2 px of their starting positions. Check both jaw clearances and side depth for reversal. Crossing from within 8 px of center to outside that band requires a gap increase over 2 px and a center change within 2 px of the start. Alignment and closing limits stay unchanged. When the first opening in the boot following a completed closure was cancelled, a separate plan after another verified boot and maintenance check can specify the cancelled `bootId`, `commandId` and last observation `lastFeatures` in `tableGrip.interruptedRelease`. Two fresh stable pairs must show the object in place, at least 20 px of opening already achieved and at least 20 px of remaining room before starting with opening. There is no automatic retry.

If the first command on the same boot completed an opening with no later output, a separate plan may supply the opening `commandId`, starting observation `start` and settled observation `settled` in `tableGrip.completedRelease`. Include the opening in the journal digest. Use `regrip_profiles(released=True)` and `maxActions=5`. Opening is excluded and only M2 raising can start the sequence. At selection and dispatch, two fresh pairs must confirm a stationary object, clearance on both sides, a gap increase of at least 20 px since opening began and agreement with the settled pose. Only withdrawal uses the open jaw's settled lateral position as its limit. M3 descent and closure retain the original lateral range and applicable centering and overlap checks.

For [replanning after each stop](learning/regrip_path.py), add `tableGrip.alignmentPath` to the same plan. Use an empty array immediately after a verified opening. To resume after withdrawal or reentry, include up to four consecutive steps in chronological order with `commandId`, `label`, `start` and `settled`. Include all steps in the journal digest. The same boot, ordered commands and outputs, planned stops, all five outputs off, observed motion and current pose must agree. M2 raising and M3 descent share four adjustments. The last slot is reserved for closing. Withdrawal is observed up to 35 px above the top edge while both jaws and tip depth remain tracked. After each stop, the policy accounts separately for the remaining distance to a depth of 70 px and a 21 px lateral shift seen during a prior near descent. This observation does not bound physical travel. A larger observed M3 lateral cost per unit depth raises the cost used for comparison with cumulative M2 withdrawal. Unproductive cycles, unstable observations or insufficient clearance block further motion. Closure checks, output and duration limits remain unchanged. Checks used simulated paths and recorded images. Physical reentry and grasping under this policy remain unverified.

The [route with shoulder descent](learning/table_depth.py) resumes the verified release and adjustments on a fresh boot immediately after maintenance. Set `tableGrip.depthRoute` with the previous boot and final output cursor (`releaseBoot`, `releaseCursor`), the new `maintenanceSha256` and consecutive M4 `samples`. Each sample contains the command ID as `source` and two settled pairs of image features each in `before` and `after`. Include one to eight previous adjustments. The new boot must have no commands. Add `depth_profile()` for `shoulder/down` to `regrip_profiles(released=True)` and set `maxActions` to 9. Allow up to four M4 descents and one correction sequence of up to three M2 raises and one M3 descent. Each M4 target is within 1° of the current angle. Two settled pairs update observed depth, centering and lateral clearance after each stop. Larger deviations observed on descent carry across other joint movements. M1 can close once only after alignment and overlap checks pass. Opening and lifting are excluded. Checks used recordings and simulation. Physical grasping remains unverified.

To resume after one confirmed M4 planned stop, add one sample in the same format as `depthRoute.settledDescent` and set `shoulderDeg` to the settled angle. A new maintenance record and an empty boot are required. Checks cover the last target and output, all five axes off, intervening journal snapshots and angles, and the current scene. Previous power reports cannot authorize execution. Observed center drift and remaining depth determine whether the wrist must rise first. This route reviews M4 braking 350 ms after acknowledgement without extending for low visual motion. Missing or invalid observations cause cancellation. The review time does not guarantee the timing of output cutoff or mechanical rest. An overshoot beyond 0.4° blocks further commands in the session. Checks used recordings and simulation. Physical grasping remains unverified.

M4 uses a scale of 255. Lowering cuts output within 650 ms. Reaching target requires 600 ms of settling within the original command deadline. The [virtual clock tests](tests/test_bounded_shoulder_native.py) used 1,500 ms per leg, three friction levels, four velocity decay constants, two sensor phases and two initial raw readings. Simulated round trips at 80% up and 60% down passed in 10/48 cases at 1°, 0/48 at 2°, 4/48 at 3° and 1/48 at 4°. These trials exclude physical load, transport latency and vision. [Release replay](learning/postclose_cycle.py) rejects a planned stop as evidence of a settled return under load. Autonomous approach keeps gripper closure disabled.

[Pre-release assessment (Korean)](docs/relative-action-selection.md#하강-후-열기-전에-알-수-있는-것) found that the object appeared at table height in three of seven recorded manual M4 lowering windows and above it in one. Three lacked a valid reference. Load transfer remained unverified in all seven. Replay through lowering returns `action=hold` even when the model proposes opening. The assumption of table support applies only to simulation. The separate V2 tabletop opening still requires the original closure history and execution checks.

In a separate manual M3 demonstration, [closed-jaw detection (Korean)](docs/relative-action-selection.md#닫힌-집게의-양쪽-턱을-확인한-방법) confirmed proximity to both jaws and overlap in the external view in 2 frame pairs before lifting, 28 while raised and 20 after returning to table height. Replay uses one observer version per episode (v3, v5 or v6). [Distinguishing the center mount (Korean)](docs/relative-action-selection.md#집게-위-카메라에서-중앙-지지대를-구별한-결과) increased readable gripper frames from 591/1,040 to 1,039/1,040 in two development trials. Both pre-lift decisions stayed the same. Automatic release remains on hold.

The [time-ordered replay (Korean)](docs/relative-action-selection.md#m3-수동-하강의-시간순-판정) used 26 raised pairs whose stop confirmations arrived before the next output. The first descent was followed by a pause of 1.038 s. After the second descent the object was back at its table position and the M4 angle had changed by 0.26°. One pair during lifting lacked verified jaw overlap in the external view. The time of load transfer remains unknown.

In a separate [three-cycle measurement under one grasp (Korean)](docs/relative-action-selection.md#같은-파지에서-세-번-비교한-공중과-탁상-안착), the median reported M4 angle changed by +0.35°, +0.09° and +0.17° from the raised to the resting position. The third raised interval was too short, and 78 of 91 pairs after the third descent lacked verified jaw overlap in the external view. These three comparisons under one grasp did not establish load transfer or an automatic release criterion.

After [revising marker and overlap detection (Korean)](docs/relative-action-selection.md#닫힌-턱의-표식과-투영-깊이-재검증), replay verified jaw overlap in all 91 pairs from the same final return. The third raised interval remains too short.

[Initial replay combining both views with M4 (Korean)](docs/relative-action-selection.md#두-영상과-m4로-하중-이전-후보-판정) flagged the first two returns under one grasp as possible load transfers. The second had a gap of just one raw M4 count between ranges. The third raised interval was too short, and relative positions in the gripper view overlapped in the earlier single demonstration. Support remains unknown and automatic release is disabled in all four cases.

[Two new manual trials (Korean)](docs/relative-action-selection.md#새-파지에서-높이-들기와-탁상-직전-및-안착-비교) yielded one dropped object and one observation of all three states. Both trials had two separate closing intervals, so the frozen replay stopped at input validation. In the second trial the external view showed bottom-edge rises of +134px when raised, +16px just above the table and −1px when set down. Relative position ranges in the gripper view overlapped, and a one-count M4 difference also occurred at rest. Load transfer remains unverified.

Replaying the same trials with [split closing and pre-lift checks in v3 (Korean)](docs/relative-action-selection.md#분할-닫기와-들기-전-판단) resulted in a hold for the dropped object (0/56 pairs passed the jaw checks) and a lift candidate for the retained object (30/30). Both trials informed development. A candidate cannot drive the motors.

[The V2 post-close check (Korean)](docs/relative-action-selection.md#v2-닫기-종료와-모의-들기-전-검사) records its verdict in `pre-lift.json`. It checks all five outputs and M4 drift across two fresh image pairs and retains intervening observation failures. The v6 observer runs only after a verified close in the V2 control path. All 30 pairs in the retained demonstration yielded features, but the object moved beyond the table alignment tolerance. Execution ends at `grasp_candidate` on success. The approach-to-retreat test used simulated table support.

[Table return assessment (Korean)](docs/relative-action-selection.md#닫는-동안-이동한-물체의-탁상-복귀-판정) kept the original table height and used the verified post-close horizontal reference. The retained object's final horizontal offset changed from 16px to 0.5px. The external view distinguished both raised intervals from the final table height. The open-gripper visibility check blocked the combined assessment. Relative position ranges also overlapped in the gripper view, and the M4 readings had a gap.

[Replay v4 accounts for M4 variation before lifting (Korean)](docs/relative-action-selection.md#들기-전-m4-변동을-반영한-하중-이전-후보). Only the first of three returns under the same grasp remained a candidate. The second changed by one count, also observed at rest. The third raised interval was too short. Physical support and automatic release remain unverified.

The M3 replay tool's [manual opening check (Korean)](docs/relative-action-selection.md#탁상-복귀-뒤-수동-m1-열기-대조) uses `--manual-opening` to assess images after the first M1 opening separately. In one demonstration recorded before the opening ramp change, eight stationary pairs passed the visual release checks. The pre-opening load assessment stays unchanged and automatic release remains blocked.

### Sequential approach with the earlier dual-view model

Build with `pio run -e esp32dev_dual_view_sequence`. In the [dual-view runner](tools/run_dual_view_policy.py) plan, set `controllerProfile` to `dual_view_sequence_v1`, specify `responsePolicy`, and set both `poseAwareCandidates` and `asyncActionLookup` to `true`. This version supports only PWM +95 for 550 ms on elbow descent. This conflicts with ordinary autonomous limits, so the runner blocks plans registering that direction and never switches profiles automatically. In the historical test the controller schedules cutoff at 540 ms. Completion requires ten rising outputs and recorded stops on all five axes within 550 ms.

Manual wrist raising for initial positioning is optional. It requires the controller to report `wristSetupWindow: true` and uses one setup ID per boot. The controller schedules cutoff at 790 ms for PWM +120. Completion requires 12 ramp writes and all five outputs off within 800 ms. The model does not select this setup command automatically. Only virtual clock tests have been run. Actual wrist position and clearance require separate checks.

The controller retains up to 32 command IDs per boot. Repeating the same ID and payload only returns the record. All five outputs must be off before the next command. A deadline overrun or unknown outcome blocks further actions for that boot. Failed commands are never retried automatically. Gripper closure remains blocked. [Simulated clock tests](tests/test_dual_view_sequence.py) cover software behavior. Electrical cutoff and physical joint stopping under power remain unverified.

In one powered development run on 2026-12-16, the model selected three elbow descents. The previous firmware completed two in 541 ms and 540 ms. On the third, M3 first recorded zero at 540 ms, all five stops were logged at 555 ms, and the action timed out at 556 ms. Closure and lift did not run. The revised loop also checks for M3 cutoff immediately before serial, Wi-Fi and HTTP processing. A simulated clock test adds a 15 ms I/O delay just after cutoff. The cause of the hardware delay and powered performance of the revision remain unverified. If cutoff occurs during I/O, the full stop can still be late.

At a pulse deadline, the ordinary dual-view timer records pending control commands or manual intervention as `cancelled/operator_override` and loss of motion clearance as `cancelled/state_changed`. Cancellations retain the actual end time and any overrun. A pending light command alone leaves the outcome unchanged. This change was verified with a simulated clock. The hardware results above predate the change.

### Optional M4 motion recording

Build with `pio run -e esp32dev_m4_motion_trace`. Recording is disabled in the default and standard dual-view builds. The sequence controller retains its output limits, corrections and deadlines. RAM holds the latest accepted M4 action only. The recorder uses existing readings through the first sample at least 600 ms after the final PWM transition to zero. It adds no wait to completion or subsequent actions.

Once recording ends and the controller is `IDLE` with outputs off, request `GET /m4_motion_trace?bootId=<bootId>&commandId=<commandId>&offset=0`. Advance `offset` by the number of points returned (up to 32) until reaching `count`. Match the boot ID, command ID and `ordinal` on every page against `/actions`. Times are elapsed milliseconds from `startedAtMs`.

- Each entry in `pulses` gives [first nonzero PWM write, first zero write, whether the deadline guard cut output], including corrections. Electrical cutoff and mechanical stopping times require separate physical measurements.
- Each entry in `points` gives [sensor poll start, control loop observation time, angle (°), one-interval velocity (°/s), four-interval velocity (°/s)]. Velocities use actual poll intervals at retrieval. An interval outside 10–30 ms or a four-interval span outside 60–100 ms yields `null` for the affected estimate. Use only samples observed before cutoff for pre-cut velocity.
- `complete` describes observation coverage. Check the action record for success and deadlines. Exclude records with missing output intervals, sensor faults, gaps over 30 ms, timing errors, storage overflow or intervening output from another action. Only [simulated clock tests](tests/test_bounded_shoulder_native.py) have been run. Device timing and inertia prediction remain unverified.

## Builds

ESP32 uses PlatformIO. Host tests require Python, NumPy, Pillow, OpenCV and Node.js (CI: Python 3.12 and Node.js 22). Native C++ checks require a C++ compiler and are skipped when it is unavailable. Replace `<...>` placeholders with installation-specific values. Run these commands from the repository root.

```sh
python3 -m venv .local/venv
.local/venv/bin/python -m pip install numpy Pillow opencv-python-headless
```

### Checks without hardware

The checks below use simulated or saved inputs. Activate the environment above and run the checks you need.

```sh
. .local/venv/bin/activate

# Exercise the shoulder controller and motor driver under simulated loads
python3 -m unittest discover -s tests -p 'test_shoulder_dynamics_native.py'

# Handle teleoperation renewals arriving after a stop
python3 -m unittest discover -s tests -p 'test_manual_control_lease_native.py'

# Check jaw opening, object position and post-output timestamps on synthetic observations
python3 -m unittest discover -s tests -p 'test_whole_arm_release.py'

# Verify that pre-lift evidence cannot count as a completed cycle
python3 -m unittest discover -s tests -p 'test_table_cycle_audit.py'

# Hold out the evaluation episode and compare baselines on synthetic wrist descents
python3 -m unittest tests.test_stationary_action_outcome.OutcomeTests.test_grouped_comparison_keeps_baselines_on_the_same_examples
```

Optional PyTorch checks may skip if dependencies are missing.

[Operations CI](https://github.com/ParkJsoo/motionbrain/actions/workflows/ops.yml) · [PlatformIO CI](https://github.com/ParkJsoo/motionbrain/actions/workflows/platformio.yml) · [ROS 2 CI](https://github.com/ParkJsoo/motionbrain/actions/workflows/ros2.yml)

### Full suite and firmware builds

```sh
.local/venv/bin/python -m unittest discover -s tests
pio run
pio run -e esp32dev_whole_arm_policy
pio run -d firmware/esp32cam
```

For wired gripper-camera capture, build the camera app with `pio run -d firmware/esp32cam -e esp32cam_wired_capture` and install `pyserial` in the host environment. In the dual-view policy plan, set `gripperSerial.port` to the serial device path and `gripperSerial.hardwareMac` to the camera’s Wi-Fi MAC as 12 lowercase hex digits without separators. Set `gripperBootId` to the current boot ID from the camera’s `/status` endpoint. The host checks both identifiers at 460800 baud and verifies the CRC of each JPEG captured after its request. The camera reports completed wired transfers in `wiredCaptureCompleted`. The policy trace records which pairs it used before expiry.

For an adapter that reboots the camera when USB opens, have the relay keep the physical port open exclusively and confirm that video has resumed. To use the relay's pseudo-terminal (PTY), keep the physical device path in `gripperSerial.port`. Set `gripperSerial.retainedPty.path` to the PTY path, `device` to its device number (`os.stat(path).st_rdev`), and `boot` to the boot ID observed after opening USB. Set `gripperBootId` to the same value. The physical USB link runs at 460800 baud and the PTY uses a nominal 9600 baud.

To keep the port open across trials, verify the device path and adapter, then use `learning.retained_gripper.retain_camera(config, store, status, relay)` as a context manager. Pass only the physical port and MAC in `config`. The `status(store, name)` callback checks and records camera settings and health within a deadline. The `relay(device, boot, store, name)` context manager supplies a dedicated PTY per trial. Startup accepts up to two power-on reset indications before the server is ready. Watchdog, brownout and post-ready resets block use.

For each authorized capture session, enter `link.session(trial_store, scene)` on the same thread and update the plan with the returned `gripperBootId` and `gripperSerial`. Two consecutive status responses and one new wired JPEG verify the link. The test frame is excluded from control. Only the PTY closes between trials. Connection errors do not trigger automatic reopening. Each trial still requires its own motion authorization, fresh observations and output checks. This path has been tested with a simulated camera and PTYs.

If a fresh visual check blocks the first proposal before transmission, confirm DISARM and call `verify_unsent_session(rows, history_sha256, before, after, actions)` inside the session. It checks the prior journal digest, one new unsent record, unchanged boot and output history, and IDLE with all five outputs off at both boundaries. Let verification errors propagate out of the session. The USB connection stays open only if the final camera checks also pass. The unsent ID remains in the journal and is never retried automatically.

The STM32 project is under `firmware/stm32/MotionBrainSensor/`. Configure local STM32CubeIDE and build with `tools/stm32_build.sh`. Upload helpers are separate from building.

In a ROS2 Jazzy environment:

```sh
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --packages-select motionbrain_msgs motionbrain_control motionbrain_hardware_interface motionbrain_mission motionbrain_ros_bridge motionbrain_description motionbrain_ros2_control_mock
source install/setup.bash
colcon test --packages-select motionbrain_msgs motionbrain_control motionbrain_hardware_interface motionbrain_mission motionbrain_ros_bridge motionbrain_description motionbrain_ros2_control_mock
colcon test-result --verbose
```

Dependencies are listed in [ROS2 CI](.github/workflows/ros2.yml); firmware/Python checks are defined in [PlatformIO CI](.github/workflows/platformio.yml).

## Source synchronization and device application

Check the host/Pi repository commit, code loaded by running services, and firmware installed on each board separately. A Pi Git HEAD matching main does not establish that services were restarted or firmware was uploaded.

Before synchronizing sources, check for a clean working tree and review remote changes, then apply a fast-forward only. Preserve local changes or divergent history and investigate them first.

```sh
git status --short --branch
git fetch origin
git merge --ff-only origin/main
```

Decide whether services need updating by comparing executable files, dependencies and units between the old and new commits. Review `tools/raspi/`, `deploy/`, `web/`, relevant `learning/` modules and `ros2_ws/` together. If the runtime path has not changed, repository synchronization alone does not require a service restart. Preserve environment files, local models and raw data separately; firmware builds and uploads are also separate operations.

## Pi service configuration

Use the installation's current hostname rather than a fixed DHCP address. `tools/raspi/check_pi_ssh_target.py` checks the SSH target and connectivity. `tools/raspi/discover_device_url.py` discovers ESP32 HTTP services, not Pi SSH.

```sh
python3 tools/raspi/check_pi_ssh_target.py
```

Review the [systemd examples](deploy/systemd/) before installing on Pi. The installer copies units/environment examples and calls `daemon-reload`; it does not automatically enable services.

```sh
tools/raspi/install_systemd_units.sh
```

The installer uses the environment filenames in the table below. It preserves existing files; if only a legacy `motionbrain-*.env` file exists, it copies its contents to the correct name and retains the old file. `.env.example` files are refreshed from the current templates. Configure device URLs, model paths and tokens, then enable only the required services. Set installer variables `MOTIONBRAIN_REPO` and `MOTIONBRAIN_SERVICE_USER` for another checkout/account.

| Service | Environment file | Purpose |
| --- | --- | --- |
| `motionbrain-perception.service` | `/etc/motionbrain/perception.env` | Camera acquisition/perception API |
| `motionbrain-dashboard.service` | `/etc/motionbrain/dashboard.env` | UI and controller proxy |
| `motionbrain-ros-bridge.service` | `/etc/motionbrain/ros-bridge.env` | ROS2 state/message bridge |

```sh
sudo systemctl enable --now motionbrain-perception.service
sudo systemctl enable --now motionbrain-dashboard.service
sudo systemctl enable --now motionbrain-ros-bridge.service
```

Environment directory/file modes are `750`/`640`. Keep actual tokens out of the repository, logs and screenshots. The dashboard binds to `127.0.0.1` by default. LAN exposure requires separate dashboard and controller authentication. ESP32 `/stream` is disabled; use `/capture` or Pi tracked images. The example CAM profile is QVGA / JPEG quality 15; inspect the actual configuration in each environment.

## Health checks and diagnostics

```sh
CHECK_SERVICE=1 tools/raspi/check_dashboard_health.sh
CHECK_SERVICE=1 tools/raspi/check_ros_bridge_health.sh
journalctl -u motionbrain-ros-bridge.service -n 100 --no-pager
```

To inspect the dashboard while devices are intentionally powered off, use the following. It accepts structured `degraded` responses and is not a motion-readiness check.

```sh
ALLOW_DASHBOARD_DEGRADED=1 CHECK_SERVICE=1 tools/raspi/check_dashboard_health.sh
```

ROS2 health checks allow some `WARN` diagnostics by default. Inspect sensor/feedback readiness separately before motion. The bridge check also tests physical routine rejection by default; successful status queries are distinct from physical execution readiness.

Record a controller HTTP failure:

```sh
python3 tools/diagnose_controller_http.py --target 'http://<controller-host>' --output '.local/http-diagnostic/<new-session>'
```

The tool sends at most four sequential GETs (`/status`, `/sequence`, `/actions`, `/action_outputs`) without retries. Acceptance is 0.8s per request, diagnostic collection timeout is 2s, and session budget is 12s. It checks motors OFF, empty queue and matching boot IDs, not electrical stopping or long-term reliability. [Correction and residual timeouts (Korean)](docs/evidence/2026-10-17-idle-http-client.md)

STA connection and reconnection disable ESP32 modem sleep to avoid power-save waits during sensor queries. `/status` reports the driver-read `network.stationPowerSave` as `none`, `min_modem`, `max_modem`, `not_station`, or `unknown`. Failure logs a warning without blocking the connection. Even `none` does not guarantee collection within 20ms; continue checking each request. AP behavior and sensor polling intervals are unchanged. [Finite latency measurement (Korean)](docs/mac-direct-camera.md)

## Command states and recovery

The M4 executor stores a durable journal at `$XDG_STATE_HOME/motionbrain/m4_commands.sqlite3`, defaulting to `~/.local/state/motionbrain/m4_commands.sqlite3`. Use one executor/journal per controller. Duplicate ownership of the same file is blocked; different hosts/paths are outside that protection.

`accepted` means acknowledgment, not arrival. `forwarded` means an attempted or potentially attempted dispatch before interruption. `outcome_unknown` blocks new confirmations. Do not bypass uncertainty by deleting the journal, selecting a new path or automatically rebooting. Duplicate IDs are not resent. `/motionbrain/m4_write_result` reads stored results without contacting the controller.

Experimental `/actions` and the legacy M4 `/shoulder` executor are separate paths. `/actions` is disabled by default; physical activation and collection integration remain incomplete. See the [action/data contract (Korean)](docs/data-pipeline.md).

## Raw archives and training data

Closed manual-collection sessions can be converted using the [FFV1 lossless archive and restore procedure (Korean)](docs/manual-data-collection.md). Full restoration and original compressed-file byte hashes are verified before pruning. Restore only the needed sessions to their original paths before existing replay or training tools read archived frames. An archive on the same disk is not an external backup.

A separate [relative-state path (Korean)](docs/relative-action-selection.md) reaudits and trains manual gripper-camera annotations under separate joint and pose contracts, with frozen-model evaluation/query support. This is distinct from M4 sensor-label conversion and automatic perception. The [bounded positioning/close core and observation adapter (Korean)](docs/model-grasp-trial.md) require injected execution/observation adapters and do not provide a physical execution CLI. Physical learned grasping/lifting through that core remain unverified.

```sh
python3 tools/archive_hardware_demo.py '.local/<source-phase>' 'datasets/<new-archive>' --observation placed
```

The archive tool does not contact devices. It copies plans, results, after-images and optional camera receipts to a new destination, checks SHA-256 and durable writes, and leaves sources unchanged. Image suffixes must match actual PNG/JPEG content.

`archiveComplete` means copying finished, not task success. Observation snapshots are not synchronized action frames; image/anchor/source-persistence checks remain `unknown`. `trainingEligible` and `controlEligible` remain false. Offline copy speed cannot establish acquisition-time compliance. Keep raw images, receipts and execution records in ignored `.local/` or `datasets/`, outside Git.

The separate `esp32cam_register_diag` build observes 34 raw OV2640 registers at most three times. Sensor/DMA initialization occurs internally, but there are no image requests or exports and no automatic retry after failure or expiry. A host runner can observe USB power connection for an already installed diagnostic app. It keeps the UART connection through readiness and HTTP collection without uploading firmware or issuing an explicit reset pulse. Both physical attempts on 2026-10-18 failed to complete the diagnostic (0/2). The first stopped at the UART handoff boundary; in the second, the OV2640-only guard rejected driver PID `0x3660` (OV3660) before any additional diagnostic SCCB access. Actual exposure bounds remain unverified, and that diagnostic yielded zero training-eligible physical action transitions. [Finite register diagnostic (Korean)](docs/ov2640-register-diagnostic.md)

[Training/evaluation reproduction (Korean)](docs/data-pipeline.md) · [Mac camera instrumentation (Korean)](docs/mac-direct-camera.md) · [ROS2 hardware interface](ros2_ws/src/motionbrain_hardware_interface/README.en.md)

## Automatic UI recovery after IP changes

Both the controller and Pi must be deployed with a version containing this feature. Merging or pushing source does not update running devices.

On a fresh installation, starting only the three services does not enable periodic rediscovery. Review addresses, tokens and camera settings in `/etc/motionbrain/dashboard.env` and `perception.env`, then enable the timer separately on the Pi. Timer runs discover devices, apply the camera profile by default, and restart affected services when needed.

```sh
sudo systemctl enable --now motionbrain-dashboard-reconcile.timer
systemctl status motionbrain-dashboard-reconcile.timer --no-pager
systemctl list-timers motionbrain-dashboard-reconcile.timer --all
```

- The existing Pi `motionbrain-dashboard-reconcile.timer` rediscovers devices approximately every 60 seconds. It restarts affected services when addresses change and publishes a healthy dashboard endpoint to the controller. Unchanged configurations also renew the publication.
- Publication uses the existing `MOTIONBRAIN_HTTP_TOKEN` to authenticate `POST /vision_endpoint?port=8765`. The host comes from the authenticated TCP peer's private IPv4 address, not an arbitrary supplied URL. The RAM-only lease expires after 180 seconds and does not change controller state or motor outputs. Tokens are absent from URLs and discovery responses.
- The controller UI reads `GET /vision_endpoint` and dashboard `/api/discovery` to recover Pi and camera addresses. Legacy saved IPs become automatic-mode hints. New addresses entered through `CAM` or `API` remain manual overrides; `AUTO` restores automatic discovery. Discovery does not convert a single snapshot into continuous capture.
- After repeated connection failures, the dashboard searches its remembered controller address and `motionbrain.local` for the new Pi endpoint. It verifies the dashboard identity before navigation and never transfers tokens, URL fragments, or commands, or replays commands. A new origin requires re-entering the dashboard control token.
- Discovery requests have a two-second timeout; image requests have a six-second watchdog. Recovery requests do not overlap. Hidden tabs issue no new image/discovery requests. Video connection and `NO TARGET`/detection errors are displayed separately.
- The perception live-image endpoint returns HTTP 503 (`no_fresh_frame`) once the original receive time exceeds `stale_seconds` on the monotonic clock. The dashboard propagates this as HTTP 502, clears the old image, and displays reconnecting until a fresh frame arrives. Historical evidence requested with an explicit `frameId` remains readable until cache eviction; that response does not establish a live connection or control eligibility. Display freshness for images without source metadata is based on host receipt time.

Recovery requires **a reachable controller address or working Pi hostname resolution**. If every device IP changes and all hostname resolution fails, a browser cannot locate the new network addresses. Restore networking/mDNS or enter a current address. The supported scope is a private IPv4 LAN with one MotionBrain setup, not IPv6-only networks, public proxies, or automatic selection among identically named devices. Service startup and discovery intervals mean recovery is not instantaneous.

Run software verification with `python3 -m unittest discover -s tests`. Browser recovery tests require Node.js and use mocked HTTP and virtual timers. They are separate from physical DHCP changes, device reboots, image collection, and motor tests. The existing systemd installer also installs `publish_vision_endpoint.py`, using the existing authentication and timer configuration.

The [separate development-model observation on 2026-11-15 (Korean)](docs/evidence/2026-11-15-prepared-scene-model-grasp-lift-release.md) connects grasping through release after manual preparation, with an upper experiment agent starting and assessing each stage. It does not validate fully autonomous operation through the general CLI or existing integrated core. Reproducing public model and guard tests is distinct from reproducing the physical observation, which used private captures and local orchestration scripts.

## Supervised collection

The [manual joint data collection console (Korean)](docs/manual-data-collection.md) runs on the Mac and records/replays video, commands, actual outputs, and sensors for one selected joint among M1–M5. M4 permits downward motion only, and starting the server does not start capture or motion. This UI's automated sensor-label conversion and delta learning target M4. Selecting every joint does not imply completed measurement or learning for every joint.

Initial read-only checks use bounded startup budgets; a same-server failure before capture or writes may be resolved through the authenticated read-only recovery API. Follow the guide for exact conditions and limits. Recovery preserves the failed record and sends no motion/stop commands; it was checked on a physical startup failure, not as a general cure for HTTP failures.

Models were fixed using 18 M4 downward records across six conditions, then evaluated without refitting on 18 later records. MAE was **0.367°** for the per-command mean, **0.595°** for command-only ridge, and **0.605°** for image-and-command ridge. The coarse image representation provided no demonstrated added predictive value. These are sequential same-day poses after a conditional restart. The four pre-motion stopped batches before the successful 18-record batch, plus initial failures and excluded records, are preserved in the [measurement and evaluation record (Korean)](docs/evidence/2026-11-04-m4-action-prediction.md). Independent generalization, repeated control, and learned-policy grasping remain unverified. Offline candidate comparison accepts a target sensor delta but does not generate an object-approach target automatically.

M1 shaft observation, one-dimensional model collection/evaluation and manual contact probes use the separate [experiment pipeline (Korean)](docs/experiment-pipeline.md). Raw collection and observation/training eligibility remain distinct; selecting a joint in the UI or finishing collection does not validate object contact or grasping.

The earlier [single-joint collection blocks and offline measurement path (Korean)](docs/supervised-action-collection.md) executed and measured 17 of 23 planned M2 actions on 2026-11-03; communication/response failures left six unexecuted before RUN. Those development samples use a settled-endpoint contract and are not automatically mixed with the M4 data above, the older 32 M2 samples, or finite-profile data. New physical execution requires current connection/clearance checks and onsite supervision.
