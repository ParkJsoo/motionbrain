# MotionBrain | Robot control, vision and operations

[한국어](PORTFOLIO.md) · [Project and setup](README.en.md) · [Technical notes (Korean)](docs/README.md)

**Independent project** · I built the firmware, the two-camera prediction pipeline and the web console for a five-axis OWI-535 arm. The shoulder is the only joint with an angle sensor. To understand a failed pick, I need to know what the cameras saw, which command ran and where the arm stopped.

[Motor control](#1-stopping-a-shoulder-that-keeps-moving-after-cutoff) · [Learning](#3-do-images-help-predict-the-outcome-of-the-same-command) · [Vision](#vision-and-inference) · [Physical trials](#4-what-actually-drove-the-arm) · [Operations](#5-tracing-a-command-through-the-web-console) · [Recorded sequences and simulated sorting](#separate-development-experiments)

[![Two views of the arm lifting a pink block, setting it down, opening the jaws and retreating](docs/assets/motionbrain-preview.gif)](docs/assets/motionbrain-90s-en.mp4?raw=true)

MP4 downloads · **[90-second project demo · English captions](docs/assets/motionbrain-90s-en.mp4?raw=true)** · [35.5-second external view · real time](docs/assets/whole-arm-cycle.mp4?raw=true)

*The GIF shows trial 5 at 4× speed from the external and gripper cameras. All six stages ran. The policy chose to end the retreat 1.67° short of the threshold, so the trial failed.*

## 1. Stopping a shoulder that keeps moving after cutoff

I commanded 234° and the controller returned `TARGET_REACHED`. The sensor read **235.37°** once the arm settled. After cutoff the shoulder traveled another 0.88–0.96° on the way up and 1.50–1.59° on the way down.

I introduced direction-specific early cutoff and a 600ms settling interval before reading the AS5600 again. The controller used in that trial limited correction attempts and returned `TARGET_MISSED` if the error persisted. An upward correction fell short under a 23.10g load, so I increased the maximum correction pulse duration from 250ms to 500ms.

The current dual-view sequence V2 controller returns `TARGET_MISSED` without restarting the motor if the settled reading falls outside tolerance.

| Final trial series | Targets reached | Mean absolute error | Maximum absolute error |
| --- | ---: | ---: | ---: |
| No added load | **11/11** | 0.132° | 0.36° |
| 23.10g load | **11/11** | 0.155° | 0.31° |

I compared each target to the settled reading on one fixed shoulder mount in the 230–245° range. I retained the ±0.50° acceptance tolerance and tightened the controller's internal threshold to ±0.40°. The log records failures during tuning separately.

[Failures and fixes](docs/evidence/2026-06-28-m4-shoulder-closed-loop.en.md) · [Controller](src/control/shoulder_angle_controller.cpp) · [Simulated load tests](tests/test_shoulder_dynamics_native.py)

## 2. Preventing a single operation from executing twice

![The robot arm rises during an early teleoperation test](docs/assets/teleoperation.gif)

*The arm rises during an early teleoperation test, shown at actual speed.*

**Teleoperation** generates repeated renewals while a button is held. I checked gesture IDs and sequence numbers so a late renewal could not restart a motor after release. I connected the control code to a simulated clock and logged motor writes to test expired gestures and duplicate requests. [Request handling](src/network/manual_control_lease.cpp) · [C++ regression tests](tests/native/test_manual_control_lease.cpp)

**ROS 2** uses a `ros2_control` hardware plugin to propose a target. A separate executor takes operator confirmation, checks sensor freshness and controller state just before dispatch, and consumes the proposal once.

| Hardware test from the Raspberry Pi | Observation |
| --- | --- |
| Single 250.00° shoulder target | Started at 248.20° and stopped at **249.96°**. Commands to all four other axes stayed at zero |
| Confirm the same proposal again | The executor rejected the consumed proposal |
| Request while idle | The executor blocked dispatch because the controller was disarmed |

This single point was a separate test from the repeated trials above. The plugin exposes five position commands in virtual mode. I verified physical target execution on the shoulder only.

[Plugin](ros2_ws/src/motionbrain_hardware_interface/src/motionbrain_hardware_interface.cpp) · [Coordinates and operating modes](ros2_ws/src/motionbrain_hardware_interface/README.en.md) · [Hardware test](docs/evidence/2026-07-13-m4-physical-ros2-control.en.md)

## 3. Do images help predict the outcome of the same command?

![A manual demonstration in Rerun. The left view shows the arm and object. The right shows both jaws and the object.](docs/assets/rerun-wide-arm-pair.jpg)

I recorded nine whole-arm demonstration sessions. In the first, I grouped 98 renewals into seven button gestures and matched them to motor output. Prediction used **both pre-action images and the intended command**. Actual output timing verified execution, and post-stop images provided the displacement labels. [Demonstration data (Korean)](docs/manual-data-collection.md) · [Part detection and occlusion (Korean)](docs/live-observation.md)

I recorded three shoulder descents in one setup and seven in another under the same command. I trained on one setup and evaluated on the other, then swapped them. The table shows the mean distance between predicted and observed displacement vectors.

| Input or baseline | External camera | Gripper camera |
| --- | ---: | ---: |
| Mean for the command | 4.74px | **1.55px** |
| Planned command and both images | 4.68px | 1.63px |
| Add part visibility, relative position, shoulder angle and planar rotation | **3.23px** | 1.63px |

Adding pose information reduced error in the external view. The command mean performed better in the gripper view. Ten sequential actions from two setups leave grasp performance in new environments untested. [Evaluation and exclusions (Korean)](docs/evidence/2026-11-22-offline-episode-comparison.md)

In a separate elbow experiment, I compared ridge regression with two baselines on the 33 of 37 evaluation actions the model supported. Relative to the command mean, endpoint error fell by 4.49% in the external view and 16.14% in the gripper view. Both fell short of the 20% target. Performance on a fresh setup remains unverified. [Elbow predictions and baselines (Korean)](docs/visual-action-learning.md#팔꿈치-이동-예측과-두-기준선)

**Imitation learning** predicted the joint and direction at button press. I held out one demonstration at a time in a development evaluation. Of 22 actions, 19 had usable inputs. Behavior cloning matched 10 and the most frequent action matched eight. The model proposed closing three times when the operator chose something else. The baseline did so zero times. I have yet to test the behavior cloning model on independent demonstrations. The physical whole-arm trial used a demonstration-pose policy. [Evaluation scope (Korean)](docs/visual-action-learning.md)

### Vision and inference

**Which detections can reach the policy in time?** On 1,766 annotated development frames, the block position matched in 1,417 frames with OpenCV, 1,617 with YOLO and 1,759 with the combined detector. On the 1,330 frames all three detected, OpenCV had the lowest median center error at 0.79 px. I kept the YOLO result as a parallel check. [Position and coverage (Korean)](docs/evidence/2026-12-28-robot-yolo.md#같은-외부-영상에서-기존-opencv와-yolo-비교)

I compared the same 48 saved frames on an Apple M3 Pro. Each row measures a different part of the system.

| Measurement | Median time | Check on the same inputs |
| --- | --- | --- |
| [FastAPI round trip (Korean)](services/vision/README.md#저장-프레임-비교-결과) | Docker CPU 189.0 ms, native Core ML 28.3 ms | Box and block selections agreed on 48/48 frames. Both missed the gripper once |
| [Model call only (Korean)](services/vision/README.md#gpu와-neural-engine을-허용하면-얼마나-빨라지는가) | Reference 5.70 ms, FP16 CPU+GPU 4.99 ms, FP16 CPU+Neural Engine 2.87 ms | Boxes matched on 48/48 frames with GPU enabled and 42/48 with Neural Engine enabled. The latter missed one more gripper |

I kept the service defaults. In a [separate live test (Korean)](docs/evidence/2026-12-28-robot-yolo.md#최적화-전후-실시간-전달률), faster input preparation still left three results late in each session. All 24 on-time results out of 27 after the change agreed with the original choice. The arm stayed still and every choice was elbow down. The detector sent no commands.

**Did a vision-language model use the image?** I asked Qwen2.5-VL 3B and 7B to describe the jaw gaps and block height, then classified the observations with fixed rules. With the measurement descriptions held constant, removing the images left both models' observations and decisions unchanged on all six development pairs. OpenCV rules alone also gave four correct decisions and two abstentions. This comparison provides no evidence for adding the VLM to motor control. [Input comparison (Korean)](docs/visual-action-learning.md#관찰과-상태-판단을-분리한-비교)

<details>
<summary>Earlier comparisons on recorded demonstrations</summary>

- I ran Qwen2.5-VL 3B locally on six image pairs from two other demonstrations. Median request times were 9.68 seconds for full panels and 1.65 seconds for gripper details. Both settings predicted an upright, released object every time, matching just 1/6 labels. [Recorded image comparison (Korean)](docs/visual-action-learning.md#로컬-vlm으로-저장-영상-판독하기)
- I added OpenCV measurements of both jaw clearances and the block’s height relative to a reference. On the same six pairs, the base prompt went from one match to two but missed all four suspended blocks. A simple rule matched four and abstained twice. [Paired comparison (Korean)](docs/visual-action-learning.md#같은-영상을-주고-opencv-측정값만-추가하면-달라지는가)
- On the same six image pairs, Qwen2.5-VL 7B identified three of four suspended blocks when given OpenCV measurements with descriptions of what they meant. It matched four labels overall and missed two. The 3B model abstained on all six under this condition. Across prompts, the median first request per pair after loading took 1.64 seconds for 3B and 2.81 seconds for 7B. [Model comparison (Korean)](docs/visual-action-learning.md#같은-조건에서-3b와-7b-비교)

</details>

## 4. What actually drove the arm?

| Trial | How actions were chosen | Observed result |
| --- | --- | --- |
| [Single wrist target (Korean)](docs/evidence/2026-10-31-first-model-goal-approach.md) | A frozen linear model predicted image-plane orientation for each candidate | One move in a fixed view reduced image-plane goal error from **5.479° to 0.967°** |
| [Joint models for grasping (Korean)](docs/evidence/2026-11-15-prepared-scene-model-grasp-lift-release.md) | Each model compared motion with stopping. A supervising agent switched stages | Three closes, one lift, one lowering and one opening. Images at two points showed the object held aloft |
| [Whole-arm development trials (Korean)](docs/whole-arm-cycle.md) | The host compared both views and the shoulder angle with demonstrations in a preset stage order | In trial five, the shoulder and gripper moved sequentially from approach through release and retreat |

![The block returns to table height and both jaws move clear of it](docs/assets/gripper-release.gif)

*Release in trial 5 at actual speed. The external view shows the block returning to table height. The gripper view shows the gap opening on both sides.*

**Checking release in trial five** · A person prepared the object and starting pose. No joint-button input followed. The host used visual criteria to stop opening, then checked fresh images from both cameras after output ended. Jaw spacing grew by 32.81px and both jaws cleared the object outline. The empty arm retreated, and all five outputs were off at the end. [Release checks](learning/whole_arm_release.py) · [Firmware stages](src/control/whole_arm_service.cpp)

**Completion criterion** · The policy chose to end retreat at 214.98°, which was 1.67° short of the required 216.65°. The trial failed its preset criterion. Object stability over the next three seconds went unobserved. Two of the five trials stopped before motor start and three ran motors. Policy and firmware changes between trials leave the fixed-policy success rate unknown.

In [two separate approach trials (Korean)](docs/evidence/2026-12-02-stationary-approach.md), the policy stopped after moving the wrist. In the first trial, it could not measure the width of the object outline in the side view. In the second, no candidate predicted further progress.

In a [separate tabletop replay (Korean)](docs/table-perception-replay.md#개발-영상의-판단-결과), the object was centered in 78/78 pairs, but only 32 showed enough overlap and none fell within the demonstrated closing range. The [V2 audit](learning/table_cycle_audit.py) checks observations and motor output through the decision to lift. A lift candidate does not establish that the jaws carried the load.

I [replayed ten V2 development records (Korean)](docs/table-perception-replay.md#v2-개발-기록에서-처음-확인이-끊긴-단계) and verified 12 output records across them. The audit stopped during approach in nine cases. In one it confirmed that closing output ended but lacked the evidence needed to assess a lift.

For the ten-trial physical evaluation, I will freeze the policy, starting conditions and success criteria. I will report how many trials started the motors and how many completed the entire cycle out of ten, including clearance and three seconds of upright stability after stopping. Skipped starts, interventions and inconclusive outcomes stay in the count. The target is **7/10**. This evaluation is pending.

## 5. Tracing a command through the web console

[![Read-only replay of trial 5 with the lift selected and the retreat threshold visible](docs/assets/ops-replay.png)](README.en.md#replay-the-trials)

Trial 5 ended with all outputs off, yet the retreat failed. The [React console (Korean)](web/ops/README.md#명령-시간축과-운영-통계) separates command acknowledgement, all five outputs off, mechanical stop and scene stability. In live monitoring, Node.js relays snapshots over WebSocket. After a disconnect the last snapshot is marked as historical until a fresh one arrives.

I used [FastAPI and PostgreSQL (Korean)](services/ops/README.md#일관성과-복구) to commit job changes, attempts, incidents and audit events together. After a restart the service holds jobs under review and flags running attempts as unresolved. It never reissues a command to fill an evidence gap. [Docker deployment, backup, Prometheus and Grafana (Korean)](services/ops/DEPLOY.md)

In a [simulation run (Korean)](services/ops/DEPLOY.md#8시간-모의-운전) with one device and one WebSocket client, all 472 jobs finished and 472 commands had output records. The run stopped on request after about 3 h 55 min. The planned eight hours, browser rendering latency and physical operation remain unverified.

## 6. Checking coordinates and reviewing experiments

| Joint axes in RViz | Geometry in Gazebo | Tool coordinates in MuJoCo |
| --- | --- | --- |
| ![RViz arm](docs/assets/arm-rviz.png) | ![Gazebo scene](docs/assets/arm-gazebo.png) | ![MuJoCo model](docs/assets/arm-mujoco.png) |

I built a [shared geometry model](ros2_ws/src/motionbrain_ros_bridge/motionbrain_ros_bridge/arm_geometry.json) from measurements and assembly drawings and checked forward and inverse kinematics against URDF coordinates. I distinguished the moving jaw tips from the fixed `tool0` frame. I used Rerun to replay images and observations and W&B to compare predictions with baselines.

[Kinematics and video (Korean)](docs/arm-calibration.md) · [Visualization and comparisons (Korean)](docs/robot-visualization.md) · [Research background (Korean)](docs/research/visual-action-learning.md) · [Checks without hardware](README.en.md#checks-without-hardware)

## Separate development experiments

The links below point to the versions reviewed on December 30, 2026. These experiments use recorded demonstrations or simulated arms. Neither contributes to the physical trial count.

- **[Reading a sequence from two cameras (Korean)](https://github.com/ParkJsoo/motionbrain/blob/bad47853bbb247f1d4d7e21815292ef075653aaf/docs/visual-action-learning.md#배경이-이어진-들기-장면의-재평가)** · Checking horizontal jaw clearance and comparing several brightness thresholds where the jaws blended into the background improved recognition of lift, lowering and opening from **4/8 to 6/8** manual demonstrations. In the other two the camera timestamps differed by more than 150 ms. The same footage informed development. Load transfer remains unmeasured.
- **[Two arms sharing one inspection station (Korean)](https://github.com/ParkJsoo/motionbrain/blob/1d90c5d6cbcf0c00216ec7bb60717822106a84cf/docs/fleet-simulation.md#8d-고정-팔-작업장-실행)** · In one Gazebo run both arms returned in sequence. In one fault test, dropping observations of arm A prevented an inspection command to arm B. ROS 2 joint observations governed access to a logical resource.
- **[Sorting in MuJoCo (Korean)](https://github.com/ParkJsoo/motionbrain/blob/1d90c5d6cbcf0c00216ec7bb60717822106a84cf/docs/fleet-simulation.md#고정-조건-비교-결과)** · Across ten matched layouts, a color rule initiated seven completed sorts and held three times. The frozen policy withheld all ten closures because it could not identify a single upright block. Only the initial decision varied. The rest of the trajectory was scripted. In [two separate Gazebo runs (Korean)](https://github.com/ParkJsoo/motionbrain/blob/1d90c5d6cbcf0c00216ec7bb60717822106a84cf/docs/fleet-simulation.md#gazebo-ros-2-접촉-대조), missing contact samples during release left both outcomes inconclusive.
