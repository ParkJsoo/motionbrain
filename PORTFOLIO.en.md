# MotionBrain | Five-axis robot control and visual action prediction

[한국어](PORTFOLIO.md) · [Project and setup](README.en.md) · [Technical notes (Korean)](docs/README.md)

**Independent project** · C/C++ · Python · STM32 · ESP32 · Raspberry Pi · ROS 2 · OpenCV

Only the shoulder on my five-axis OWI-535 DC arm has an angle sensor. I built the controller and observation software to answer three questions. When should the motor cut out? Where did the arm settle? Did the gripper release the object?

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

**Imitation learning** predicted the joint and direction at button press. I held out one demonstration at a time in a development evaluation. Of 22 actions, 19 had usable inputs. Behavior cloning matched 10 and the most frequent action matched eight. The model proposed closing three times when the operator chose something else. The baseline did so zero times. I have yet to test the behavior cloning model on independent demonstrations. The physical whole-arm trial used a demonstration-pose policy. [Evaluation scope (Korean)](docs/visual-action-learning.md)

<details>
<summary>Detection across camera setups and interpretation of recorded footage</summary>

- The wide view initially lost both upper arm and forearm. I used rail edges and markers to recover the boundaries. Across seven demonstration frames, the overlay covered 0→18 of 28 reference points on the upper arm and 0→24 of 28 on the forearm. Gaps remain at raised poses. [Part checks (Korean)](docs/live-observation.md#광각-부품-표시-검증)
- I varied the YOLOv5s detection interval and used OpenCV optical flow between detections. On two MOT15 pedestrian sequences, running detection every eighth frame instead of every frame raised CPU throughput from 4.2 to 29.0 fps. The share of 1,515 annotated boxes matched at IoU ≥ 0.50 fell from 85.1% to 76.9%. With simulated 25 fps arrivals and sequential processing, 190 of 250 frames missed the 40 ms deadline. [Tracking and latency evaluation (Korean)](docs/evidence/2026-12-28-yolo-tracking.md)
- I ran YOLOv5s on Core ML and optimized candidate filtering on an M3 Pro. With detection on all 250 frames of the same MOT15 sequences, median processing time fell from 236.2 to 9.4 ms per frame. Both runs matched 1,289 of 1,515 annotated boxes. Timing excludes capture and transport. [Engine comparison (Korean)](docs/evidence/2026-12-28-yolo-tracking.md#프레임을-생략하지-않고-yolo-추론-시간을-줄인-결과)
- I trained YOLOv5s detection layers on 120 frames of the arm, expanded the set to 240 and marked the gripper camera as background, then added partial occlusion of the pillar during training. On the same 48 held-out frames, the three models located both targets without extra detections in 19, 31 and 40 frames respectively. All 16 December frames came from one session. On the standard November view, performance fell from 9/16 to 8/16. [Three-model comparison and continuous replay (Korean)](docs/evidence/2026-12-28-robot-yolo.md#구도와-가림을-보강한-뒤의-비교)
- On one 455-frame development sequence, I combined YOLO with OpenCV color refinement and up to 0.5 seconds of tracking. Frames with no pillar output fell from 20 to 8, and frames with multiple pillar boxes fell from 21 to 0. Searching for the color near the last position gave identical results without optical flow. [Continuous replay comparison (Korean)](docs/evidence/2026-12-28-robot-yolo.md#연속-455장에서-검출-누락과-중복-줄이기)
- Across five other recordings, the highest-scoring YOLO box matched the pink pillar in all 700 frames where it was visible. The combined OpenCV method matched 693, with a gap of up to 0.67 seconds near a hand. Full occlusion and exits were simulated using the recordings. [Occlusion and false tracking tests (Korean)](docs/evidence/2026-12-28-robot-yolo.md#다른-영상에서-확인한-끊김과-잘못된-추적)
- When fingers merged with the pink silhouette, I gave priority to high-confidence YOLO boxes with sufficient pink pixels inside. On the same development footage, pillar matches stayed at 447/455 and rose from 693/700 to 700/700. Median IoU on the latter 700 frames fell from 0.972 to 0.874. [Box selection and limitations (Korean)](docs/evidence/2026-12-28-robot-yolo.md#신뢰도가-높은-기둥-상자-우선-사용)
- I added synthetic fingertips during training. At a 0.65 cutoff, frames with both objects correctly detected and no extra boxes rose from 40 to 44 on the same 48 images. With tracking, clean matches fell from 447 to 441 on the 455-frame sequence. [Synthetic occlusion comparison (Korean)](docs/evidence/2026-12-28-robot-yolo.md#손가락-모양을-합성한-학습)
- When a class had no detection scoring at least 0.65, I checked lower-scoring candidates against recent positions and, for the pillar, current color. Both models matched both objects in 455/455 development frames and the pillar in 700/700 other visible frames. Neither produced a false pillar in 219 empty frames. Tracking failed on all three deliberately removed detections during simulated fast motion. [Conditional recovery and failure cases (Korean)](docs/evidence/2026-12-28-robot-yolo.md#검출이-비었을-때만-낮은-점수-후보-확인)
- I checked gripper proposals using HOG features and a linear SVM. It removed four false detections on the wrist and camera in 318 development frames. The 13 missed grippers remained. Across seven new clips, all 595 gripper positions matched, but the pillar was missed in 22 frames. None of the new clips contained a real wrist. [Gripper verification (Korean)](docs/evidence/2026-12-28-robot-yolo.md#손목과-카메라를-집게로-잘못-인식한-사례)
- Comparing candidate positions with a second pass at 90% scale recovered the 22 missed pillars and 13 missed grippers on the same development clips. The extra pass ran on 107 of 1,969 original frames. Paper obscuring the jaws made the full gripper position uncertain. [Additional inference and limitations (Korean)](docs/evidence/2026-12-28-robot-yolo.md#같은-프레임을-축소해-누락-재검사)
- I refined gripper boxes using color markings, contours and SIFT matches. Across two separate recordings, mean center error fell from 6.51 to 4.68 px on 30 frames with detections in both runs. With 60% of the gripper width synthetically covered, only 9/32 boxes matched, including none of the six fast-motion frames. [Localization and occlusion tests (Korean)](docs/evidence/2026-12-28-robot-yolo.md#가림과-빠른-이동에서-위치-보정)
- I optimized score validation and color processing and requested faster Core ML prediction. On 2,001 saved frames, throughput rose from 72.6 to 77.1 fps with serial OpenCV and from 74.7 to 95.2 fps in a separate comparison enabling parallel OpenCV. Box coordinates and scores were identical. Timing excludes capture and transport. [Speed and detection results (Korean)](docs/evidence/2026-12-28-robot-yolo.md#검출-속도와-위치-일치-비교)
- On the same 1,766 annotated development frames, the original OpenCV detector localized the pillar in 1,417 frames, YOLO alone in 1,617, and the combined method in 1,759. On the 1,330 frames where all three returned a single box, OpenCV had the lowest median center error at 0.79 px. [Position and latency comparison (Korean)](docs/evidence/2026-12-28-robot-yolo.md#같은-외부-영상에서-기존-opencv와-yolo-비교)
- I added a detector that follows the external camera recorder and discards stale results. Replaying four saved clips at their original arrival intervals produced results for 882 of 885 frames. Median time from scheduled arrival to detection was 49.0 ms. [Latency and skipped frames (Korean)](docs/evidence/2026-12-28-robot-yolo.md#외부-카메라-수신-기록을-따라가는-검출-파이프라인)
- I ran the external camera and detector together for 90 seconds. The detector skipped 35 frames at startup and then processed 640 consecutive frames. Latency from the frame presentation timestamp to detection was 136.8 ms at the median and 146.0 ms at the 95th percentile. This was a single run without motor commands. [Live measurements (Korean)](docs/evidence/2026-12-28-robot-yolo.md#외부-카메라와-검출기를-함께-실행한-90초)
- I preloaded the model and read decoded pixels directly from memory. In two 30-second runs at the highest input setting, startup skips fell from 106 of 609 frames to 0 of 593. Median latency from frame presentation to detection fell from 122.8 ms to 116.0 ms. Both paths sustained about 20 fps after startup. [Live comparison (Korean)](docs/evidence/2026-12-28-robot-yolo.md#사전-로딩과-메모리-전달-전후의-실시간-성능)
- Faster R-CNN MobileNetV3 scored 0/4 each on paired object and gripper detection, relative position and direction in the four target images of a new six-image session. After retraining, all three scored 8/8 on the eight target images among 12 training images. One false positive object detection remained. Independent evaluation of the update remains open. [Detection study (Korean)](docs/evidence/2026-10-30-cv-development.md)
- I split 55 image pairs from one recorded demonstration into eight segments for vision-language model (VLM) assessment. I compared the final reading of an upright object after release with the on-site observation. [Assessment scope (Korean)](docs/visual-action-learning.md)
- I ran Qwen2.5-VL 3B locally on six image pairs from two other demonstrations. Median request times were 9.68 seconds for full panels and 1.65 seconds for gripper details. Both settings predicted an upright, released object every time, matching just 1/6 labels. [Recorded image comparison (Korean)](docs/visual-action-learning.md#로컬-vlm으로-저장-영상-판독하기)
- I added OpenCV measurements of both jaw clearances and the block’s height relative to a reference. On the same six pairs, the base prompt went from one match to two but missed all four suspended blocks. A simple rule matched four and abstained twice. [Paired comparison (Korean)](docs/visual-action-learning.md#같은-영상을-주고-opencv-측정값만-추가하면-달라지는가)
- On the same six image pairs, Qwen2.5-VL 7B identified three of four suspended blocks when given OpenCV measurements with descriptions of what they meant. It matched four labels overall and missed two. The 3B model abstained on all six under this condition. Across prompts, the median first request per pair after loading took 1.64 seconds for 3B and 2.81 seconds for 7B. [Model comparison (Korean)](docs/visual-action-learning.md#같은-조건에서-3b와-7b-비교)
- I combined side-view height and jaw clearance measurements in OpenCV. Checking horizontal gaps at the jaw tips and comparing brightness thresholds where the jaws blended into a dark background improved recognition of the lift, lowering and opening sequence from four to six of eight manual demonstrations. The other two exceeded the 150 ms timing limit between views. Median processing time was 4.27 ms per pair across 63 decoded development pairs. The images could not confirm load transfer to the table. [Sequence results and processing time (Korean)](docs/visual-action-learning.md#배경이-이어진-들기-장면의-재평가)
- For off-center blocks, I checked both jaws and the block in the same image rows. Matches on development images showing gaps on both sides rose from 53/84 to 74/84. Raising the distance limit alone matched the same number, but it reported gaps on all 32 synthetic images with a dark strip obscuring the scene. The new check abstained on all 32. [Asymmetric gaps and occlusion (Korean)](docs/visual-action-learning.md#비대칭-간격-검사-전후-비교)
- Of 34 new approach pairs, 32 showed gaps on both sides of the block. OpenCV matched 24 and abstained on eight. Given images alone, Qwen2.5-VL 3B and 7B missed all eight. With a height description, 3B matched five of eight both before and after magnifying the jaw tips. Only two pairs were correct in both views. On five controls with flush jaws at the same height, magnification improved matches from zero to two. [Approach images and magnification results (Korean)](docs/visual-action-learning.md#별도-접근-영상에서-opencv와-vlm의-판독-비교)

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

In [two separate approach trials (Korean)](docs/evidence/2026-12-02-stationary-approach.md), the policy stopped after moving the wrist. In the first trial, it could not measure the width of the object outline in the side view. In the second, no candidate predicted further progress. For the next evaluation I plan to fix the starting conditions and policy, then track each attempt from approach through release, clearance and three seconds of upright stability after stopping.

## 5. Checking coordinates and reviewing experiments

| Joint axes in RViz | Geometry in Gazebo | Tool coordinates in MuJoCo |
| --- | --- | --- |
| ![RViz arm](docs/assets/arm-rviz.png) | ![Gazebo scene](docs/assets/arm-gazebo.png) | ![MuJoCo model](docs/assets/arm-mujoco.png) |

I built a [shared geometry model](ros2_ws/src/motionbrain_ros_bridge/motionbrain_ros_bridge/arm_geometry.json) from measurements and assembly drawings and checked forward and inverse kinematics against URDF coordinates. I distinguished the moving jaw tips from the fixed `tool0` frame. I used Rerun to replay images and observations and W&B to compare predictions with baselines.

[Kinematics and video (Korean)](docs/arm-calibration.md) · [Visualization and comparisons (Korean)](docs/robot-visualization.md) · [Research background (Korean)](docs/research/visual-action-learning.md) · [Checks without hardware](README.en.md#checks-without-hardware)
