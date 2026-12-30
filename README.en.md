# MotionBrain

[한국어](README.md) · [90-second introduction](docs/assets/motionbrain-90s-en.mp4?raw=true) · [Try the replay](#replay-the-trials) · [Engineering portfolio](PORTFOLIO.en.md)

**MotionBrain is a personal robotics project that uses two cameras to guide a five-axis arm as it picks up a block and sets it back down.**

Only the shoulder of this OWI-535 tabletop arm has an angle sensor. Without adding sensors to the other joints, how can you tell where the gripper is and whether it has let go?

[![Two views of the arm lifting a pink block, setting it down and moving away](docs/assets/motionbrain-preview.gif)](docs/assets/motionbrain-90s-en.mp4?raw=true)

*Physical trial 5 at 4× speed · External camera on the left, gripper camera on the right · [Watch at normal speed](docs/assets/whole-arm-cycle.mp4?raw=true)*

A person positioned the arm and block. From there the arm lifted the block, set it upright and opened the gripper without further button presses. The host computer decided to end the retreat before the shoulder reached the required angle, so [the trial counted as a failure (Korean)](docs/whole-arm-cycle.md). The control logic changed between trials, so these runs cannot establish a success rate for a fixed policy.

## One motion from two angles

Even at the same shoulder angle, bending the elbow or wrist changes where the fingertips end up. MotionBrain tracks **the gap between the jaws and the block** from two viewpoints.

![The external view highlights the arm and block. The gripper view shows the gaps on either side of the block.](docs/assets/rerun-wide-arm-pair.jpg)

*Recorded images with [overlays in Rerun (Korean)](docs/robot-visualization.md). [How the overlays work and where they fail (Korean)](docs/live-observation.md#광각-부품-표시-검증)*

During release, the **external camera** shows whether the bottom of the block is back at table height. The **gripper camera** shows whether a gap has opened on each side. Together they reveal the difference between the jaws opening and both jaws clearing the block.

## How the arm moves in the demo

```mermaid
flowchart LR
    accTitle: Control loop in the physical trial
    accDescr: The host reads both camera views and the shoulder angle, sends commands to the ESP32 and observes the arm as the controller drives the shoulder and gripper in sequence.
    arm("Arm") -->|Views and angle| host("Host")
    host -->|Commands| board("ESP32")
    board -->|Shoulder and gripper| arm
```

The host compares the current pose with a human demonstration. It moves the shoulder and gripper in sequence to **approach → grasp → lift → lower → release → retreat**. During each movement it checks both camera views and the shoulder angle to decide whether to continue. If the host stops renewing a command, [the ESP32 cuts motor output](src/control/whole_arm_service.cpp) when the command expires.

For [teleoperation](docs/assets/demo/motionbrain-demo.mp4?raw=true), the STM32 reads hand movements and button presses. Separately, the [ROS 2 interface](ros2_ws/src/motionbrain_hardware_interface/README.en.md) on a Raspberry Pi proposes a shoulder angle. A dedicated executor sends the target to the ESP32 after operator confirmation.

## Predicting motion from images

**Does the same elbow command always move the gripper the same distance?** In a separate experiment, I trained a model to predict where the gripper would end up relative to the block. It uses the relative positions in both camera views before the move and the planned command.

Of [37 elbow movements in the evaluation (Korean)](docs/visual-action-learning.md#팔꿈치-이동-예측과-두-기준선), four started outside the model’s range. On the remaining 33, the model had a lower average position error in both views than a baseline that used the mean displacement for each command.

- [Object detection (Korean)](services/vision/README.md) uses YOLO and OpenCV to locate the block and gripper in individual frames from a recorded external view.
- [Behavior cloning (Korean)](docs/visual-action-learning.md#수동-시연에서-다음-행동-예측) uses images from just before a button press to predict which joint and direction the operator chose.

## On-site control and simulated jobs

The [local console (Korean)](web/ops/README.md#실물-수동-조작으로-전환) shows both cameras alongside five-axis manual controls, shoulder angle, command responses and fault history. Tests with synthetic frames and a simulated controller covered DISARM on loss of either feed. Hardware integration with the new screen remains unverified.

In simulation mode, operators control a single virtual arm. In live monitoring mode, the [React console (Korean)](web/ops/README.md) receives job updates over WebSocket. The [FastAPI backend (Korean)](services/ops/README.md) stores command attempts and incidents together in PostgreSQL. A [simulation test (Korean)](docs/fleet-simulation.md#10분-시험-결과) measured how long it took disconnected browser tabs to reconnect and catch up on job records.

In the [Gazebo workcell (Korean)](docs/README.md#가상-작업장), two arms shared an inspection station. When the supervisor lost joint updates from arm A, it could no longer confirm the arm’s return. It kept the station reserved and held back arm B’s inspection command. In MuJoCo, I compared two ways to decide whether to close the gripper before moving an object to its assigned bin.

## Replay the trials

![The web console displays the physical trial video alongside its stages.](docs/assets/ops-replay.png)

Explore **physical trials and virtual workcell recordings** without a robot or database. Use Node.js 22.13+, npm and a browser with H.264 support. Run this from the repository root.

```sh
(cd web/ops && npm ci && npm run build && npm run preview -- --port 4377 --strictPort)
```

- [Open the physical trial](http://127.0.0.1:4377/#overview), select **판정 근거 보기** (review the verdict), then **후퇴 시작으로 이동** (jump to retreat). Compare the shoulder angle at the stop decision with the final reading in trial 5.
- [Open the virtual workcell](http://127.0.0.1:4377/#cell) and select **A 관측 단절** (loss of observations from arm A). Watch how the station stays reserved for arm A while arm B waits.

The [five trial summaries (Korean)](web/ops/README.md#공개-기록-재생) and [virtual workcell recordings (Korean)](web/ops/README.md#고정-팔-작업장) are read-only. Press Ctrl+C to exit the preview.

## Explore the project

- The [engineering portfolio](PORTFOLIO.en.md) explains how I investigated stopping errors and vision failures.
- The [technical notes and experiment records (Korean)](docs/README.md) cover implementation details and test conditions.
- To run the software, see [checks without hardware](OPERATIONS.en.md#checks-without-hardware), [firmware builds and operations](OPERATIONS.en.md) and [wiring and pin assignments](PIN_MAP.en.md). Reproducing the physical demo requires the private demonstration recordings and the on-site host runner.

## License

The project uses the [MIT License](LICENSE). STM32 HAL/CMSIS files under `firmware/stm32/MotionBrainSensor/Drivers/` retain their original licenses.
