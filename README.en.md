# MotionBrain

[한국어](README.md) · [Engineering portfolio](PORTFOLIO.en.md) · [Build and operations](OPERATIONS.en.md) · [Technical notes (Korean)](docs/README.md)

**MotionBrain is an independent robotics project spanning five-axis motor control, two-camera perception and a web console for reviewing robot trials.** Only the shoulder of the OWI-535 has an angle sensor. I built the motor controller and ROS 2 interface. I use the two views to follow the jaws and object, and compare the results with controller output.

[Physical trials (Korean)](docs/whole-arm-cycle.md) · [Vision benchmarks (Korean)](services/vision/README.md) · [Replay the trials](#replay-the-trials)

[![Two views of the arm lifting a pink block, setting it down, opening the jaws and retreating](docs/assets/motionbrain-preview.gif)](docs/assets/motionbrain-90s-en.mp4?raw=true)

MP4 downloads · **[90-second project demo · English captions](docs/assets/motionbrain-90s-en.mp4?raw=true)** · [35.5-second external view · real time](docs/assets/whole-arm-cycle.mp4?raw=true)

*The GIF shows trial 5 at 4× speed. External camera on the left, gripper camera on the right.*

A person set up the arm and object. A policy matched both views and the shoulder angle to demonstration poses, then drove the shoulder and gripper without further button input. The arm lifted the block, set it down, released it and moved away. **Trial 5 failed because the policy ended the retreat 1.67° short of the threshold.** The recording ends before the three-second stability check.

## What the experiments show

| Question | Result | Scope |
| --- | --- | --- |
| [Where did the shoulder settle?](docs/evidence/2026-06-28-m4-shoulder-closed-loop.en.md) | **11/11** targets reached unloaded and **11/11** with 23.10 g | One fixed mount, 230–245°. Mean absolute errors of 0.132° and 0.155° |
| [Did the ROS 2 target execute?](docs/evidence/2026-07-13-m4-physical-ros2-control.en.md) | Target **250.00°**, stopped at **249.96°** | One operator-confirmed shoulder target. The executor blocked duplicate confirmation and a request while disarmed |
| [Does the starting pose help predict elbow motion? (Korean)](docs/visual-action-learning.md#팔꿈치-이동-예측과-두-기준선) | Endpoint error fell **4.49%** in the external view and **16.14%** in the gripper view relative to the command mean | Offline, 33 of 37 actions in range. Both missed the 20% target |
| [Did acceleration preserve detections?](PORTFOLIO.en.md#vision-and-inference) | FP16 CPU+GPU **4.99 ms**, CPU+Neural Engine **2.87 ms** | Median model call on M3 Pro. Boxes matched the reference on **48/48** and **42/48** frames respectively |
| [Did faster detection arrive in time? (Korean)](docs/evidence/2026-12-28-robot-yolo.md#최적화-전후-실시간-전달률) | Median YOLO input preparation fell from **13.99 to 10.38 ms**. On-time results went from **23/26 to 24/27** | Two stationary sessions with no motor commands. Three late results excluded in each |
| [Can a simulated command be traced to its output? (Korean)](services/ops/DEPLOY.md#8시간-모의-운전) | **472/472** commands had output records | One virtual device and one WebSocket client. Stopped after about 3 h 55 min of a planned 8 h |

**Next physical evaluation.** The [V2 audit](learning/table_cycle_audit.py) checks the evidence up to the decision to lift. Lifting, returning under load, releasing and confirming that the object stays upright for three seconds after clearance still need verification in one run. The [ten-trial evaluation](PORTFOLIO.en.md#4-what-actually-drove-the-arm) with a fixed policy is pending.

[Separate experiments](PORTFOLIO.en.md#separate-development-experiments) cover motion recognition in recorded demonstrations, two arms sharing an inspection station and sorting in MuJoCo and Gazebo.

## Replay the trials

[![Read-only console showing the lift in trial 5 and the failed retreat criterion](docs/assets/ops-replay.png)](web/ops/README.md#공개-기록-재생)

The [web console (Korean)](web/ops/README.md#공개-기록-재생) includes the outcomes of five development trials and the video of trial 5. With Node.js 22.13+ and npm, run this from the repository root. Replay needs no robot, database or model weights.

```sh
(cd web/ops && npm ci && npm run build && npm run preview -- --port 4377 --strictPort)
```

Open [the local replay](http://127.0.0.1:4377/#overview). Select **판정 근거 보기** (review the verdict), then **후퇴 시작으로 이동** (jump to retreat) to compare the decision angle with the final reading. Stop the preview with Ctrl+C.

The [live console (Korean)](web/ops/README.md#실시간-관제-실행) uses React, Node.js and WebSocket to display simulations and recorded events from [FastAPI and PostgreSQL (Korean)](services/ops/README.md). It cannot send commands to the physical arm.

## System design

<details>
<summary>Arm hardware and control software</summary>

![Motor control, observation capture, action prediction and outcome checks](docs/assets/overview.en.svg)

- **Embedded control** · The STM32 reads IMU and button inputs. The ESP32 controls motor output and stopping. An AS5600 tracks shoulder travel after power to the motor cuts out. [Pin map](PIN_MAP.en.md) · [Shoulder controller](src/control/shoulder_angle_controller.cpp)
- **ROS 2** · A Raspberry Pi bridges status messages. The `ros2_control` plugin separates virtual five-axis control, measured shoulder state and physical target proposals. [Hardware interface](ros2_ws/src/motionbrain_hardware_interface/README.en.md)
- **Observation and learning** · I aligned operator input with motor output intervals. The predictor uses pre-action images and the planned command. Fresh observations after the stop establish the outcome. [Demonstrations (Korean)](docs/manual-data-collection.md) · [Learning and evaluation (Korean)](docs/visual-action-learning.md)
- **Action selection** · I evaluated [joint models choosing between motion and stopping (Korean)](docs/evidence/2026-11-15-prepared-scene-model-grasp-lift-release.md) separately from [the whole-arm trial using demonstration poses and stage rules (Korean)](docs/whole-arm-cycle.md).

</details>

## Checks without hardware

Follow the [build guide](OPERATIONS.en.md#builds) for Python 3.12, NumPy, Pillow, OpenCV and a C++ compiler. If you created the virtual environment in that guide, run `. .local/venv/bin/activate` from the repository root. Run the checks below in the same terminal from that directory.

```sh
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

The full host suite also requires Node.js. Optional PyTorch tests may skip depending on installed dependencies. Firmware builds use PlatformIO.

```sh
python3 -m unittest discover -s tests
pio run                                      # Default controller
pio run -e esp32dev_whole_arm_policy          # Whole-arm policy controller
pio run -d firmware/esp32cam                  # Gripper camera
```

The public code supports checks of the control and decision logic. Recomputing physical measurements requires private recordings, models and camera registration data. The whole-arm trial also used a local host runner.

[Operations CI](https://github.com/ParkJsoo/motionbrain/actions/workflows/ops.yml) · [PlatformIO CI](https://github.com/ParkJsoo/motionbrain/actions/workflows/platformio.yml) · [ROS 2 CI](https://github.com/ParkJsoo/motionbrain/actions/workflows/ros2.yml) · [Simulation and replay (Korean)](docs/robot-visualization.md) · [Research notes (Korean)](docs/research/visual-action-learning.md)

## License

The project uses the [MIT License](LICENSE). STM32 HAL/CMSIS files under `firmware/stm32/MotionBrainSensor/Drivers/` retain their original licenses.
