# MotionBrain

[한국어](README.md) · [Engineering portfolio](PORTFOLIO.en.md) · [Build and operations](OPERATIONS.en.md) · [Technical notes (Korean)](docs/README.md)

**I built the motor controller, teleoperation device, ROS 2 interface and two-camera action prediction software for a five-axis DC robot arm.**

[![Two views of the arm lifting a pink block, setting it down, opening the jaws and retreating](docs/assets/motionbrain-preview.gif)](docs/assets/motionbrain-90s-en.mp4?raw=true)

MP4 downloads · **[90-second project demo · English captions](docs/assets/motionbrain-90s-en.mp4?raw=true)** · [35.5-second external view · real time](docs/assets/whole-arm-cycle.mp4?raw=true)

*The GIF shows trial 5 at 4× speed. External camera on the left, gripper camera on the right.*

A person positioned the object and arm for [trial 5 (Korean)](docs/whole-arm-cycle.md). The policy compared both views and the shoulder angle with demonstration poses, then drove the shoulder and gripper in sequence. The arm lifted the object, lowered it, opened the jaws and retreated without joint-button input. **It chose to end the retreat 1.67° short of the threshold, so the trial failed.** Stability over the next three seconds and repeatability under a fixed policy remain unverified.

## Measured results

Only the shoulder on the OWI-535 has direct angle feedback. I used that sensor to measure where the arm settled and the two cameras to track the gripper and object.

| Experiment | Result | Conditions |
| --- | --- | --- |
| [Shoulder position control](docs/evidence/2026-06-28-m4-shoulder-closed-loop.en.md) | Reached target **11/11 unloaded** and **11/11 with 23.10g** | Fixed mount, 230–245° range. Mean absolute error from settled sensor readings was 0.132° and 0.155°, respectively |
| [ROS 2 on hardware](docs/evidence/2026-07-13-m4-physical-ros2-control.en.md) | Target **250.00°**, stopped at **249.96°** | One operator-confirmed shoulder target. Duplicate confirmation and an idle-state request were both blocked |
| [Visual motion prediction (Korean)](docs/evidence/2026-11-22-offline-episode-comparison.md) | Mean side-view displacement vector error **4.74 → 3.23px** | Offline comparison of 10 shoulder descents in two setups. The command mean performed better in the gripper view |

## System design

![Motor control, observation capture, action prediction and outcome checks](docs/assets/overview.en.svg)

- **Embedded control** · The STM32 reads IMU and button inputs. The ESP32 controls motor output and stopping. An AS5600 tracks shoulder travel after power to the motor cuts out. [Pin map](PIN_MAP.en.md) · [Shoulder controller](src/control/shoulder_angle_controller.cpp)
- **ROS 2** · A Raspberry Pi bridges status messages. The `ros2_control` plugin separates virtual five-axis control, measured shoulder state and physical target proposals. [Hardware interface](ros2_ws/src/motionbrain_hardware_interface/README.en.md)
- **Observation and learning** · I aligned operator input with motor output intervals. The predictor uses pre-action images and the planned command. Fresh observations after the stop establish the outcome. [Demonstrations (Korean)](docs/manual-data-collection.md) · [Learning and evaluation (Korean)](docs/visual-action-learning.md)
- **Action selection** · I evaluated [joint models choosing between motion and stopping (Korean)](docs/evidence/2026-11-15-prepared-scene-model-grasp-lift-release.md) separately from [the whole-arm trial using demonstration poses and stage rules (Korean)](docs/whole-arm-cycle.md).

## Checks without hardware

Run the [multi-robot simulation (Korean)](docs/fleet-simulation.md#8a-office-실행과-기록-검증) from the repository root with `bash tools/fleet_sim/run.sh`. Inside Docker, Open-RMF dispatches a delivery followed by a patrol to a fleet of two mobile robots in Gazebo Office. In one run with the final configuration, both tasks completed and all ten child processes exited cleanly. The [read-only fleet console (Korean)](web/ops/README.md#다중-로봇-기록-재생) replays completed runs. The [simulation dispatch console (Korean)](web/ops/README.md#office-모의-배차) submits one delivery or patrol per separate run and tracks assignment and termination. Concurrent motion and arm handoff remain unverified.

The [fixed-arm workcell (Korean)](docs/fleet-simulation.md#8d-고정-팔-작업장-실행) uses ROS 2 joint observations from two stationary MotionBrain arms in Gazebo to coordinate access to one logical inspection resource. Both arms prepared and returned in sequence in one normal run. In one separate test, dropping observations from the first arm blocked the second inspection command. Grasping and collisions remain unverified. Compare both runs in the [workcell viewer (Korean)](web/ops/README.md#고정-팔-작업장).

The [production console (Korean)](web/ops/README.md#생산-관리) registers orders and shows priority and arm selection before an operator starts each step. Paired inspection requires a verified simulated return of arm A before arm B can start. Cancelling a running step leaves the result unresolved and the fixture reserved. The console separates queue and reservation times from simulated cycles and links unresolved cases to the first blocking event. See [test conditions and limits (Korean)](docs/fleet-simulation.md#8e-생산-작업-관리). In a [10-minute simulation (Korean)](docs/fleet-simulation.md#10분-시험-결과), ten viewer tabs resynchronized the ledger within three seconds on all 30 reconnects.

The [sorting viewer (Korean)](web/ops/README.md#분류-평가) shows object contact, transfer and release in a two-arm MuJoCo workcell. Across ten matched layouts, the rule baseline completed seven sorts and held three times. The frozen policy withheld closure on all ten because its external-view observation requirement was unmet. Two [independent Gazebo runs (Korean)](docs/fleet-simulation.md#gazebo-ros-2-접촉-대조) verified retention. Missing contact samples during release prevented final classification in both. All results are simulation-only.

Follow the [build guide](OPERATIONS.en.md#builds) for Python 3.12, NumPy, Pillow, OpenCV and a C++ compiler. If you created the virtual environment in that guide, run `. .local/venv/bin/activate` from the repository root. Run the checks below in the same terminal from that directory.

```sh
# Exercise the shoulder controller and motor driver under simulated loads
python3 -m unittest discover -s tests -p 'test_shoulder_dynamics_native.py'

# Handle teleoperation renewals arriving after a stop
python3 -m unittest discover -s tests -p 'test_manual_control_lease_native.py'

# Check jaw opening, object position and post-output timestamps on synthetic observations
python3 -m unittest discover -s tests -p 'test_whole_arm_release.py'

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

[PlatformIO CI](https://github.com/ParkJsoo/motionbrain/actions/workflows/platformio.yml) · [ROS 2 CI](https://github.com/ParkJsoo/motionbrain/actions/workflows/ros2.yml) · [Simulation and replay (Korean)](docs/robot-visualization.md) · [Research notes (Korean)](docs/research/visual-action-learning.md)

## License

The project uses the [MIT License](LICENSE). STM32 HAL/CMSIS files under `firmware/stm32/MotionBrainSensor/Drivers/` retain their original licenses.
