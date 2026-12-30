# MotionBrain

[한국어](README.md) · [Engineering portfolio](PORTFOLIO.en.md)

**I built MotionBrain to help a five-axis robot arm pick up a block and set it back on the table using two camera views.**

[![External view of the arm and a second view of the pink block from above the gripper](docs/assets/motionbrain-preview.gif)](docs/assets/motionbrain-90s-en.mp4?raw=true)

*Physical development trial 5 at 4× speed. The external camera is on the left and the gripper camera is on the right.*

**[90-second introduction](docs/assets/motionbrain-90s-en.mp4?raw=true)** · [External camera · real time](docs/assets/whole-arm-cycle.mp4?raw=true) · [Replay locally](#replay-the-trials)

A person positioned the arm and block. From there the arm moved without further button input. The host software compared both views and the shoulder angle with demonstration poses and followed a preset sequence. The arm set the block down and opened the jaws, but [the trial failed its retreat criterion (Korean)](docs/whole-arm-cycle.md). Repeatability under a fixed policy remains unverified.

## How can the arm tell it let go?

Only the shoulder has an angle sensor. After the jaws open, the external view shows whether the block has returned to table height. The gripper view shows whether both jaws have cleared the block. Together the views help reveal details that one camera can miss.

## Replay the trials

Explore five trial summaries and replay the external camera video of trial 5 by stage. No robot or database is required. Use Node.js 22.13+, npm and a browser with H.264 support. Run this from the repository root.

```sh
(cd web/ops && npm ci && npm run build && npm run preview -- --port 4377 --strictPort)
```

[Open the console](http://127.0.0.1:4377/#overview), select **판정 근거 보기** (review the verdict), then **후퇴 시작으로 이동** (jump to retreat). Compare the shoulder angle when the policy chose to stop with the final reading. The preview is read-only. Press Ctrl+C to exit.

[![The console shows the lift and the retreat verdict. Replay instructions in Korean.](docs/assets/ops-replay.png)](web/ops/README.md#공개-기록-재생)

## System design

- **[Arm and controller](PIN_MAP.en.md)** · The STM32 reads operator input and the ESP32 drives and stops the motors. The Raspberry Pi [ROS 2 interface](ros2_ws/src/motionbrain_hardware_interface/README.en.md) reports shoulder angle and forwards operator-confirmed shoulder targets.
- **[Vision and action learning (Korean)](docs/visual-action-learning.md)** · A model uses both pre-action views and a planned command to predict how the gripper will move relative to the block. I evaluated this model separately from the demonstration-based trial above.
- **[Web console (Korean)](web/ops/README.md)** · Replay physical trials or trace commands and incidents in simulated jobs. This version of the console cannot send commands to the physical arm.
- **[Virtual workcell (Korean)](docs/README.md#가상-작업장)** · I tracked two stationary arms sharing an inspection station and returning to rest in Gazebo, then compared sorting decisions in MuJoCo. In a [10-minute simulation (Korean)](docs/fleet-simulation.md#10분-시험-결과), ten viewer tabs resynchronized the production ledger within three seconds on all 30 reconnects.

[Engineering decisions](PORTFOLIO.en.md) · [Technical notes and experiments (Korean)](docs/README.md) · [Build and operations](OPERATIONS.en.md) · [Checks without hardware](OPERATIONS.en.md#checks-without-hardware)

## License

The project uses the [MIT License](LICENSE). STM32 HAL/CMSIS files under `firmware/stm32/MotionBrainSensor/Drivers/` retain their original licenses.
