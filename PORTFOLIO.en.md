# MotionBrain | Connecting visual action selection to a physical robot arm

[한국어](PORTFOLIO.md) · [Project overview and setup](README.en.md) · [Design and experiment index (Korean)](docs/README.md)

**A personal physical AI project exploring how a robot can anticipate the effects of its next action, observe the actual movement and approach a goal.** Starting with teleoperation of a five-axis DC robot arm, I connected images, commands and outputs into training data, then extended action selection to physical grasping, lifting and release. I implemented the STM32 input device, ESP32 controller, Raspberry Pi ROS2 interface and software for two-camera collection, learning and evaluation.

[![The starting pose, the object lifted and the arm withdrawn after release](docs/assets/whole-arm-cycle.jpg)](docs/assets/whole-arm-cycle.mp4)

In this 35.5-second video, a person prepared the object and starting pose. On the fifth development trial a policy used both cameras and the shoulder angle to drive the shoulder and gripper in sequence through **approach → grasp → lift → lower → release → empty-arm retreat** without joint-button input. The retreat decision fell 1.67° short of the preset angle criterion. Object stability over the next three seconds was unobserved. [Physical trial video](docs/assets/whole-arm-cycle.mp4) · [Evaluation of all five trials (Korean)](docs/whole-arm-cycle.md)

## When should the gripper keep approaching?

I used the external camera to measure the jaw tip against the side of the object, and the gripper camera to measure the image-plane gap to each jaw in pixels. In two supervised policy trials, the arm approached and then held. In the first, the side view no longer showed enough of the upper outline to verify its width after one wrist movement. In the second, two wrist movements left no supported candidate with a predicted gain. Neither trial completed a pick.

In a separate test, the fixed policy held. A supervised comparison of the two wrist directions selected one upward move. The side-view horizontal gap fell from **15 to 11px** and the gripper-view vertical gap from **17 to 14px**. Contact remained unverified. For an elbow-up test on a new placement, the state-and-command model and the command-only baseline drew on the same single prior action and returned the same prediction. This case could not establish the contribution of starting pose. Overlap changed by 0px in each view measured separately. Background registration was insufficient to compute the combined score. [Trial conditions, predictions and measurements (Korean)](docs/evidence/2026-12-02-stationary-approach.md)

## Turning teleoperation footage into imitation learning data

A button press and the onset of motor output can occur at different times. I logged button presses, releases and command transmission with the control UI recorder, then aligned those events with separately recorded footage from both cameras and the controller output journal. The first nonzero output and subsequent stop defined the action interval. For action-outcome prediction, I used pre-action images and the planned command as inputs, and actual output and post-action images to assess the outcome. [Control UI input recorder](tools/record_controller_ui.py) · [Recording and reconstructing action intervals (Korean)](docs/manual-data-collection.md)

I recorded nine whole-arm teleoperation demonstrations. In the first, I grouped 98 keep-alive requests under the seven actions that produced them.

For **imitation learning through offline behavior cloning**, I used both views at the button press to predict the demonstrator’s joint and direction. A leave-one-demonstration-out development evaluation covered 22 actions. On the 19 with usable inputs, the candidate matched 10 actions and the most-frequent-action baseline matched eight. When the demonstrator chose a different action, the candidate proposed closing three times and the baseline never did. Performance on independent demonstrations remains unmeasured. The physical whole-arm trial used the demonstration-pose comparison policy. [Imitation learning evaluation scope (Korean)](docs/visual-action-learning.md)

### Which parts of the arm did the camera pipeline locate?

![A recorded pair in Rerun. The side view shows arm parts and the object, and the gripper view shows both jaws around the object.](docs/assets/rerun-wide-arm-pair.jpg)

With a wider field of view, the old overlay missed the upper arm and forearm even when both were clearly visible. I located the upper arm using the elbow housing and both rail edges, and the forearm using surface markers and the material connecting them to the wrist. On seven frames from a manual grasp, I checked 28 premarked points per part. Correctly colored points rose from zero on each link to 18 on the upper arm and 24 on the forearm. Some boundaries still disappear at high poses. The overlay lets an observer inspect detections. The action model used the two original camera images. [Part-level results and pose limitations (Korean)](docs/live-observation.md#광각-부품-표시-검증) · [Front and rear policy trials and manual demonstrations (Korean)](docs/relative-action-selection.md#2026-11-21-앞뒤-배치와-광각-수동-시연)

In a separate deep learning experiment, I trained a Faster R-CNN MobileNetV3 detector on the object and gripper. On six images from a new session, the original model recovered the pair, relative position and direction in 0/4 applicable images for each measure. After adding the session to training, all three measures reached 8/8 on the combined training images (12 total). The updated detector still needs an independent session for evaluation. [Training and session-level results (Korean)](docs/evidence/2026-10-30-cv-development.md)

## Translating a research idea into action selection and a physical policy

The design principle I drew from Ebert et al.'s *Visual Foresight* was to compare candidate outcomes, execute one action and decide again from a new image. On this arm, I predicted changes in observable states such as object position, arm markers and jaw spacing. Comparing image-and-command models with per-command means and no-change baselines helped assess the information that each state representation added to action selection. [Research and design decisions (Korean)](docs/research/visual-action-learning.md) · [Model and baseline comparison (Korean)](docs/evidence/2026-11-04-m4-action-prediction.md)

In one physical wrist (M2) trial with a fixed view, a single command selected by a frozen model reduced image-space target-direction error from **5.479° to 0.967°**. For object manipulation, I connected joint-specific models that predict the next change from current observations and candidate commands, then compare movement with stopping against each stage's goal. [Physical M2 selection (Korean)](docs/evidence/2026-10-31-first-model-goal-approach.md) · [Model-selected grasp, lift and release (Korean)](docs/evidence/2026-11-15-prepared-scene-model-grasp-lift-release.md)

The whole-arm execution policy combines **comparison of current observations with demonstrated poses, a prescribed stage order and visual stopping conditions**. The host selects shoulder and gripper actions; the ESP32 enforces output, time and angle limits and stops the motors. I connected the sequence through visually stopping gripper opening, checking release on both camera images captured after cutoff, and withdrawing the empty arm. [Whole-arm execution (Korean)](docs/whole-arm-cycle.md) · [Release assessment code](learning/whole_arm_release.py) · [Device stage and output handling](src/control/whole_arm_service.cpp)

In **Rerun**, I replayed both camera views alongside measurements to compare predictions with physical responses. In **W&B**, I recorded model and baseline comparisons and stage-level outcomes in reports. The screens below show predicted and observed object rise after a shoulder command, and changing jaw spacing over three closes. [Replay and experiment comparison tools (Korean)](docs/robot-visualization.md)

| Rerun — video, predictions and measurements | W&B — model and stage comparisons |
| --- | --- |
| [![Rerun replay of predicted and observed rise after a shoulder command](docs/assets/arm-rerun.png)](docs/assets/arm-rerun.png) | [![W&B report comparing three closes with the jaw-gap target](docs/assets/arm-wandb.png)](docs/assets/arm-wandb.png) |

## Closing the loop from sensor feedback to physical stopping

The shoulder (M4) is the only one of the OWI-535's five DC axes with direct joint-angle feedback. I measured coasting after output cutoff and implemented direction-dependent early cutoff, followed by an AS5600 reading and correction after settling. Across 230–245°, the controller reached its targets in 11/11 trials unloaded and 11/11 with a 23.10 g load. Mean absolute errors between the targets and settled sensor readings were **0.132° and 0.155°**, respectively. Through the Raspberry Pi's physical `ros2_control` path, an operator-confirmed 250.00° target also brought the shoulder to rest at 249.96°. [Controller measurements](docs/evidence/2026-06-28-m4-shoulder-closed-loop.en.md) · [Physical ROS2 interface](docs/evidence/2026-07-13-m4-physical-ros2-control.en.md)

For teleoperation, I added lifecycle management that treats start, keep-alive and stop requests as one gesture. The controller rejects renewals for closed gestures so a late request after button release cannot restart the motor. I verified that request sequence in a native regression test. This control path became the basis for connecting demonstrator input to actual motor activity. [Regression test](tests/native/test_manual_control_lease.cpp) · [Controller behavior](OPERATIONS.en.md)

## Comparing the physical arm and simulators through shared geometry

I assembled a common geometry file from physical measurements, assembly drawings and photographs, then compared forward and inverse kinematics (FK and IK) with URDF coordinates. For two demonstrations, I used apparent link lengths in each first frame as references, then estimated joint positions in later frames from shoulder sensor changes and the visible forearm direction. This comparison distinguished the fixed tool frame from the actual jaw tip, whose position changes as the gripper opens. [Dimensions and image comparison (Korean)](docs/arm-calibration.md) · [Shared geometry file](ros2_ws/src/motionbrain_ros_bridge/motionbrain_ros_bridge/arm_geometry.json)

I inspected the same arm model in three tools. **RViz** showed links, joint axes and coordinate frames. **Gazebo** provided a scene for checking the geometry of the imported SDF model. In **MuJoCo**, I rendered the model and numerically compared its end-effector frame (`tool0`) with the URDF and kinematics calculations. The screens below display the arm built from this shared geometry. [Tool setup and validation (Korean)](docs/robot-visualization.md)

| RViz — links and frames | Gazebo — virtual scene | MuJoCo — model and end-effector comparison |
| --- | --- | --- |
| [![OWI-535 link model in RViz](docs/assets/arm-rviz.png)](docs/assets/arm-rviz.png) | [![OWI-535 arm in a Gazebo scene](docs/assets/arm-gazebo.png)](docs/assets/arm-gazebo.png) | [![OWI-535 model in MuJoCo](docs/assets/arm-mujoco.png)](docs/assets/arm-mujoco.png) |

## From task-state interpretation to language-conditioned actions and sim-to-real

I applied a **vision-language model (VLM)** to interpreting task states in a recorded demonstration. For offline assessment, I grouped 55 camera pairs from one demonstration into eight clips and compared the final “released and standing” reading with the on-site observation. This is the starting point for a **vision-language-action (VLA)** direction connecting observations, language instructions and actions. The planned evaluation asks whether changing only the instruction in the same scene changes action selection accordingly. [Visual state assessment and action learning design (Korean)](docs/visual-action-learning.md)

The next use of simulation is to compare physical and virtual trajectories under the same motor commands and calibrate load, delay and contact responses. Building on this, I plan a sim-to-real evaluation comparing a policy learned through **reinforcement learning (RL)** with the current physical policy on the same task. The existing connection between control, data, models and physical observations provides the foundation for this extension. [Research and evaluation plan (Korean)](docs/research/visual-action-learning.md) · [Public source checks and builds](OPERATIONS.en.md)
