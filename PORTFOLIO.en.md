# MotionBrain | From motor control to a web console

[한국어](PORTFOLIO.md) · [90-second introduction](docs/assets/motionbrain-90s-en.mp4?raw=true) · [Project overview](README.en.md)

For this independent project on a five-axis OWI-535 arm, I designed and built **the motor firmware, software for analyzing motion from two cameras, and a web console for operating the arm and checking command responses**.

## The arm set the block down. Why did the trial fail?

![Physical trial 5 at the start, during the lift and after the arm moved away](docs/assets/whole-arm-cycle.jpg)

A person prepared the starting pose. The arm followed a preset sequence, comparing both camera views and the shoulder angle with demonstration poses. The final frame showed the block upright on the table. All motor outputs were off. The trial still failed.

I **checked release and retreat separately**. The external view showed the block back at table height. The gripper view showed a gap on both sides. But when the policy decided to end the retreat, the shoulder angle was 1.67° short of the required threshold. The recording ended too soon to establish whether the block stayed upright.

[Trial record (Korean)](docs/whole-arm-cycle.md) · [Release logic](learning/whole_arm_release.py)

## Control | Measuring motion after motor cutoff

The shoulder kept moving after the controller reported success. I measured different amounts of travel after cutoff in each direction, introduced direction-specific early cutoff and checked the sensor again after settling. That controller also allowed a limited number of corrections for residual error. In the final series on one fixed shoulder mount, it settled within tolerance on all 11 attempts unloaded and all 11 with 23.10 g.

I also used gesture IDs and sequence numbers to prevent a delayed renewal from restarting the motor after button release. In ROS 2, I separated target proposals from operator confirmation and prevented reuse of a consumed proposal.

[Shoulder measurements](docs/evidence/2026-06-28-m4-shoulder-closed-loop.en.md) · [Teleoperation regression tests](tests/native/test_manual_control_lease.cpp) · [ROS 2 hardware trial](docs/evidence/2026-07-13-m4-physical-ros2-control.en.md)

## Action learning | Finding errors that an overall score hides

One button press can generate many network requests. I grouped those requests by gesture and checked them against motor output. For motion prediction, I used the pre-action images and intended command as inputs. Images recorded after stopping supplied the displacement labels.

In a separate experiment, a behavior cloning model matched the operator's next action more often than a most-frequent-action baseline. On 3 of the 19 scored examples, though, it proposed closing the gripper when the operator chose something else. I tracked those proposals separately from overall matches. The arm in the physical trial used demonstration poses and stage rules.

[Mapping gestures to output (Korean)](docs/manual-data-collection.md) · [Motion prediction and baselines (Korean)](docs/visual-action-learning.md#팔꿈치-이동-예측과-두-기준선) · [Behavior cloning evaluation (Korean)](docs/visual-action-learning.md#수동-시연에서-다음-행동-예측)

## Vision | Checking what faster inference misses

I combined YOLO detections with OpenCV color and contour checks and compared Core ML configurations on identical inputs. With FP16, enabling the Neural Engine was faster than enabling the GPU but missed the gripper in one additional frame out of 48. I kept the service defaults.

To check whether detections arrived in time, I ran both cameras and the detector with the motors off. I compared only results available before the existing policy made its decision. Faster image preparation left the number of late results unchanged.

I used OpenCV to check gaps at the jaw tips and distinguish both jaws from a dark background. This improved recognition of the [lift, lowering and opening sequence (Korean)](docs/visual-action-learning.md#배경이-이어진-들기-장면의-재평가) from four to six of eight manual demonstrations. On [separate approach images (Korean)](docs/visual-action-learning.md#별도-접근-영상에서-opencv와-vlm의-판독-비교), OpenCV identified gaps on both sides in 24 of 32 pairs and abstained on eight. Given images alone, Qwen2.5-VL 3B and 7B missed all eight. With a height description, 3B matched five pairs before magnification and five after. Only two matched in both views.

[Detection and acceleration (Korean)](services/vision/README.md#gpu와-neural-engine을-허용하면-얼마나-빨라지는가) · [Live timing with motors off (Korean)](docs/evidence/2026-12-28-robot-yolo.md#최적화-전후-실시간-전달률) · [Removing images from VLM inputs (Korean)](docs/visual-action-learning.md#관찰과-상태-판단을-분리한-비교)

## VLMs | Selecting objects and judging motion

I built a tool that takes a Korean request such as “Find both the mug and the pen.” Qwen2.5-VL 7B interprets the request, and the tool returns matching locations from Grounding DINO detections. The detector mistook a notebook for a screen, so the tool excluded the pen on it. After I added a [second check of the object and its surroundings (Korean)](docs/vlm-object-selection.md#grounding-dino가-화면으로-오인한-물체를-다시-확인한-결과), complete selections rose from 10 to 14 of 18 requests on the same three public photos. The tool abstained on the four requests that required a pencil.

On saved robot footage, I tested **whether a vision-language model (VLM) could improve the existing checks**.

| Question | Result on saved images |
| --- | --- |
| [Could the system identify more gaps between the jaws and the block? (Korean)](docs/evidence/2026-12-31-dual-view-hybrid.md) | OpenCV contour rules identified 40 of 41 image pairs with visible gaps on both sides. Requiring agreement from a linear classifier trained on frozen Qwen visual features reduced that count to 38, with three abstentions. |
| [Could a model describe what changed between two frames? (Korean)](docs/evidence/2026-12-31-dual-view-model-comparison.md) | Qwen2.5-VL 7B and Gemma 3 4B each got every scored detail right in just one of 28 intervals. Both missed the block falling over. |

The object selection demo runs on saved photos. I kept robot control and automatic failure assessment independent of VLM outputs.

[Run the demo with synthetic images (Korean)](docs/vlm-object-selection.md#실행) · [Candidate selection code](tools/dino_selection.py) · [Evaluating calibration on held-out recordings (Korean)](docs/evidence/2026-12-31-dual-view-holdout.md)

## Operations | Recovering without repeating a command

The [local console (Korean)](web/ops/README.md) pairs a dual-camera control window with a read-only dashboard. The operator opens the dashboard before arming. Both windows share the same observations without polling the controller twice.

[![Two camera feeds and the shoulder angle graph on the left, with the M4 raise button and command log on the right](docs/assets/robot-console.png)](docs/assets/robot-console.mp4?raw=true)

*[Watch the arm in operation · 13.3 seconds](docs/assets/robot-console.mp4?raw=true) · The incident count includes earlier sessions.*

About nine seconds in, the operator releases the shoulder (M4) raise button. The log on the right shows all five outputs off while the controller remains ARMED. After the operator selects DISARM, the dashboard on the left shows the controller returning to IDLE.

In a separate hardware test, the controller acknowledged the operator’s release of the elbow button. The next output check timed out and the gateway requested DISARM. To trace incidents like this, I recorded command submission, acknowledgement and five-axis output verification separately and linked them to nearby observations. Reconnecting never repeats a movement with an unknown outcome.

I connected the physical controller and both cameras and verified that both windows received new frames. I reproduced [delayed release checks and overlapping commands (Korean)](web/ops/README.md#검증-범위) in isolated tests. After the release update, manual operation logs showed all five outputs off after both elbow releases, one in each direction. I did not measure travel or mechanical stopping time.
