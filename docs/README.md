# MotionBrain 기술 문서와 실험 기록

[프로젝트](../README.md) · [포트폴리오](../PORTFOLIO.md) · [운영](../OPERATIONS.md) · [핀맵](../PIN_MAP.md)

## 분야별로 찾기

| 분야 | 설계와 사용법 | 결과와 검증 범위 |
| --- | --- | --- |
| 실물 집기 | [단계별 판단 기준](visual-action-learning.md#단계와-판단-기준) | [다섯 개발 시험](whole-arm-cycle.md) · [V2 탁상 기록의 첫 중단 단계](table-perception-replay.md#v2-개발-기록에서-처음-확인이-끊긴-단계) |
| 제어기와 ROS 2 | [배선과 센서](../PIN_MAP.md) · [하드웨어 인터페이스](../ros2_ws/src/motionbrain_hardware_interface/README.md) | [어깨 정지 오차](evidence/2026-06-28-m4-shoulder-closed-loop.md) · [단일 목표와 중복 거절](evidence/2026-07-13-m4-physical-ros2-control.md) |
| 행동 학습 | [시연과 실제 출력 연결](manual-data-collection.md) · [후보 비교](offline-action-selection.md) | [팔꿈치 이동 예측](visual-action-learning.md#팔꿈치-이동-예측과-두-기준선) · [사람이 고른 동작 예측](visual-action-learning.md#수동-시연에서-다음-행동-예측) |
| 영상 판독 | [턱과 물체의 상대 위치](table-perception-replay.md) · [VLM 비교 도구](../tools/compare_vlm_measurements.py) | [닫기·접근·보류 판단](table-perception-replay.md#개발-영상의-판단-결과) · [영상과 측정 설명의 기여](visual-action-learning.md#관찰과-상태-판단을-분리한-비교) |
| VLM 실험 | [접근 전 작업대 확인](evidence/2026-12-31-vlm-start.md) · [한국어로 물체 선택하기](vlm-object-selection.md) · [두 카메라 판독 비교](#vlm-실험-찾아보기) | [가림과 판독 보류](evidence/2026-12-31-dual-view-hybrid.md) · [동작 전후 사진에서 두 모델 비교](evidence/2026-12-31-dual-view-model-comparison.md) |
| 추론 성능 | [단일 프레임 API](../services/vision/README.md) | [저장 영상의 Core ML 연산 시간과 검출 차이](../services/vision/README.md#gpu와-neural-engine을-허용하면-얼마나-빨라지는가) · [별도 무구동 촬영에서 판단 전 전달률](evidence/2026-12-28-robot-yolo.md#최적화-전후-실시간-전달률) |
| 웹 관제 | [제어기와 카메라 연결](../web/ops/README.md) | [표시 시각과 장애 확인](../web/ops/README.md#표시-시각과-장애-확인) |

**재현 범위** · [장치 없이 실행하는 검사](../OPERATIONS.md#장치-없이-검증하기)에서는 공개 코드와 합성 입력을 사용한다. 실측값을 다시 계산하려면 당시의 촬영 원본·모델·카메라 등록 자료가 필요하다. [날짜별 실험 기록](#날짜별-실험-증거)은 측정 당시의 구성과 한계를 포함한다.

## VLM 실험 찾아보기

| 질문 | 비교한 방법 | 결과와 한계 |
| --- | --- | --- |
| 한국어로 요청한 물체를 모두 찾았나? | [합성 사진으로 실행](vlm-object-selection.md#실행) · [YOLO와 Grounding DINO](vlm-object-selection.md#개방형-어휘-검출기를-쓰면-물체를-더-찾을-수-있는가) | [고정 정책의 새 사진 평가](vlm-object-selection.md#결합-정책을-고정한-뒤의-선택-결과) · [화면 오인 수정 후 같은 사진 재평가](vlm-object-selection.md#grounding-dino가-화면으로-오인한-물체를-다시-확인한-결과) |
| 턱과 기둥 사이의 틈을 구분했나? | [YOLO·SVM, OpenCV와 VLM](evidence/2026-12-30-dual-view-vlm.md) · [예시 순서](evidence/2026-12-30-dual-view-few-shot.md) | [시각 특징과 선형 분류기](evidence/2026-12-30-dual-view-linear-probe.md) · [YOLO 관심 영역](evidence/2026-12-30-dual-view-roi-probe.md) |
| 가려진 장면에서 판정을 보류했나? | [신뢰도 보정](evidence/2026-12-31-dual-view-calibration.md) · [미사용 촬영 회차 평가](evidence/2026-12-31-dual-view-holdout.md) | [윤곽 검사와 VLM의 기여](evidence/2026-12-31-dual-view-hybrid.md) · [연속으로 가린 프레임 수의 영향](evidence/2026-12-31-dual-view-temporal.md) |
| 전후 사진으로 실패를 설명할 수 있나? | [영상 계측과 Qwen의 설명](evidence/2026-12-31-dual-view-failure-review.md) | [사진 순서와 목표선을 바꿔 Qwen과 Gemma 비교](evidence/2026-12-31-dual-view-model-comparison.md) |

## 별도 버전의 영상 분석

아래 링크는 실험 당시 버전으로 연결한다. 해당 버전의 실행 환경과 입력 조건을 확인해야 한다. 저장 영상 판독과 가상 장치의 결과는 실물 집기 성공률에 합산하지 않는다.

| 실험 | 확인할 내용 |
| --- | --- |
| [비대칭 간격과 가림 비교](https://github.com/ParkJsoo/motionbrain/blob/a5283eff3bfb13364f9182a5bb017984d83004ba/docs/visual-action-learning.md#비대칭-간격-검사-전후-비교) | 기둥이 한쪽으로 치우친 장면과 턱을 가린 합성 장면에서 허용 간격만 넓혔을 때의 차이를 확인한다. |
| [시연의 들기·하강·열기 판독](https://github.com/ParkJsoo/motionbrain/blob/a5283eff3bfb13364f9182a5bb017984d83004ba/docs/visual-action-learning.md#배경이-이어진-들기-장면의-재평가) · [접근 영상의 OpenCV와 VLM](https://github.com/ParkJsoo/motionbrain/blob/a5283eff3bfb13364f9182a5bb017984d83004ba/docs/visual-action-learning.md#별도-접근-영상에서-opencv와-vlm의-판독-비교) | 같은 개발 시연의 재평가와 별도 접근 장면에서의 밀착·간격 판독을 구분한다. |

## 가상 작업장

[실행과 설계](fleet-simulation.md)

두 고정 팔의 검사 공정과 물체 분류는 모의 환경에서 시험했다. 동일 배치 10개에서 규칙은 7개를 분류하고 3개를 보류했다. 기존 고정 정책은 10개 모두 집게를 닫기 전에 보류했다. 별도 Gazebo 대조 2회는 보유를 확인했지만 해제 구간 접촉 기록이 빠져 최종 분류를 판정할 수 없었다.

| 실험 | 확인할 내용 |
| --- | --- |
| [Open-RMF 모의 배차](fleet-simulation.md#8a-office-실행과-기록-검증) | 가상 이동로봇의 배송과 순찰 기록을 고정형 팔의 검사 공정과 구분한다. |
| [가상 팔 두 대의 설비 공유](fleet-simulation.md#8d-고정-팔-작업장-실행) | ROS 2 관측 단절 시 설비 점유와 다음 팔의 명령을 어떻게 처리했는지 확인한다. |
| [MuJoCo 분류 비교](fleet-simulation.md#고정-조건-비교-결과) · [Gazebo 접촉 대조](fleet-simulation.md#gazebo-ros-2-접촉-대조) | 처음 닫을지 판단한 결과와 이후 정해진 궤적의 결과, 해제 중 기록 누락을 구분한다. |

## 팔 모델·보정과 결과 재생

| 문서 | 역할 |
| --- | --- |
| [가상 로봇팔 100대 병렬 학습](parallel-arm-training.md) | Gazebo·MuJoCo에서 M4·M3 목표 자세 학습, 저장 정책과 기준선 비교 |
| [Gazebo 정책 검증](gazebo-policy-validation.md) | 가상 영상으로 후보를 고르고 제한된 명령을 확인하는 범위 |
| [로봇·학습 시각화 도구](robot-visualization.md) | RViz·Gazebo·MuJoCo의 같은 팔 모델 표시, Rerun의 두 카메라 평가 재생, W&B 지표 기록·게시 |
| [두 카메라 실시간 표시와 부품 검증](live-observation.md#광각-부품-표시-검증) | 수집 프레임의 색·윤곽 표시, 부품별 검출 빈도와 원본 기준점 비교 |
| [실물 치수와 관절 기준](arm-calibration.md) | 공통 기하 프로필, 사진 자세 근사, 촬영별 첫 프레임 등록·HTTP 사후 감사, M4 읽기 전용 근사 기준점 후보 |
| [ROS2 하드웨어 인터페이스](../ros2_ws/src/motionbrain_hardware_interface/README.md) | 추정·실측·확인형 M4 명령의 구현 범위 |

가상 팔의 표시와 실제 평가 재생은 실시간 실물 자세 연동·가상 학습과 구분한다. 정밀 관절 영점·카메라 좌표·질량·구동 반응·팔 충돌·집게 접촉은 보정 완료 상태가 아니다.

## 행동 수집·학습과 후보 비교

| 문서 | 역할 |
| --- | --- |
| [시각 행동 학습](visual-action-learning.md) | 관측·예측·기구학의 역할과 개발 단계별 평가 |
| [에피소드별 오프라인 비교](evidence/2026-11-22-offline-episode-comparison.md) | 동일 명령의 양안 반응 예측, 왕복 자료의 관측 범위, 집기·놓기 행동 선택 |
| [왕복 중간 구간과 닫기 목표 대조](evidence/2026-11-22-sweep-goal-response.md) | 색 표식의 시연 간 회전 전이, 관절별 목표 접근량, 시뮬레이터 대조 |
| [반복 실험 파이프라인](experiment-pipeline.md) | 단발 수집과 관측·학습 적격 분리, 고정 후 평가·버전 비교와 수동 접촉 탐색 |
| [관절별 수동 수집](manual-data-collection.md) | 수집 화면·재생, M4 데이터셋 변환·학습·평가 사용법 |
| [물체·집게 상대 상태](relative-action-selection.md) | 수동 점·등록 특징의 별도 계약, 관절/자세별 모델과 고정 평가·질의 |
| [외부 영상의 팔 표식 상태](projected-arm-learning.md) | 물체 없는 팔의 네 픽셀 상태 학습·고정 평가와 별도 관측 계약 |
| [순차 접근·닫기 코어](model-grasp-trial.md) | 고정 모델 선택·접촉 후 들기 연결, 등록 특징·원호 관측과 실물 미검증 범위 |
| [M4 위 방향 전용 경로](m4-up-commissioning.md) | 일반 수집기와 분리한 수동 식별·들기 모델, 고정 평가·선택 들림과 실행 실패의 구분 |
| [현장 감독 수집](supervised-action-collection.md) | 기존 M2 정착 전후 17개 자료와 개발 평가 계약 |
| [오프라인 행동 선택](offline-action-selection.md) | 저장 모델의 후보 순위·hold·abstain, 저장 상태 재생과 정책 평가 한계 |
| [시각 행동 수집기](visual-action-collection.md) | 행동 ID·영상 구간·실패 기록·감사와 공개 단발 CLI의 계약. 별도 반복 실측 경로와 구분 |
| [집게 자동 관측·개발 학습](development-gripper-observer.md) | fresh 원본 연결·명시적 개발 학습·고정 모델 질의와 기본 제어 사용 제한 |
| [유한 작업의 자동 연결](batch-model-sequence.md) | 관절별 수집·관측·학습·고정 평가, 예산·실패 보존과 실행 경계 |
| [기존 행동 데이터 계약](data-pipeline.md) | 구현된 M4·물체 박스 데이터 검증과 학습 CLI |
| [연구 근거](research/visual-action-learning.md) | 관련 연구의 실험 조건·대안·적용 아이디어와 현재 장치의 차이 |

## 영상 계측·인식과 진단

| 문서 | 역할 |
| --- | --- |
| [탁상 관측 재생](table-perception-replay.md) | 두 영상의 변화와 닫기·접근·보류 판단 근거 |
| [고정 배경 기준 관측](background-normalized-observation.md) | 카메라 구도 변화에 대한 집게 좌표 보정과 오프라인 검증 |
| [단일 프레임 추론 API](../services/vision/README.md) | 저장 영상 입력, Docker와 Core ML 실행, 검출 일치와 처리 지연 |
| [유한 출력 프로파일](finite-output-profile.md) | M2 고정 출력 구현·실물 시운전과 계측 거부·불확실성 검토 |
| [M4 장치 목표 가드](m4-device-goal-guard.md) | 기본 비활성 장치 정지·호스트 연결과 배포·실물 검증 경계 |
| [무명령 관측 반복성](stationary-repeatability.md) | 관측창·조명 조건 비교와 측정 변동 해석의 한계 |
| [Mac 카메라 계측](mac-direct-camera.md) | 영상·USB 시각 연결 도구와 계측 결과 |
| [화면 표식의 오프라인 시간 검증](optical-challenge-offline.md) | 기존 계약을 위한 선택적 합성 실험. 물리 노출 인증이나 새 행동 학습의 선행 조건이 아님 |
| [대상 물체·집게 오프라인 CV](offline-cv.md) | 저장 라벨·예측의 검출 및 상대 위치 채점 |
| [제한된 CV 개발 학습](bounded-cv-training.md) | 단일·혼합 세션의 유한 학습 실행기 |
| [저장 체크포인트 평가](checkpoint-evaluation.md) | 확정 이미지 집합의 모델 평가 실행기 |
| [OV2640 진단](ov2640-register-diagnostic.md) | 보류된 센서 전용 진단. 외부 카메라 행동 학습의 선행 단계가 아님 |

## 날짜별 실험 증거

| 날짜·기록 | 확인할 내용 |
| --- | --- |
| [2026-06-28 M4 위치 제어](evidence/2026-06-28-m4-shoulder-closed-loop.md) · [English](evidence/2026-06-28-m4-shoulder-closed-loop.en.md) | 하중별 최종 회귀와 그 이전 실패, 제한된 각도 범위 |
| [2026-07-13 ROS2 M4 실물 경로](evidence/2026-07-13-m4-physical-ros2-control.md) · [English](evidence/2026-07-13-m4-physical-ros2-control.en.md) | 확인형 단일 목표 실행과 중복·비활성 요청 거부 |
| [2026-10-15 유한 관측](evidence/2026-10-15-bounded-observation.md) | 실행 7요청·미실행 13요청을 구분한 신선도·저장 실패 |
| [2026-10-15 카메라 부팅 진단](evidence/2026-10-15-camera-boot-watchdog.md) | 호스트명·타임아웃 단위 수정과 미확정 장애 원인 |
| [2026-10-17 빈 HTTP 연결](evidence/2026-10-17-idle-http-client.md) | 초기 연결 대기 수정과 남은 통신 실패 |
| [2026-10-17 관찰 기반 파지](evidence/2026-10-17-lipbalm-repetitions.md) | 수동 명령으로 수행한 파지와 반복·보정 |
| [2026-10-30 인식 개발](evidence/2026-10-30-cv-development.md) | 학습 12장 결과, 남은 중복 오탐, 일반화 검증과의 구분 |
| [2026-10-31 첫 행동 예측](evidence/2026-10-31-first-action-prediction.md) | M2 32개 전이, 논리 그룹 분할, 기준선 비교와 한계 |
| [2026-10-31 첫 모델 목표 접근](evidence/2026-10-31-first-model-goal-approach.md) | 모델 선택 M2 명령 단발의 목표 오차 변화와 반복 검증 한계 |
| [2026-11-04 HTTP 응답 지연](evidence/2026-11-04-http-response-gap.md) | 연결 종료·본문 재조립 지연의 구분과 수정 범위 |
| [2026-11-04 M4 행동 예측 평가](evidence/2026-11-04-m4-action-prediction.md) | 학습 18건·후속 18건, 명령별 평균과 영상 모델 비교, 중단 분모·평가 한계 |
| [2026-11-04 집게 상대 상태 학습](evidence/2026-11-04-gripper-relative-learning.md) | 첫 M1 8시도·5완료·3실패, 수동 주석 4건 학습·고정 후 1건 평가와 무변화 기준의 한계 |
| [2026-11-05 관절별 상대 상태 학습](evidence/2026-11-05-multi-joint-relative-learning.md) | 33건 확보·24건 학습·9건 후속 평가, 범위 거절·미구동 실패·미시작과 한계 |
| [2026-11-06 M3·M4 표식 학습](evidence/2026-11-06-projected-arm-m3-m4-learning.md) | 학습 9건·4건, 고정 후 관측 품질·상태 범위 거절과 미평가 분모 |
| [2026-11-07 M1 구동 전 예측 확인](relative-action-selection.md#2026-11-07-자세를-분리한-학습과-구동-전-예측-확인) | 자세별 분리 학습, 고정 후 새 1건 비교와 무변화 기준·지원 범위의 한계 |
| [2026-11-08 닫기→들기 연결의 관측·입력 범위](evidence/2026-11-08-close-lift-integration.md) | M1 수집 4·준비 3회와 새 계약 재감사·고정 모델, 평가·선택·연결 0회, 관측 모호함과 범위 거절 |
| [2026-11-09 M1 턱축 평가와 수동 접촉 시험](evidence/2026-11-09-shaft-evaluation-and-contact-probe.md) | 모델 버전·기준선 비교, 수동 접촉·상승 시험의 분모와 실패·관측 한계 |
| [2026-11-12 M3 목표 부근 예측](evidence/2026-11-12-m3-goal-prediction.md) | 자동 관측·조건별 모델·기준선, 고정 후 평가와 조건부 보완의 미완료 분모 |
| [2026-11-13 M1 모델 선택 닫기](evidence/2026-11-13-model-selected-m1-close.md) | 수동 9명령과 분리한 모델 닫기 1명령, 예측·기준선·실측 비교와 목표 미도달·후속 지원 한계 |
| [2026-11-15 준비된 장면의 모델 선택 집기·들기·해제](evidence/2026-11-15-prepared-scene-model-grasp-lift-release.md) | 수동 준비·수집과 구분한 닫기 3·들기 1·내려놓기 1·열기 1의 연결, 약 3.58초 보유 관측과 전체 실패·미시작 분모 |
| [2026-12-02 정지 관측과 집기 전 접근](evidence/2026-12-02-stationary-approach.md) | 정책이 접근 후 멈춘 두 시험, 다른 배치의 팔꿈치 예측, 감독 손목 시험의 양안 간격 변화 |
| [2026-12-28 YOLO 검출과 추적](evidence/2026-12-28-yolo-tracking.md) | 보행자 영상에서 검출 주기·추적·추론 엔진에 따른 속도와 위치 오차 |
| [2026-12-28~29 로봇팔 영상 검출](evidence/2026-12-28-robot-yolo.md) | 기둥·집게 검출, 가림 대조와 실시간 판단 전 전달 여부 |

각 기록에는 조건·실패·분모·재현 한계를 남긴다. 비공개 원본 이미지·실행 응답은 이 공개 저장소에 포함하지 않는다.

## 공개 미디어

- [전체 팔 자율 시험 장면](assets/whole-arm-cycle.jpg) · [MP4](assets/whole-arm-cycle.mp4). 고정 구도에서 집기부터 해제 후 후퇴까지 진행한 5회차의 공개용 편집본. 자세와 작업 결과는 [실물 판독](whole-arm-cycle.md)을 함께 본다.
- [프로젝트 개요도](assets/overview.svg) · [English](assets/overview.en.svg). 공개 기하·표시 자세와 수집→예측→제한 실행의 흐름을 표현한 벡터 도식. 실물 사진이나 실시간 연동 화면이 아니다.
- [원격조작 GIF](assets/demo/motionbrain-demo.gif) · [MP4](assets/demo/motionbrain-demo.mp4). 2026-06-08 고정 태그의 약 54초 편집 시연. 손동작·버튼 원격조작과 조명 동작을 보여주며, 학습 정책의 자율 조작 성과가 아니다.
- 현재 OWI-535 외형 모델을 표시한 [RViz](assets/arm-rviz.png) · [Gazebo](assets/arm-gazebo.png) · [MuJoCo](assets/arm-mujoco.png). 실물 관측과 모델 평가 자료는 [Rerun](assets/arm-rerun.png)과 [W&B](assets/arm-wandb.png)에서 볼 수 있다. [도구별 표시·측정 범위](robot-visualization.md)

영상·그림은 위 범위의 설명 자료이며 현재 장치 연결 상태를 표시하지 않는다.
