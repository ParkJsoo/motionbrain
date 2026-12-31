"""V2 단발 접근을 시작하기 전, 외부 화면에서 작업 배치가 맞는지 한 번 확인한다."""
import hashlib
import json
from pathlib import Path
import time

import cv2
import numpy as np
from PIL import Image

from learning.action_execution import SEQUENCE_V2
from learning.instruction_guard import APPROACH, instruction_hold
from learning.open_side_approach import LEGACY_SIDE_VIEW
from learning.robot_yolo import CROP, SIZE
from learning.pink_prism_height import open_scene_prism_candidate
from tools.grounding_dino import WEIGHTS_SHA, iou, load_components, reduce_boxes

VERSION = 'single_pillar_v1'
PROMPT = 'human hand. pink block. cup. screwdriver. scissors.'
# 선택·갱신·사후 관측 각 3초와 단발 출력, OFF 조회 및 전환을 위한 시작 여유.
EXECUTION_RESERVE = 15.


def validate(plan):
    config = plan['vlmStart']
    if (not isinstance(config, dict) or set(config) != {'version', 'modelDir'}
            or config['version'] != VERSION or not isinstance(config['modelDir'], str)
            or not Path(config['modelDir']).is_absolute()
            or plan.get('controllerProfile') != SEQUENCE_V2 or plan.get('taskInstruction') != APPROACH
            or instruction_hold(APPROACH, plan.get('profiles'))
            or plan.get('external', {}).get('viewConfigurationId') != LEGACY_SIDE_VIEW
            or type(plan.get('maxActions')) is not int or plan['maxActions'] != 1
            or any(k in plan for k in ('tableGrip', 'phase1M3Pilot', 'pickTrial'))
            or any(plan.get(k) is not True for k in ('poseAwareCandidates', 'ackAlignedGripperCapture'))
            or 'responsePolicy' not in plan):
        raise ValueError('invalid_vlm_start_plan')
    return Path(config['modelDir'])


def workspace(side):
    if side.size != (1920, 1080):
        raise ValueError('unexpected_side_dimensions')
    return cv2.resize(np.asarray(side.crop(CROP).convert('RGB')), (SIZE, SIZE), interpolation=cv2.INTER_AREA)


def load_screen(folder):
    import torch
    processor, model = load_components(folder)

    @torch.inference_mode()
    def detect(rgb):
        image = Image.fromarray(rgb)
        inputs = processor(images=image, text=PROMPT, return_tensors='pt')
        row, = processor.post_process_grounded_object_detection(
            model(**inputs), inputs.input_ids, threshold=.40, text_threshold=.30,
            target_sizes=[(image.height, image.width)])
        # 겹치는 손과 기둥을 하나로 합치지 않는다.
        return reduce_boxes(row, image.size, suppress=False)
    return detect


def inspect_scene(rgb, detect):
    start = time.monotonic()
    boxes = detect(rgb)
    candidate = open_scene_prism_candidate(rgb)
    reason = 'target_missing_or_ambiguous'
    if any('hand' in b['phrase'] or 'human' in b['phrase'] for b in boxes):
        reason = 'hand_detected'
    elif any(b['phrase'] != 'pink block' for b in boxes):
        reason = 'unexpected_object'
    elif len(boxes) == 1 and candidate is not None:
        x, y, w, h = candidate
        reason = ('scene_matches' if iou(boxes[0]['xyxy'], [x, y, x+w, y+h]) >= .5
                  else 'target_mismatch')
    return dict(version=VERSION, weightsSha256=WEIGHTS_SHA, prompt=PROMPT,
                inputRgbSha256=hashlib.sha256(rgb.tobytes()).hexdigest(), boxes=boxes,
                uprightBoxXYWH=candidate, reason=reason,
                inferenceMs=round((time.monotonic()-start)*1000, 2))


def scene_changed(before, after):
    # 거친 장면 전환만 찾는다. 작은 물체나 사람의 부재를 보증하지 않는다.
    changed = np.max(cv2.absdiff(before, after), axis=2) > 40
    return bool(np.count_nonzero(changed) > changed.size * .005)


def screen_start(plan, root, camera, stopping, until, read_image, detect, *,
                 executing=False, cancelled=None, clock=time.monotonic):
    """최초 OFF 확인을 요청하기 전까지 실행한다. 검사 화면을 동작 판단에 전달하지 않는다."""
    started = clock()
    cancelled = cancelled or stopping.is_set
    deadline = min(until, started + 12)
    evidence = dict(reason='screen_failed', startedAt=started, controlEligible=False)

    def latest(after):
        while not cancelled() and clock() < deadline:
            camera.check()
            with camera.lock:
                frame = camera.frames[-1].copy()
            if frame['sourceEarliest'] > after:
                rgb = workspace(read_image(camera.root, frame, plan['external']))
                if not 0 <= clock() - frame['sourceEarliest'] <= plan['maxAge']:
                    raise ValueError('stale_vlm_start_frame')
                return frame, rgb
            stopping.wait(.005)
        raise TimeoutError('vlm_start_interrupted')

    try:
        first, before = latest(started)
        evidence.update(frameId=first['frameId'], sourceEarliest=first['sourceEarliest'])
        result = inspect_scene(before, detect)
        finished = clock()
        evidence.update(result, answeredAt=finished)
        if cancelled() or finished >= deadline:
            evidence.update(reason='screen_expired')
        elif result['reason'] == 'scene_matches':
            evidence.update(reason='recheck_failed')
            second, after = latest(finished)
            evidence.update(recheckFrameId=second['frameId'], recheckSourceEarliest=second['sourceEarliest'])
            if scene_changed(before, after):
                evidence.update(reason='scene_changed')
            elif cancelled() or clock() >= deadline:
                evidence.update(reason='screen_expired')
            elif executing and until-clock() < EXECUTION_RESERVE:
                evidence.update(reason='insufficient_capture_budget')
            else:
                evidence.update(reason='scene_matches')
    finally:
        evidence['finishedAt'] = clock()
        with (root/'vlm-start.json').open('x') as out:
            json.dump(evidence, out, allow_nan=False)
        print(json.dumps(dict(vlmStart=evidence)), flush=True)
    return (evidence['reason'] == 'scene_matches' and not cancelled() and clock() < deadline
            and (not executing or until-clock() >= EXECUTION_RESERVE))
