"""저장된 관측 전용 자료를 읽고, 웹 관제용 JSON을 표준 출력으로만 보낸다."""
import argparse
import base64
import hashlib
import io
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from learning.dual_view_capture import gripper_image, side_image, verified
from learning.gripper_camera_dataset import _validate_frame


def require(condition):
    if not condition:
        raise ValueError("관측 전용 기록의 식별자, 시각 또는 입력 조건이 일치하지 않습니다.")


def frame_key(view, source_id, image_sha):
    # 관측 번호는 세션마다 반복된다. 원본 식별자는 웹에 노출하지 않는다.
    raw = json.dumps([view, source_id, image_sha], separators=(',', ':')).encode()
    return view + '-' + hashlib.sha256(raw).hexdigest()


def frame(name, image, record, origin):
    output = io.BytesIO()
    image.convert('RGB').save(output, format='JPEG', quality=90)
    return dict(frameId=name, image='data:image/jpeg;base64,' + base64.b64encode(output.getvalue()).decode(),
                earliestMs=(record['sourceEarliest'] - origin) * 1000,
                latestMs=(record['sourceLatest'] - origin) * 1000)


def load_pair(root, number, config):
    pair = json.loads((root / f'pair{number}.json').read_bytes())
    require(pair['executionAuthorized'] is False and pair['trainingEligible'] is False)
    side, near = pair['side'], pair['near']
    index = side['frameIndex']
    require(type(index) is int and index >= 0 and side['imageFile'] == f'frame-{index:04}.bgra.lzbitmap'
            and side['metadataFile'] == f'frame-{index:04}.json')
    require(json.loads((root / 'side' / 'host-ingress' / f'{index:04}.json').read_bytes()) == side)
    external = side_image(root / 'side', side, config)
    folder = root / 'near' / f'capture-{number:04}'
    binding = json.loads((folder / 'source-binding.json').read_bytes())
    meta = json.loads(verified(folder / 'esp32-frame.json', binding['metadataSha256']))
    require(meta['sha256'] == binding['imageSha256'])
    measured, _, boot = _validate_frame(folder, meta, verified(folder / 'esp32-frame.jpg', binding['imageSha256']),
                                        near['hostClockId'], persisted=True)
    require(binding['record'] == near and all(measured[k] == near['frame'][k]
                                               for k in ('frameId', 'pixelSha256', 'width', 'height'))
            and meta['sessionId'] == side['frameId'].rsplit(':', 1)[0]
            and meta['hostClockId'] == near['hostClockId']
            and meta['requestStartedAt'] == near['sourceEarliest']
            and meta['receivedAt'] == near['sourceLatest'])
    gripper = gripper_image(folder, binding)
    checked = pair['checkedAt']
    for item in [side, near]:
        times = (item['sourceEarliest'], item['sourceLatest'], checked)
        require(all(type(t) in (int, float) and math.isfinite(t) for t in times)
                and times[0] <= times[1] <= times[2])
    oldest = min(side['sourceEarliest'], near['sourceEarliest'])
    latest = max(side['sourceLatest'], near['sourceLatest'])
    require(pair['age'] == checked - oldest and pair['skewBound'] == latest - oldest
            and pair['fresh'] is (pair['age'] <= 0.69 and pair['skewBound'] <= 0.69))
    return pair, external, gripper, (meta['sessionId'], meta['hostClockId'], boot), meta['sha256']


def convert(root, plan, ambiguous):
    require(plan['maxAge'] == plan['maxSkew'] == 0.69)
    files = list(root.glob('pair[0-9]*.json'))
    require(1 <= len(files) <= 32 and set(ambiguous) <= set(range(1, len(files) + 1)))
    pairs = []
    used = set()
    for n in range(1, len(files) + 1):
        pair, external, gripper, identity, near_sha = load_pair(root, n, plan['external'])
        checked = pair['checkedAt']
        if n == 1:
            session, origin = identity, checked
        else:
            require(session == identity and checked > previous)
        previous = checked
        for key in [pair['side']['frameId'], pair['near']['frame']['frameId']]:
            require(key not in used)
            used.add(key)
        pairs.append(dict(checkedMs=(checked - origin) * 1000, fresh=pair['fresh'],
                          ambiguous=n in ambiguous,
                          side=frame(frame_key('side', pair['side']['frameId'], pair['side']['imageSha256']),
                                     external, pair['side'], origin),
                          near=frame(frame_key('near', pair['near']['frame']['frameId'], near_sha),
                                     gripper, pair['near'], origin)))
    return dict(schema='motionbrain.ops.observe.v1', pairs=pairs)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('plan', type=Path)
    parser.add_argument('--ambiguous', type=int, action='append', default=[],
                        help='판독 모호를 별도로 확인한 관측 번호 (1부터 시작)')
    args = parser.parse_args()
    result = json.dumps(convert(args.root, json.loads(args.plan.read_bytes()), args.ambiguous),
                        allow_nan=False, separators=(',', ':'))
    require(len(result) <= 12 * 1024 * 1024)
    print(result, end='')
