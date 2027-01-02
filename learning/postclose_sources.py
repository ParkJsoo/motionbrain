"""정지 원본과 동결된 표본으로 후반 주기의 영상 판독·최근접 투표를 재현한다."""
import hashlib
import io

import numpy as np
from PIL import Image

from learning.action_journal import digest
from learning.postclose_cycle import STAGES, PostcloseProposer, _jaw_binding, _require, prism_pair


class PostcloseSources:
    """검증할 원본은 (외부 ID, 근접 ID)별 RGB 배열과 근접 JPEG 원본이다.

    표본과 설정의 기준 해시는 재생 기록과 별도로 호출자가 고정한다.
    """
    def __init__(self, bank_bytes, *, bank_sha256, configuration_sha256, images):
        self.bank_bytes = bank_bytes
        self.sha256 = bank_sha256
        self.configuration = configuration_sha256
        self.images = images


def verify_sources(start, history, sources):
    """모델 근거가 기록된 경우 원본 없는 부분 재생으로 검사를 건너뛸 수 없다."""
    windows = [start, *history]
    if sources is None:
        _require(not any('nearestMse' in r or 'nearestBankRows' in r
                         for window in windows for r in window['pairs']), 'model_sources_required')
        return False
    _require(type(sources) is PostcloseSources and sources.sha256 == start['bankSha256']
             and sources.configuration == start.get('configurationSha256'), 'model_configuration_mismatch')
    proposer = PostcloseProposer(sources.bank_bytes, sources.sha256, sources.configuration)
    seen = set()
    for stage, window in zip((*STAGES, 'done'), windows):
        rows = window['pairs']
        _require(isinstance(rows, list) and len(rows) >= 2, 'missing_stationary_votes')
        for row in rows:
            _require(row['stage'] == stage, 'model_stage_mismatch')
            key = row['frameId'], row['nearFrameId']
            _require(key in sources.images, 'missing_model_images')
            rgb, jpeg = sources.images[key]
            _require(isinstance(rgb, np.ndarray) and rgb.dtype == np.uint8 and rgb.shape == (1080, 1920, 3)
                     and isinstance(jpeg, bytes), 'invalid_model_images')
            hashes = {hashlib.sha256(rgb.tobytes()).digest(), hashlib.sha256(jpeg).digest()}
            _require(len(hashes) == 2 and seen.isdisjoint(hashes), 'reused_model_image')
            seen.update(hashes)
            done = row['stage'] == 'done'
            measured = prism_pair(rgb, jpeg, row['referenceHeight'], row['viewId'], row, retreat=done)
            _require(measured['jawBinding'] == row['jawBinding'] == _jaw_binding(row),
                     'model_geometry_mismatch')
            if done:
                _require(not any(k in row for k in ('nearestMse', 'nearestBankRows', 'proposal'))
                         and row['policyAction'] == row['action'] == row['modelAction'] == 'hold',
                         'unexpected_final_vote')
                continue
            with Image.open(io.BytesIO(jpeg)) as near:
                expected = proposer.vote(row['stage'], Image.fromarray(rgb), near, view_id=row['viewId'],
                                         configuration_sha256=sources.configuration)
            _require(digest(expected) == digest({k: row.get(k) for k in expected}), 'model_vote_mismatch')
    return True
