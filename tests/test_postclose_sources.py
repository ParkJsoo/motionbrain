"""후반에 사용한 모든 정지 영상·동결 표본과 투표 기록의 일치를 검증한다."""
from copy import deepcopy
import hashlib
import io
import unittest

import numpy as np
from PIL import Image

from learning import postclose_cycle as cycle
from learning.postclose_sources import PostcloseSources
from tests.test_postclose_cycle import PROFILES, episode
from tests.test_postclose_vision import originals


class ImageIndex(dict):
    """테스트용 일련번호로 해당 원본만 다시 생성한다."""
    def __getitem__(self, key):
        return originals(*super().__getitem__(key))


class SourceTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        data = io.BytesIO()
        stages = np.repeat(['close', 'held_lift', 'lower', 'release', 'retreat'], 2)
        labels = [item for label in cycle.LABELS for item in (label, 'advance')]
        features = np.tile(np.array([[.7], [0.]], dtype=np.float32), (5, 4608))
        np.savez(data, stages=stages, labels=labels, features=features)
        bank = data.getvalue()
        sha = hashlib.sha256(bank).hexdigest()
        proposer = cycle.PostcloseProposer(bank, sha, 'a'*64)
        index = ImageIndex()
        cls.original = start, steps = episode(simulation=True)
        start.update(bankSha256=sha, configurationSha256=proposer.configuration)
        for stage, window in zip(('start', *cycle.STAGES), (start, *steps)):
            for i, row in enumerate(window['pairs']):
                key = row['frameId'], row['nearFrameId']
                index[key] = (stage, len(index))
                rgb, jpeg = index[key]
                row['bankSha256'] = sha
                if stage != 'retreat':
                    with Image.open(io.BytesIO(jpeg)) as near:
                        row.update(proposer.vote(row['stage'], Image.fromarray(rgb), near,
                                                 view_id=cycle.LEGACY_SIDE_VIEW,
                                                 configuration_sha256=proposer.configuration))
                window['pairs'][i] = cycle.prism_pair(rgb, jpeg, 180, cycle.LEGACY_SIDE_VIEW, row,
                                                      retreat=stage == 'retreat')
        cls.sources = PostcloseSources(bank, bank_sha256=sha, configuration_sha256='a'*64, images=index)

    def test_exact_stage_votes_and_jaw_evidence_are_reconstructed(self):
        start, steps = self.original
        out = cycle.replay_postclose(PROFILES, start, steps, sources=self.sources)
        self.assertTrue(out['complete'] and out['stationaryVotesVerified'], out['reason'])
        self.assertFalse(out['releaseAllowed'] or out['controlEligible'])
        self.assertIsNone(out['physicalSuccess'])
        self.assertEqual(len(self.sources.images), 48)

    def test_no_silent_downgrade_to_recorded_actions(self):
        start, steps = self.original
        out = cycle.replay_postclose(PROFILES, start, steps)
        self.assertEqual((out['action'], out['reason']), ('hold', 'model_sources_required'))
        legacy = cycle.replay_postclose(PROFILES, episode()[0], [])
        self.assertFalse(legacy['stationaryVotesVerified'])
        self.assertEqual(legacy['reason'], 'recorded_proposal_only')

    def test_mutated_vote_wrong_configuration_and_unbound_geometry_fail(self):
        for changes in (dict(nearestBankRows=[999999]), dict(nearestMse=99.), dict(nearestBankRows=[False]),
                        dict(proposal='advance'), dict(jawBinding='f'*64)):
            start, steps = deepcopy(self.original)
            start['pairs'][0].update(changes)
            out = cycle.replay_postclose(PROFILES, start, steps, sources=self.sources)
            self.assertFalse(out['complete'] or out['stationaryVotesVerified'])
            self.assertEqual(out['reason'], 'model_geometry_mismatch' if 'jawBinding' in changes
                             else 'model_vote_mismatch')
        start['configurationSha256'] = 'b'*64
        self.assertEqual(cycle.replay_postclose(PROFILES, start, steps, sources=self.sources)['reason'],
                         'model_configuration_mismatch')

    def test_missing_or_repeated_original_cannot_supply_a_vote(self):
        start, steps = self.original
        sources = deepcopy(self.sources)
        a, b = list(sources.images)[:2]
        del sources.images[b]
        self.assertEqual(cycle.replay_postclose(PROFILES, start, steps, sources=sources)['reason'],
                         'missing_model_images')
        sources.images[b] = sources.images.get(a)
        self.assertEqual(cycle.replay_postclose(PROFILES, start, steps, sources=sources)['reason'],
                         'reused_model_image')

    def test_broken_banks_are_holds_even_with_matching_hashes(self):
        compressed = io.BytesIO()
        with np.load(io.BytesIO(self.sources.bank_bytes), allow_pickle=False) as bank:
            np.savez_compressed(compressed, **dict(bank))
        corrupted = bytearray(compressed.getvalue())
        offset = 30 + int.from_bytes(corrupted[26:28], 'little') + int.from_bytes(corrupted[28:30], 'little')
        corrupted[offset] |= 6  # DEFLATE 블록의 예약된 유형
        for raw in (b'', b'PK\x03\x04broken', bytes(corrupted)):
            start, steps = deepcopy(self.original)
            sources = deepcopy(self.sources)
            sources.bank_bytes = raw
            sources.sha256 = start['bankSha256'] = hashlib.sha256(raw).hexdigest()
            out = cycle.replay_postclose(PROFILES, start, steps, sources=sources)
            self.assertEqual((out['action'], out['reason']), ('hold', 'invalid_stage_bank'))
            self.assertFalse(out['stationaryVotesVerified'])

    def test_retreat_still_requires_a_decodable_near_camera_image(self):
        row = self.original[1][-1]['pairs'][0]
        rgb, _ = originals('retreat', 1)
        wrong = io.BytesIO()
        Image.new('RGB', (160, 120)).save(wrong, format='JPEG')
        for raw in (bytes.fromhex('ffd800ffd9'), wrong.getvalue()):
            with self.assertRaisesRegex(ValueError, 'invalid_retreat_image'):
                cycle.prism_pair(rgb, raw, 180, cycle.LEGACY_SIDE_VIEW, row, retreat=True)

    def test_empty_or_skipped_stage_cannot_mark_votes_verified(self):
        for skip in (False, True):
            start, _ = deepcopy(self.original)
            if skip:
                start['pairs'][0]['stage'] = 'done'
            else:
                start['pairs'] = []
            out = cycle.replay_postclose(PROFILES, start, [], sources=self.sources)
            self.assertFalse(out['stationaryVotesVerified'] or out['complete'])
            self.assertEqual(out['reason'], 'model_stage_mismatch' if skip else 'missing_stationary_votes')
