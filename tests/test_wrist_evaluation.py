"""합성 장치와 영상으로 고정된 손목 실험의 전체 분모를 검산한다."""
from copy import deepcopy
from hashlib import sha256
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np
from PIL import Image

from learning.artifacts import ArtifactStore, StorageError, read_json_artifact
from learning.supervised_collection import SCHEMA, plan_digest
from learning.wrist_observation import (
    CELLS, GROUPS, LEGACY_SIDE_VIEW, ORDER, SLOTS, check_plan, coordinates, observe_window,
    planned, verify_output,
)
from learning.wrist_evaluation import TRAIN_END, TEST_START, check_pilot, evaluate, freeze, persist, seal
from tests.test_forearm_cross_check import approach_frame
from tests.test_preclose_timing import scene
from tests.test_relative_response_policy import artifact


def reference():
    ext = dict(deviceUniqueId='test', viewConfigurationId=LEGACY_SIDE_VIEW,
               configurationSha256='a'*64, width=1920, height=1080)
    return dict(external=ext, helperSha256='b'*64, backgroundSha256='c'*64,
                observerSha256='d'*64, firmwareSha256='e'*64, sceneSha256='f'*64,
                nearIdentitySha256=plan_digest({'camera': 'gripper'}), angleDeg=200,
                box=[790, 660, 56, 190], landmarks=[[100, 100], [350, 400], [450, 700]])


def example(index, ref):
    g, cell = SLOTS[index]
    boot = f'{GROUPS.index(g)+1:032x}'
    camera = 'cam'+g
    p = planned(g, cell, reference=ref, boot_id=boot, controller_url='http://offline.invalid')
    pulse, = p['pulses']
    start, seq = 10*index+1, 10*index
    duration = int(cell[1:])
    height = -35 if cell[0] == 'A' else -15
    gain = (duration-500)//50 + (4 if cell[0] == 'B' else 0)

    def window(post):
        t = start+6*post
        cursor = seq+3*post
        rows = []
        for j in (1, 2):
            ids = [f'side-{index}-{post}:{j}', f'{camera}:{index*10+3*post+j}']
            stamp = dict(sourceEarliest=t+j/5, sourceLatest=t+j/5+.01, availableAt=t+j/5+.02)
            f = dict(sx=30, sy=height+gain*post, nx=1, ny=20+2*gain*post, gap=131,
                     leftMargin=38, rightMargin=40, sideBox=ref['box'][:])
            rows.append(dict(frameIds=ids, hashes=[sha256(i.encode()).hexdigest() for i in ids],
                             features=f, decidedAt=t+j/5+.03, extClock=stamp, nearClock=stamp.copy(),
                             background=[[.95, 0, 0] for _ in ref['landmarks']]))
        proof = dict(before=dict(cursor=cursor, t=t, angleDeg=200),
                     after=dict(cursor=cursor, t=t+.6, angleDeg=200),
                     boot=boot, cameraBoot=camera, error=None, ids=[r['frameIds'][:] for r in rows])
        return dict(rows=rows, proof=proof, referenceSha256=plan_digest(ref))

    trace = [dict(motor=2, actionOrdinal=0, sequence=seq+i, atMs=1000*start+600*i,
                  pwm=pwm, reason='driver_write') for i, pwm in enumerate([-70, 0, 0], 1)]
    trial = dict(id=p['sessionId']+'-001', status='executed', motor=2, measurementReady=True,
                 offVerified=True, dispatchBefore=start+2, dispatchAfter=start+2.1, offAt=start+2.8,
                 postEnd=start+5.9, quietVerifiedUntil=start+5.9, outputTrace=deepcopy(trace[:2]),
                 pulse=pulse.copy(), requestedPulse=pulse.copy())
    report = dict(schemaVersion=SCHEMA, plan=deepcopy(p), planSha256=plan_digest(p), trials=[trial],
                  recording={'status': 'partial'}, status='completed', errors=[], finalIdleOffVerified=True,
                  summary={'executed': 1, 'measurementCandidates': 1})
    return dict(group=g, cell=cell, episode='episode-'+g, plan=p, before=window(0), after=window(1),
                report=report, intervention=False, sceneVerified=True,
                intent=dict(id=trial['id'], at=start+1.9, pulse=pulse.copy()),
                ring=dict(entries=trace, bootId=boot, clockDomain='controller_boot_millis', evidence='driver_write'))


def predict(ref, model, row):
    return seal(ref, model, group=row['group'], cell=row['cell'], episode=row['episode'],
                plan=row['plan'], before=row['before'], at=row['intent']['at']-.5)


class WristExperimentTests(unittest.TestCase):
    def setUp(self):
        self.ref = reference()
        self.rows = [example(i, self.ref) for i in range(len(SLOTS))]
        self.model = self.fit()
        for row in self.rows[TRAIN_END:]:
            row['seal'] = predict(self.ref, self.model, row)

    def fit(self):
        return freeze(self.ref, self.rows[:TRAIN_END], at=200.)

    def score(self):
        return evaluate(self.ref, self.rows, self.model)

    def test_schedule_and_same_subset(self):
        self.assertEqual((len(self.rows), TRAIN_END, TEST_START), (38, 20, 26))
        for column in zip(*(ORDER[g] for g in GROUPS[1:])):
            self.assertEqual(set(column), set(CELLS))
        result = self.score()
        self.assertEqual((result['assigned'], result['readable'], result['common']), (12, 12, 12))
        self.assertTrue(result['passed'])
        self.assertFalse(result['controlEligible'])
        self.assertEqual(result['metrics']['side']['commandMean']['endpointErrorPx'], 2)
        self.assertEqual(result['metrics']['near']['commandMean']['endpointErrorPx'], 4)
        self.assertEqual(result['metrics']['near']['noChange']['directionHits'], 0)
        self.assertEqual(result['metrics']['side']['heightAndCommand']['directionHits'], 12)
        self.assertEqual(result['byHeight']['B']['count'], 6)
        self.assertEqual(result['byDuration']['600']['count'], 4)

    def test_training_pairs_are_removed_together(self):
        self.rows[2]['intervention'] = True
        model = self.fit()
        self.assertEqual(model['support']['550'], ['T2', 'T3'])
        self.assertEqual(model['deltas'], self.model['deltas'])
        self.rows[8]['sceneVerified'] = False
        self.assertFalse(self.fit()['ready'])
        self.rows[0]['excluded'] = 'not_dispatched'
        with self.assertRaisesRegex(ValueError, 'pilot'):
            self.fit()

    def test_pilot_and_write_once_predictions(self):
        pilot = check_pilot(self.ref, self.rows[:2])
        self.assertTrue(pilot['complete'])
        self.assertFalse(pilot['controlEligible'])
        with TemporaryDirectory() as work:
            store = ArtifactStore(Path(work)/'experiment')
            binding = persist(store, self.model)
            model = read_json_artifact(store.root, binding)
            for row in self.rows[TRAIN_END:]:
                proof = persist(store, row['seal'])
                row['seal'] = read_json_artifact(store.root, proof)
            self.assertTrue(evaluate(self.ref, self.rows, model)['passed'])
            with self.assertRaises(StorageError):
                persist(store, self.rows[-1]['seal'])
            with self.assertRaises(StorageError):
                persist(store, model)

    def test_no_cross_split_or_repeated_evidence(self):
        for key in ('episode', 'hashes', 'frameIds', 'cameraBoot', 'boot'):
            with self.subTest(key=key), self.assertRaises(ValueError):
                rows = deepcopy(self.rows)
                a, b = rows[2], rows[-1]
                if key == 'episode':
                    b[key] = a[key]
                elif key in ('hashes', 'frameIds'):
                    b['before']['rows'][0][key] = a['before']['rows'][0][key]
                else:
                    b['before']['proof'][key] = a['before']['proof'][key]
                evaluate(self.ref, rows, self.model)
        for rows in (self.rows[:-1], self.rows+[self.rows[-1]], self.rows[::-1]):
            with self.assertRaisesRegex(ValueError, 'slot'):
                evaluate(self.ref, rows, self.model)

    def test_assignment_includes_command_context_and_split(self):
        r = self.rows[2]
        for field, value in [('durationMs', 800), ('expectedPwm', -120), ('percent', 48)]:
            p = deepcopy(r['plan'])
            p['pulses'][0][field] = value
            with self.assertRaises(ValueError):
                check_plan('T1', 'A550', p, self.ref)
        for k in ('captureGroup', 'sessionId', 'poseContext', 'split'):
            with self.assertRaises(ValueError):
                check_plan('T1', 'A550', dict(r['plan'], **{k: 'test'}), self.ref)

    def test_height_before_only_and_stationarity(self):
        before = self.rows[0]['before']
        for k, v in [('sy', -15), ('gap', 124), ('nx', -6), ('rightMargin', 3)]:
            w = deepcopy(before)
            for row in w['rows']:
                row['features'][k] = v
            with self.assertRaisesRegex(ValueError, 'wrong_start'):
                coordinates(w, self.ref, 'A')
            coordinates(w, self.ref)
        for change in (lambda w: w['rows'][0]['features'].update(sx=24),
                       lambda w: w['rows'][0]['extClock'].update(sourceEarliest=0),
                       lambda w: w['proof']['after'].update(cursor=99),
                       lambda w: w['rows'][1]['background'][0].__setitem__(0, .8),
                       lambda w: w['proof']['before'].update(angleDeg=203)):
            w = deepcopy(before)
            change(w)
            with self.assertRaises(ValueError):
                coordinates(w, self.ref, 'A')

    def test_dispatch_and_ring_must_prove_one_motion(self):
        for change in (lambda r: r['intent']['pulse'].update(durationMs=600),
                       lambda r: r['report'].update(finalIdleOffVerified=False),
                       lambda r: r['report'].update(status='failed'),
                       lambda r: r['report']['trials'][0].update(measurementReady=False),
                       lambda r: r['report']['trials'][0].update(postEnd=5),
                       lambda r: r['ring']['entries'].pop(),
                       lambda r: r['ring']['entries'][-1].update(pwm=-10),
                       lambda r: r['ring']['entries'][0].update(sequence=2),
                       lambda r: r['ring']['entries'][0].update(pwm=-30),
                       lambda r: r.update(intervention=True)):
            r = deepcopy(self.rows[0])
            change(r)
            with self.assertRaises(ValueError):
                verify_output(r)

    def test_failed_rows_remain_in_denominator(self):
        self.rows[-1]['intervention'] = True
        r = self.score()
        self.assertEqual((r['readable'], r['common'], r['passed']), (12, 11, True))
        self.rows[-2] = dict(group='E2', cell=self.rows[-2]['cell'], excluded='not_started')
        r = self.score()
        self.assertEqual((r['assigned'], r['readable'], r['common'], r['passed']), (12, 11, 10, None))
        self.assertEqual(r['test'][-2]['reason'], 'not_started')

    def test_unknown_output_or_extra_activity_stops_the_series_even_at_last_slot(self):
        for index in (TEST_START, -1):
            for change in (lambda r: r['report'].update(finalIdleOffVerified=False),
                           lambda r: r['report']['trials'][0].update(status='outcome_unknown'),
                           lambda r: r['ring']['entries'][-1].update(pwm=20),
                           lambda r: r['ring']['entries'][-1].update(atMs=0),
                           lambda r: r.update(sceneVerified=False)):
                rows = deepcopy(self.rows)
                change(rows[index])
                result = evaluate(self.ref, rows, self.model)
                self.assertTrue(result['stopped'])
                self.assertIsNone(result['passed'])
                self.assertEqual(result['common'], 0 if index == TEST_START else 11)
        self.rows[TRAIN_END-1]['report']['finalIdleOffVerified'] = False
        self.assertFalse(self.fit()['ready'])

    def test_camera_order_must_increase_across_adjacent_slots(self):
        r = self.rows[TEST_START]
        for window in (r['before'], r['after']):
            for i, frame in enumerate(window['rows']):
                prefix, n = frame['frameIds'][1].rsplit(':', 1)
                frame['frameIds'][1] = f'{prefix}:{int(n)+1000}'
                window['proof']['ids'][i] = frame['frameIds'][:]
        r['seal'] = predict(self.ref, self.model, r)
        with self.assertRaisesRegex(ValueError, 'near_frame_regression'):
            self.score()

    def test_seals_and_freeze_cannot_be_substituted(self):
        self.rows[-1]['seal']['at'] = self.rows[-1]['intent']['at']
        self.rows[-2]['seal']['predictions']['commandMean'][0] += 1
        self.assertEqual(self.score()['common'], 10)
        self.rows[TRAIN_END]['seal']['start'][0] += 1
        with self.assertRaisesRegex(ValueError, 'validation'):
            self.score()
        self.rows[2]['after']['rows'][0]['features']['sy'] += 1
        with self.assertRaisesRegex(ValueError, 'changed'):
            self.score()

    def test_after_never_changes_prediction(self):
        r = self.rows[-1]
        r['after']['rows'][0]['features']['sy'] += 1
        self.assertEqual(predict(self.ref, self.model, r), r['seal'])
        self.assertGreater(self.score()['metrics']['side']['heightAndCommand']['endpointErrorPx'], 0)

    def test_direction_and_zero_baseline(self):
        for r in self.rows[TEST_START:]:
            for frame in r['after']['rows']:
                frame['features']['sy'] = r['seal']['predictions']['commandMean'][1]
        self.assertIsNone(self.score()['passed'])
        for frame in self.rows[-1]['after']['rows']:
            frame['features']['sy'] = self.rows[-1]['seal']['start'][1]
        self.assertEqual(self.score()['metrics']['side']['heightAndCommand']['stationary'], 1)

    def test_decoded_image_adapter_and_reference_change(self):
        side, near = approach_frame(), scene()[1]
        rng = np.random.default_rng(100)
        for x, y in self.ref['landmarks']:
            side[y-21:y+22, x-21:x+22] = rng.integers(0, 256, (43, 43, 3), dtype=np.uint8)
        self.ref['backgroundSha256'] = sha256(side.tobytes()).hexdigest()
        w = self.rows[0]['before']
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        path = Path(tmp.name)/'observer.json'
        path.write_text(json.dumps(artifact()))
        self.ref['observerSha256'] = sha256(path.read_bytes()).hexdigest()
        binding = dict(artifact=str(path), sha256=self.ref['observerSha256'],
                       approachEvaluation='close_coordinates', openStartApproach=True)
        info = dict(plan=dict(external=self.ref['external'], responsePolicy=binding, profiles={},
                             controllerBootId=w['proof']['boot'], gripperBootId='camP'),
                    proof=w['proof'], bindings={})
        for r in w['rows']:
            r['frameId'], r['nearFrameId'] = r['frameIds']
            info['bindings'][r['nearFrameId']] = (None, {'record': {'context': {
                'cameraIdentity': {'camera': 'gripper', 'cameraBootId': 'camP'}}}})
        def decode(info, decision):
            return Image.fromarray(side), Image.fromarray(near), None
        observed = observe_window(info, w['rows'], decode, self.ref, side)
        self.assertEqual(observed['rows'][0]['features']['sideBox'], [785, 660, 60, 190])
        with self.assertRaisesRegex(ValueError, 'background_reference'):
            observe_window(info, w['rows'], decode, self.ref, np.zeros_like(side))
        path.write_text('{}')
        with self.assertRaisesRegex(ValueError, 'digest_changed'):
            observe_window(info, w['rows'], decode, self.ref, side)
