"""실물과 파일을 사용하지 않는 합성 전이 회귀 검사."""
from copy import deepcopy
import json
import unittest
from unittest.mock import patch

from learning.approach_prediction import ApproachPredictor


PULSE = dict(kind='pulse', motor=2, pwm=-178, durationMs=1050, targetDegrees=0, percent=0)
SHOULDER = dict(kind='shoulder', motor=4, pwm=0, durationMs=1500, targetDegrees=211.125, percent=75)
CONTEXT = 'fixed-view/pose/stop'


def features(sy, nx=0):
    return dict(sx=4, sy=sy, nx=nx, ny=12, gap=120, width=60, height=180,
                sideBox=[750, 610, 60, 180], objectWidth=43, objectHeight=49,
                sideTracking='paired_markers', distalDepth=None)


def pair(label, session, stamp, index, f):
    clock = dict(sourceEarliest=stamp, sourceLatest=stamp+.01, availableAt=stamp+.02)
    return dict(frameId=f'{session:032x}:{index}', nearFrameId=f'near:{session}:{index}',
                extClock=clock, nearClock=clock.copy(), decidedAt=stamp+.03,
                candidateVerifiedOffAt=stamp-.1-.1*(index%2),
                features=f, action=label, modelAction=label)


def row(i, sy, shift, *, command=PULSE, start=1., trajectory=None):
    label = {2: 'wrist/down', 4: 'shoulder/down', 5: 'base/left'}[command['motor']]
    before, after = [], []
    for n in range(2):
        before.append(pair(label, i, start+n*.1, n, features(sy)))
        end = features(sy+shift) if command['motor'] != 5 else features(sy, shift)
        after.append(pair('hold', i, start+4+n*.1, n+2, end))
    for window in (before, after):
        window[1]['candidateVerifiedOffAt'] = window[0]['candidateVerifiedOffAt']
    return dict(trajectory=trajectory or str(i), context=CONTEXT, command=command.copy(),
                dispatchAt=start+.2, offAt=start+2, before=before, after=after)


def transitions(command=PULSE):
    return [row(i, -80, 10, command=command) for i in range(3)] + [
        row(i, -100, 22, command=command) for i in range(3, 6)]


def query(model, sy=-80, *, command=PULSE, trajectory='new', context=CONTEXT, before=None):
    return model.predict(before if before is not None else [features(sy)], command,
                         trajectory=trajectory, context=context)


class PredictionTest(unittest.TestCase):
    def test_verified_support_grouped_baselines_and_cached_validation(self):
        rows = transitions()
        model = ApproachPredictor(rows)
        report = model.evaluate()
        group, = report['groups']
        self.assertEqual((group['rows'], group['evaluated'], group['trajectories']), (6, 6, 6))
        self.assertEqual((group['modelMaePx'], group['commandOnlyMaePx'], group['noChangeMaePx']), (0, 3, 4))
        self.assertTrue(group['improved'])
        self.assertFalse(report['controlEligible'])
        group['improved'] = False
        rows[0]['after'][0]['features']['sy'] = 500
        with patch('learning.approach_prediction._validate', side_effect=AssertionError):
            for before in ([features(-80)], [dict(features=features(-80))],
                           row(9, -80, 1)['before'], [features(-80), features(-80)]):
                result = query(model, before=before)
                self.assertEqual((result['status'], result['support']), ('predicted', 3))
                self.assertEqual(result['deltaPx'], dict(sx=0, sy=10, nx=0, ny=0))
                self.assertEqual(result['commandOnlyPx']['sy'], 16)
                self.assertEqual(result['noChangePx']['sy'], 0)
                self.assertFalse(result['controlEligible'])
                json.dumps(result, allow_nan=False)
        self.assertEqual(query(model, sy=-100)['deltaPx']['sy'], 22)

    def test_only_exact_planned_command_in_same_context(self):
        model = ApproachPredictor(transitions())
        for command in (dict(PULSE, durationMs=1000), dict(PULSE, pwm=-177),
                        dict(PULSE, pwm=178), dict(PULSE, motor=3), dict(PULSE, percent=10),
                        dict(PULSE, elapsedMs=300), dict(PULSE, pwm=True)):
            self.assertEqual(query(model, command=command)['status'], 'hold')
        self.assertIsNone(query(model, context='other')['commandOnlyPx'])
        self.assertIsNone(query(model, before=[dict(features(-80), sideTracking='other')])['deltaPx'])
        self.assertIsNone(query(ApproachPredictor([]))['deltaPx'])

    def test_shoulder_goal_percent_settling_and_base_lateral_axis(self):
        model = ApproachPredictor(transitions(SHOULDER))
        self.assertEqual(query(model, command=SHOULDER)['deltaPx']['sy'], 10)
        for change in (dict(targetDegrees=211.25), dict(percent=74)):
            self.assertEqual(query(model, command=dict(SHOULDER, **change))['status'], 'hold')
        late = row(9, -80, 10, command=SHOULDER)
        late['offAt'] = late['after'][0]['candidateVerifiedOffAt'] - 1.1
        with self.assertRaisesRegex(ValueError, 'noncausal'):
            ApproachPredictor([late])
        base = dict(PULSE, motor=5, durationMs=1500, pwm=178)
        lateral = query(ApproachPredictor(transitions(base)), command=base)
        self.assertEqual(lateral['deltaPx']['nx'], 10)

    def test_never_extrapolates_or_accepts_an_unmeasured_combination(self):
        model = ApproachPredictor(transitions())
        self.assertEqual(query(model, -79)['reason'], 'outside_observed_support')
        self.assertEqual(query(model, -85)['reason'], 'insufficient_support')
        rows = transitions()
        for i, item in enumerate(rows[:3]):
            for v in item['before']:
                v['features'].update(sy=-81+i, nx=i)
        # 각 축의 범위 안에 있지만 이 조합은 측정한 출발점들의 선분 위에 없다.
        self.assertEqual(query(ApproachPredictor(rows))['reason'], 'outside_observed_support')

    def test_independent_trajectories_and_no_query_leakage(self):
        rows = transitions()
        model = ApproachPredictor(rows)
        for kw in (dict(trajectory='0'), dict(trajectory='0'*32), dict(before=rows[0]['before']),
                   dict(before=rows[1]['after'])):
            self.assertEqual(query(model, **kw)['reason'], 'prediction_overlap')
        repeats = [row(i, -80, 10, start=1.+10*i, trajectory='a') for i in range(6)]
        one = ApproachPredictor(repeats)
        self.assertEqual(query(one)['support'], 1)
        self.assertEqual(one.evaluate()['groups'][0]['evaluated'], 0)
        # 동일 궤적을 통째로 빼면 이 지역에 독립 참조가 하나밖에 없다.
        two = ApproachPredictor(repeats + [row(8, -80, 11)])
        self.assertEqual(two.evaluate()['groups'][0]['rejected'], {'insufficient_support': 7})
        self.assertEqual(query(two)['reason'], 'no_validated_improvement')

    def test_duplicate_frames_and_aliasing_sessions_are_not_support(self):
        for branch, field in (('before', 'nearFrameId'), ('after', 'frameId')):
            rows = transitions()
            rows[1][branch][0][field] = rows[0][branch][0][field]
            with self.assertRaises(ValueError):
                ApproachPredictor(rows)
        rows = transitions()
        for i, v in enumerate(rows[1]['before']+rows[1]['after']):
            v['frameId'] = '0'*32+f':{i+4}'
        with self.assertRaisesRegex(ValueError, 'session_split'):
            ApproachPredictor(rows)
        with self.assertRaisesRegex(ValueError, 'overlapping'):
            ApproachPredictor([row(i, -80, 11, trajectory='a') for i in range(2)])

    def test_bad_timing_nonstationarity_or_mismatched_action_rejected(self):
        for change in (lambda r: r.update(dispatchAt=1.1), lambda r: r.update(offAt=4.4),
                       lambda r: r['before'][0].update(activeCommandId='x'),
                       lambda r: r['before'][1].update(fault=True),
                       lambda r: r['after'][1].update(decidedAt=6.),
                       lambda r: r['before'][1]['nearClock'].update(sourceEarliest=1.005),
                       lambda r: r['after'][0]['features'].update(sy=0),
                       lambda r: r['after'][1]['features'].update(ny=float('nan')),
                       lambda r: r['before'][1]['features'].update(distalDepthAmbiguous=True),
                       lambda r: r['command'].update(pwm=178)):
            item = row(0, -80, 10)
            change(item)
            with self.subTest(change=change), self.assertRaises(ValueError):
                ApproachPredictor([item])
        self.assertEqual(query(ApproachPredictor([]), before=[{}])['status'], 'hold')

    def test_bounds_include_each_measured_pair_and_held_out_error(self):
        rows = transitions()
        rows[0]['after'][0]['features']['sy'] += 2
        rows[2]['after'][1]['features']['sy'] -= 2
        result = query(ApproachPredictor(rows))
        self.assertEqual(result['status'], 'predicted')
        self.assertLess(result['lowerPx']['sy'], 8)
        self.assertGreater(result['upperPx']['sy'], 12)
        conflict = deepcopy(rows)
        conflict[0] = row(0, -80, -6)
        self.assertEqual(query(ApproachPredictor(conflict))['reason'], 'uncertain_movement')

    def test_no_command_only_improvement_means_hold(self):
        rows = [row(i, -80, 10) for i in range(4)]
        result = query(ApproachPredictor(rows))
        self.assertEqual(result['reason'], 'no_validated_improvement')
        self.assertFalse(result['validation']['improved'])
        self.assertIsNone(result['deltaPx'])

    def test_command_only_baseline_never_uses_current_image_mode(self):
        rows = transitions()
        for v in rows[-1]['before'] + rows[-1]['after']:
            v['features']['sideTracking'] = 'other'
        result = query(ApproachPredictor(rows))
        self.assertEqual(result['commandOnlyPx']['sy'], 16)

    def test_global_improvement_does_not_promote_unsupported_local_rows(self):
        rows = transitions() + [row(i, -160, 50) for i in (6, 7)]
        result = query(ApproachPredictor(rows), -160)
        self.assertTrue(result['validation']['improved'])
        self.assertEqual(result['reason'], 'unvalidated_local_support')
        self.assertEqual((result['support'], result['validatedSupport']), (2, 0))

    def test_unvalidated_neighbors_cannot_determine_the_median(self):
        rows = [row(i, -80, 50) for i in range(3)] + [row(i, -100, 130) for i in range(3, 6)]
        rows.extend((row(6, -84, 80), row(7, -76, 80)))
        for i, nx in ((8, 4), (9, -4)):
            item = row(i, -80, 80)
            for v in item['before'] + item['after']:
                v['features']['nx'] = nx
            rows.append(item)
        result = query(ApproachPredictor(rows))
        self.assertTrue(result['validation']['improved'])
        self.assertEqual(result['validation']['rejected'], {'outside_observed_support': 4})
        self.assertEqual((result['support'], result['validatedSupport']), (7, 3))
        self.assertEqual((result['status'], result['reason']), ('hold', 'unvalidated_local_support'))
        self.assertIsNone(result['deltaPx'])
