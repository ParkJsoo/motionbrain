import hashlib
import json
import unittest

import numpy as np

from learning.approach_dynamics import experiment, predict


def evidence():
    rows, events = [], []
    for i, role in enumerate(['conditioning'] + ['training']*5 + ['evaluation']*2):
        command = dict(joint='elbow', direction='up', percent=60, durationMs=450)
        if i == 0:
            command['direction'] = 'down'

        def view(j, state):
            return dict(state=state, box=[0, 0, 60, 180], gap=120,
                        frame=f's{i}:{j}', near=f'n{i}:{j}')

        rows.append(dict(command=command, originalRole=role, run='a', session=f's{i}',
                         sourceHash=hashlib.sha256(bytes([i])).hexdigest(),
                         before=view(1, [i, 30, 0, 20]), after=view(2, [2*i, 20+i, i, 17])))
        t = 10*i
        events.append(dict(id=i, chain=[0, 0, 2, 3, 4, 5, 5, 7][i], run='a', role=role,
                           previous=i-1 if i in (1, 6) else None, before=[t, t+.1],
                           dispatch=t+1, off=t+2, after=[t+3, t+4]))
    return rows, events


def packed(rows, events, **extra):
    data = json.dumps(rows).encode()
    manifest = dict(profile='manual', events=events, observationsSha256=hashlib.sha256(data).hexdigest())
    return data, json.dumps(dict(manifest, **extra)).encode()


class TestApproachDynamics(unittest.TestCase):
    def test_chain_purge_and_raw_pixel_outcome(self):
        rows, events = evidence()
        rows[6]['after']['box'][2] *= 2
        result = experiment(*packed(rows, events))
        self.assertEqual(result['split'], dict(conditioning=1, training=4, purged=1, evaluation=2))
        self.assertEqual(result['leaveTrainingChainOut']['n'], 4)
        self.assertEqual(result['overall']['n'], 2)
        scores = result['overall']['methods']
        self.assertEqual(scores['command']['maePx']['sx'], 4)
        self.assertAlmostEqual(scores['anchored']['maePx']['sy'], scores['command']['maePx']['sy'])
        self.assertAlmostEqual(scores['anchored']['meanViewPx'],
                               (scores['anchored']['sidePx'] + scores['anchored']['nearPx'])/2)
        self.assertFalse(result['model']['controlEligible'])

    def test_no_fit_from_evaluation_purged_or_conditioning_outcomes(self):
        rows, events = evidence()
        a = experiment(*packed(rows, events))
        for i in (0, 5, 6, 7):
            rows[i]['after']['state'] = [123]*4
        b = experiment(*packed(rows, events))
        self.assertEqual(a['model'], b['model'])
        self.assertEqual(a['leaveTrainingChainOut'], b['leaveTrainingChainOut'])
        self.assertNotEqual(a['overall'], b['overall'])

    def test_different_profile_or_command_not_transferable(self):
        rows, events = evidence()
        model = json.loads(json.dumps(experiment(*packed(rows, events))['model']))
        before, command = rows[6]['before'], rows[6]['command']
        result = predict(model, 'manual', before, command)
        self.assertAlmostEqual(result['anchored'][1], -7.5)
        self.assertNotEqual(result['anchored'][0], result['command'][0])
        self.assertNotEqual(result['history'][0], predict(model, 'manual', before, command, command)['history'][0])
        for profile, cmd in [('other', command), ('manual', dict(command, percent=70)),
                             ('manual', dict(command, durationMs=1000)), ('manual', dict(command, pwm=178))]:
            with self.assertRaises(ValueError):
                predict(model, profile, before, cmd)

    def test_stationary_included_without_unstable_division(self):
        rows, events = evidence()
        for r in rows:
            r['after']['state'] = r['before']['state'][:]
        result = experiment(*packed(rows, events))
        self.assertEqual(result['overall']['n'], 2)
        self.assertEqual(result['overall']['methods']['anchored']['meanViewPx'], 0)
        for r in rows:
            r['after']['state'][1] += 10
        result = experiment(*packed(rows, events))
        output = predict(result['model'], 'manual', rows[6]['before'], rows[6]['command'])
        np.testing.assert_equal(output['anchored'], output['command'])

    def test_reordered_observations_or_ineligible_manifest_rejected(self):
        rows, events = evidence()
        _, history = packed(rows, events)
        rows[3], rows[5] = rows[5], rows[3]
        with self.assertRaisesRegex(ValueError, 'digest'):
            experiment(json.dumps(rows).encode(), history)
        with self.assertRaisesRegex(ValueError, 'ineligible'):
            experiment(*packed(rows, events, trainingEligible=False))
        for i, flag in [(1, 'trainingEligible'), (6, 'evaluationEligible')]:
            for target in (rows, events):
                target[i][flag] = False
                with self.assertRaisesRegex(ValueError, 'ineligible'):
                    experiment(*packed(rows, events))
                del target[i][flag]

    def test_reject_ambiguous_chains_timing_and_views(self):
        for field, value in [('id', 1), ('previous', 0), ('chain', 2), ('dispatch', 60),
                             ('off', 63), ('before', [53, 60]), ('role', 'training')]:
            rows, events = evidence()
            events[6][field] = value
            with self.subTest(field=field), self.assertRaises(ValueError):
                experiment(*packed(rows, events))
        for field, value in [('near', 'n0:2'), ('frame', 's1:1'), ('gap', 0), ('state', [1, 2, 3, np.nan])]:
            rows, events = evidence()
            rows[6]['before'][field] = value
            with self.subTest(field=field), self.assertRaises(ValueError):
                experiment(*packed(rows, events))

    def test_no_training_from_later_events_and_no_silent_omission(self):
        rows, events = evidence()
        events[7]['role'] = rows[7]['originalRole'] = 'training'
        with self.assertRaisesRegex(ValueError, 'future'):
            experiment(*packed(rows, events))
        rows, events = evidence()
        rows[7]['command']['durationMs'] = 350
        with self.assertRaisesRegex(ValueError, 'insufficient'):
            experiment(*packed(rows, events))
