import copy
import unittest

from learning import stationary_action_outcome as outcome
from tests.test_stationary_pick_policy import pair


def rows(t, episode, *, side=6., near=6., cursor=10):
    result = pair(t,cursor,action='wrist/down')
    for i,r in enumerate(result):
        r.update(controllerBootId=f'boot-{episode}',
                 frameIds=[f'{episode}-{t}:{i+1}',f'cam-{episode}:{t*10+i}'],
                 sideSignedOverlapPx=side, nearSignedVerticalOverlapPx=[near,near],
                 nearHorizontalMarginsPx=[20.,22.],fixedPolicyReason='predicted_close_coordinate_gain',
                 fixedApproachCandidates=['wrist/down','wrist/up','elbow/up'])
    return result


def example(group,idx,*,side=6.,near=6.,final=22.,action='wrist/down',cursor=None):
    t=idx*10
    if cursor is None:
        cursor = idx*10
    return dict(id=f'{group}-{idx}',episode=group,command=outcome.approach_command(action),
                activeMotor=3 if action.startswith('elbow/') else 2,
                requestedPwm={'elbow/up':-94,'wrist/down':-119,'wrist/up':119}[action],
                outputRange=[cursor+1,cursor+4],quietTail=1,
                beforeRows=rows(t,group,side=side,near=near,cursor=cursor),
                afterRows=rows(t+2,group,side=final,near=near,cursor=cursor+5))


def data():
    return [e for g in ('a','b','c') for e in
            (example(g,1),example(g,2,near=-4,side=22,final=1))]


class OutcomeTests(unittest.TestCase):
    def test_grouped_comparison_keeps_baselines_on_the_same_examples(self):
        trained=outcome.fit_outcome_model(data())
        report=outcome.evaluate_grouped(data())
        result=report['byAction']['wrist/down']
        self.assertEqual(result['supported'],6)
        self.assertEqual(result['matchedGroupMAE']['stateAndCommand'],0.)
        self.assertGreater(result['matchedGroupMAE']['commandOnly'],.1)
        self.assertTrue(trained['enabled']['wrist/down'])
        for r in report['rows']:
            self.assertNotIn(r['episode'],r['assessment']['supportEpisodes'])
        self.assertEqual(outcome.propose_outcome_pick(trained,rows(1,'d'),enabled=True)['action'],'wrist/down')

    def test_same_group_and_missing_profile_never_grant_support(self):
        trained=outcome.fit_outcome_model([example('a',1),example('a',2)])
        query=rows(1,'d')
        score=outcome.assess_action(trained,query,outcome.approach_command('wrist/down'))
        self.assertEqual(score['status'],'descriptive_single_group')
        self.assertIsNotNone(score['prediction'])
        self.assertFalse(score['supportedForAutonomous'])
        self.assertEqual(outcome.propose_outcome_pick(trained,query,enabled=True)['action'],'hold')
        unmatched=outcome.assess_action(trained,query,outcome.approach_command('elbow/up'))
        self.assertIsNone(unmatched['prediction'])
        self.assertIsNone(unmatched['commandOnly'])
        self.assertIsNone(outcome.assess_action(trained,query,dict(outcome.approach_command('wrist/down'),percent=45))['prediction'])

    def test_same_episode_repeated_negative_cannot_disappear_from_support(self):
        examples = data() + [example('a',3,final=0)]
        model = outcome.fit_outcome_model(examples)
        score = outcome.assess_action(model,rows(1,'query'),outcome.approach_command('wrist/down'))
        self.assertIn('a-3',score['supportIds'])
        self.assertLess(score['observedRange'][0],0)
        self.assertFalse(score['supportedForAutonomous'])

    def test_output_ledger_must_match_requested_profile_and_observation_cursor(self):
        record = example('a',1,action='elbow/up')
        self.assertEqual(len(outcome.fit_outcome_model([record])['examples']),1)
        for k,v in [('activeMotor',1),('requestedPwm',-95),('outputRange',[7,8]),('quietTail',2)]:
            self.assertEqual(outcome.fit_outcome_model([dict(record,**{k:v})])['examples'],[])

    def test_one_controller_output_interval_cannot_supply_two_samples(self):
        first = example('a', 1)
        for group in ('a','b'):
            for cursor in (10, 12, 14):
                with self.subTest(group=group,cursor=cursor):
                    other = example(group, 2, cursor=cursor)
                    for row in [*other['beforeRows'], *other['afterRows']]:
                        row['controllerBootId'] = first['beforeRows'][0]['controllerBootId']
                    for fit in (outcome.fit_outcome_model, outcome.evaluate_grouped):
                        with self.assertRaisesRegex(ValueError, 'overlapping_controller_output_ranges'):
                            fit([other, first])
        adjacent = example('a', 2, cursor=15)
        rebooted = example('b', 1)
        self.assertEqual(len(outcome.fit_outcome_model([first, rebooted, adjacent])['examples']), 3)

    def test_after_observation_requires_a_new_external_capture_session(self):
        for indices in ((1,2), (0,1), (3,4)):
            with self.subTest(indices=indices):
                record = example('a', 1)
                session = record['beforeRows'][0]['frameIds'][0].rsplit(':', 1)[0]
                for row, index in zip(record['afterRows'], indices, strict=True):
                    row['frameIds'][0] = f'{session}:{index}'
                model = outcome.fit_outcome_model([record])
                self.assertEqual(model['excluded'], {record['id']: 'transition_order_or_boot'})
                self.assertEqual(model['examples'], [])

    def test_measured_target_loss_is_adverse_missing_sensor_is_censored(self):
        scored=example('e',4)
        for r in scored['afterRows']:
            r['nearObject']['centerBetweenJaws']=False
        result=outcome.fit_outcome_model([scored])['examples'][0]
        self.assertTrue(result['visibleDomainLoss'])
        self.assertLess(result['bounds'][1],0)
        for r in scored['afterRows']:
            r['nearObject']['centerBetweenJaws']=True
            r['sideSignedOverlapPx']=None
            r['nearSignedVerticalOverlapPx']=[0,0]
        fit=outcome.fit_outcome_model([*data(),scored])
        score=outcome.assess_action(fit,rows(1,'q'),outcome.approach_command('wrist/down'))
        self.assertIn(scored['id'],score['censoredNeighbors'])
        self.assertFalse(score['supportedForAutonomous'])
        self.assertLess(score['censoredProgressBounds'][scored['id']][1],0)

    def test_missing_input_excludes_only_its_record_and_shared_frame_is_rejected(self):
        all_rows=data()
        all_rows[0]['beforeRows'][1]['nearGapPx']=None
        self.assertIn(all_rows[0]['id'],outcome.fit_outcome_model(all_rows)['excluded'])
        duplicate=copy.deepcopy(all_rows[-1])
        duplicate.update(id='reused',episode='another-group')
        with self.assertRaisesRegex(ValueError,'frame_shared'):
            outcome.fit_outcome_model([*all_rows,duplicate])

    def test_descriptive_neighbor_outside_open_start_cannot_be_marked_autonomous(self):
        trained=outcome.fit_outcome_model(data())
        query=rows(1,'q')
        for row in query:
            row['geometry']['sx']=27
        s=outcome.assess_action(trained,query,outcome.approach_command('wrist/down'))
        self.assertIsNotNone(s['prediction'])
        self.assertFalse(s['supportedForAutonomous'])

    def test_native_candidate_filters_and_close_priority_remain_in_force(self):
        trained=outcome.fit_outcome_model(data())
        query=rows(1,'q')
        for row in query:
            row['fixedPolicyAction']=row['effectiveAction']='elbow/up'
        self.assertEqual(outcome.propose_outcome_pick(trained,query,enabled=True)['action'],'wrist/down')
        query[0]['fixedApproachCandidates']=['elbow/up']
        self.assertEqual(outcome.propose_outcome_pick(trained,query,enabled=True)['action'],'hold')
        for row in query:
            row['fixedPolicyAction']=row['effectiveAction']='gripper/close'
        self.assertEqual(outcome.propose_outcome_pick(trained,query,enabled=True)['action'],'gripper/close')
        for row in query:
            row['nearObject']['verticalOverlap']=False
        self.assertEqual(outcome.propose_outcome_pick(trained,query,enabled=True)['action'],'hold')
