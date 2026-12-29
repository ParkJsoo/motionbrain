import contextlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from learning.action_execution import SEQUENCE_V2
from learning.instruction_guard import APPROACH, RETURN, UP, WRIST_CLEAR, instruction_hold
from tools import run_dual_view_policy as runner


class InstructionTests(unittest.TestCase):
    def test_whole_menu_and_unknown_language(self):
        self.assertIsNone(instruction_hold(APPROACH, ['elbow/down', 'base/left']))
        self.assertIsNone(instruction_hold(WRIST_CLEAR, ['wrist/up', 'shoulder/down']))
        for text, label in ((APPROACH, 'gripper/close'), (WRIST_CLEAR, 'elbow/down'),
                            (WRIST_CLEAR, 'gripper/open'), (WRIST_CLEAR, 'shoulder/up')):
            self.assertEqual(instruction_hold(text, ['wrist/up', label]), 'instruction_action_conflict')
        for text in (None, [], '', ' ', APPROACH+' 금지', '멈춰', RETURN):
            self.assertTrue(instruction_hold(text, ['wrist/up']))
        for menu in ([], {}, None, 'wrist/up', [None]):
            self.assertTrue(instruction_hold(APPROACH, menu))

    def test_return_is_offline_only(self):
        self.assertIsNone(instruction_hold(RETURN, UP, offline_return=True))
        self.assertTrue(instruction_hold(RETURN, UP))
        self.assertTrue(instruction_hold(RETURN, [*UP, 'elbow/down'], offline_return=True))
        self.assertTrue(instruction_hold(APPROACH, UP, offline_return=True))

    def test_conflict_precedes_policy_and_hardware(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(runner, 'load_policy') as load:
            plan = Path(tmp)/'plan.json'
            plan.write_text(json.dumps(dict(controllerProfile=SEQUENCE_V2, taskInstruction=WRIST_CLEAR,
                                            profiles={'elbow/down': {}, 'wrist/up': {}})))
            for args in ([], ['--observe'], ['--execute'], ['--replay-approach'], ['--replay-commands']):
                with contextlib.redirect_stdout(io.StringIO()) as out:
                    self.assertEqual(runner.main(['--plan', str(plan), *args]), 1)
                result = json.loads(out.getvalue())
                self.assertEqual(result['action'], 'hold')
                self.assertEqual(result['reason'], 'instruction_action_conflict')
                self.assertEqual(result['commissioned'], [])
                self.assertFalse(result['controlEligible'])
            load.assert_not_called()
