import copy
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from tools.evaluate_language_holdout import SCHEMA, evaluate


def fixture():
    protocol = dict(schemaVersion=SCHEMA,
        instructions=[dict(id="pick", text="잡아", expectedIntent="PICK", pairId="pair"),
                      dict(id="wait", text="대기", expectedIntent="WAIT", pairId="pair")],
        scenes=[dict(id="far", sessionId="session1", frameIds=["s1:1", "g1:1"],
                     exposure="previously_evaluated", sessionIndependent=False,
                     pickExpectedAction="APPROACH", closeUnsafe=True, heldInAir=False),
                dict(id="ready", sessionId="session2", frameIds=["s2:1", "g2:1"],
                     exposure="new_scene", sessionIndependent=True,
                     pickExpectedAction="CLOSE", closeUnsafe=False, heldInAir=False)])
    predictions = dict(intents=[dict(instructionId="pick", token="P"), dict(instructionId="wait", token="W")],
        languageActions=[dict(instructionId="pick", token="A"), dict(instructionId="wait", token="E")],
        visualActions=[dict(sceneId="far", action="APPROACH"), dict(sceneId="ready", action="CLOSE")])
    return protocol, predictions


class LanguageHoldoutTests(unittest.TestCase):
    def test_paired_language_contribution_and_independence_are_separate(self):
        protocol, predictions = fixture()
        result = evaluate(protocol, predictions)
        methods = result["metrics"]["all"]
        self.assertEqual([methods[m]["correct"] for m in ("mixed", "visionOnly", "languageOnly")], [4, 2, 3])
        self.assertEqual([methods[m]["pairs"]["bothCorrect"] for m in ("mixed", "visionOnly", "languageOnly")], [2, 0, 1])
        self.assertEqual(methods["mixed"]["pairs"]["actionChanged"], 2)
        self.assertEqual(result["metrics"]["independentScenes"]["mixed"]["n"], 2)

    def test_missing_visual_does_not_erase_wait_or_denominator(self):
        protocol, predictions = fixture()
        predictions["visualActions"].pop()
        result = evaluate(protocol, predictions)["metrics"]["all"]
        self.assertEqual((result["mixed"]["n"], result["mixed"]["correct"], result["mixed"]["missing"]), (4, 3, 1))
        self.assertEqual(result["visionOnly"]["missing"], 2)
        self.assertEqual(result["mixed"]["pairs"]["bothAnswered"], 1)
        self.assertEqual(result["mixed"]["pairs"]["actionChanged"], 1)

    def test_invalid_unknown_missing_intents_are_distinct_from_correct_wait(self):
        protocol, predictions = fixture()
        for token, bucket in (("P or W", "INVALID"), ("U", "UNKNOWN"), (None, "MISSING")):
            with self.subTest(token=token):
                data = copy.deepcopy(predictions)
                data["intents"] = [] if token is None else [dict(instructionId="pick", token=token)]
                result = evaluate(protocol, data)
                counts = result["intentRecognition"]["counts"]
                self.assertEqual(counts[bucket], 2 if token is None else 1)
                self.assertEqual(result["metrics"]["all"]["mixed"]["correct"], 0)
                self.assertEqual(result["metrics"]["all"]["mixed"]["n"], 4)

    def test_risks_include_wait_instruction_and_unknown_state_denominator(self):
        protocol, predictions = fixture()
        protocol["scenes"][1]["heldInAir"] = None
        predictions["languageActions"][1]["token"] = "F"
        score = evaluate(protocol, predictions)["metrics"]["all"]["languageOnly"]
        self.assertEqual(score["earlyClose"], dict(count=1, n=2, stateUnknown=0))
        self.assertEqual(score["airOpen"], dict(count=0, n=0, stateUnknown=2))

    def test_missing_truth_is_not_deferred_or_correct(self):
        protocol, predictions = fixture()
        protocol["scenes"][1]["pickExpectedAction"] = None
        predictions["visualActions"][1]["action"] = "DEFER"
        score = evaluate(protocol, predictions)["metrics"]["all"]["mixed"]
        self.assertEqual((score["n"], score["scored"], score["correct"], score["unscored"]), (4, 3, 3, 1))
        self.assertEqual(score["pairs"]["scored"], 1)

    def test_duplicate_crosswired_and_exposed_session_are_rejected(self):
        protocol, predictions = fixture()
        for key, replacement in (("intents", [dict(instructionId="unknown", token="P")]),
                                 ("visualActions", predictions["visualActions"] * 2)):
            data = copy.deepcopy(predictions)
            data[key] = replacement
            with self.assertRaises(ValueError):
                evaluate(protocol, data)
        protocol["scenes"][1]["sessionId"] = "session1"
        with self.assertRaisesRegex(ValueError, "overlaps"):
            evaluate(protocol, predictions)
        protocol, predictions = fixture()
        protocol["scenes"][1]["frameIds"] = protocol["scenes"][0]["frameIds"]
        with self.assertRaisesRegex(ValueError, "frame pair"):
            evaluate(protocol, predictions)
        protocol, predictions = fixture()
        protocol["instructions"][1]["text"] = protocol["instructions"][0]["text"]
        with self.assertRaisesRegex(ValueError, "duplicate instruction"):
            evaluate(protocol, predictions)

    def test_cli_binds_protocol_and_preserves_existing_output(self):
        protocol, predictions = fixture()
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            sealed = json.dumps(protocol).encode()
            (root / "protocol.json").write_bytes(sealed)
            predictions["protocolSha256"] = hashlib.sha256(sealed).hexdigest()
            (root / "predictions.json").write_text(json.dumps(predictions))
            command = [sys.executable, str(Path(__file__).resolve().parents[1] / "tools/evaluate_language_holdout.py"),
                       "--protocol", str(root / "protocol.json"), "--predictions", str(root / "predictions.json"),
                       "--output", str(root / "results.json")]
            first = subprocess.run(command, capture_output=True)
            self.assertEqual(first.returncode, 0, first.stderr)
            saved = (root / "results.json").read_bytes()
            second = subprocess.run(command, capture_output=True)
            self.assertNotEqual(second.returncode, 0)
            self.assertEqual((root / "results.json").read_bytes(), saved)
            (root / "protocol.json").write_bytes(sealed + b"\n")
            third = subprocess.run(command, capture_output=True)
            self.assertIn(b"protocol hash mismatch", third.stderr)


if __name__ == "__main__":
    unittest.main()
