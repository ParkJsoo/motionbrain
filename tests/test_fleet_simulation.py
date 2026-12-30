"""Office recording checks. No ROS, external processes or devices required."""
import json
from pathlib import Path
import tempfile
import unittest

from tools.fleet_sim.evidence import (FLEET, PROCESSES, ROBOTS, SCENARIOS, SECOND,
                                       clean_exits, ready, replay, within_deadline)


def recording():
    rows = []

    def emit(kind, **data):
        seq = len(rows) + 1
        rows.append(dict(seq=seq, run_id="test", received_ns=seq * SECOND,
                         sim_ns=seq * SECOND, type=kind, data=data))

    for category, description in SCENARIOS.items():
        robot = "tinyRobot2" if category == "delivery" else "tinyRobot1"
        request = "request_" + category
        booking = dict(id="booking_" + category, requester="test")
        who = dict(group=FLEET, name=robot)
        state = dict(category=category, detail=description, booking=booking)
        emit("preflight", clock=True, fleet=True, poses=True, building=True, doors=True,
             schedule=True, websocket=True, dispatcher=True)
        emit("request", category=category, description=description, requester="test",
             request_id=request)
        emit("response", request_id=request, type=1, payload={})
        emit("response", request_id=request, type=2, payload=dict(success=True, state=state))
        # WebSocket execution can arrive before the periodic dispatch topic confirms the fleet.
        emit("task", status="underway", booking=booking.copy(), assigned_to=who.copy())
        emit("dispatch", task_id=booking["id"], status=3,
             assignment=dict(is_assigned=True, fleet_name=FLEET))
        emit("fleet", name=FLEET, robots=[dict(name=robot, task_id=booking["id"])])
        for x in (0.0, 1.5):
            emit("robot", name=robot, level="L1", stamp=(len(rows) + 1) * SECOND,
                 pose=[x, 0, 0])
        emit("task", status="completed", booking=booking.copy(), assigned_to=who.copy())
    emit("shutdown", exit_code=0, clean_exits=sorted(PROCESSES))
    return rows


class OfficeEvidence(unittest.TestCase):
    def setUp(self):
        self.rows = recording()

    def read(self):
        with tempfile.TemporaryDirectory() as root:
            path = Path(root) / "events.jsonl"
            path.write_text("".join(json.dumps(row) + "\n" for row in self.rows))
            return replay(path)

    def data(self, name, index=0):
        return [r["data"] for r in self.rows if r["type"] == name][index]

    def test_two_sequential_tasks(self):
        results = self.read()
        self.assertEqual([(r["kind"], r["robot"]) for r in results],
                         [("delivery", "tinyRobot2"), ("patrol", "tinyRobot1")])
        for task in results:
            self.assertTrue(task["verified"])
            self.assertEqual(task["max_displacement_m"], 1.5)
            times = task["observed_sim_ns"]
            self.assertLess(times["executing"], times["dispatched"])

    def test_incomplete_or_mixed_runs(self):
        for field, value, reason in (("seq", 7, "different_run_or_gap"),
                                     ("run_id", "other", "different_run_or_gap"),
                                     ("sim_ns", 0, "clock_reversed"),
                                     ("received_ns", 0, "receiver_time_reversed")):
            with self.subTest(field=field), self.assertRaisesRegex(ValueError, reason):
                self.rows = recording()
                self.rows[3][field] = value
                self.read()

    def test_preflight_required_again_before_patrol(self):
        self.data("preflight", 1)["schedule"] = False
        with self.assertRaisesRegex(ValueError, "failed_preflight"):
            self.read()
        self.rows[10]["type"] = "other"
        with self.assertRaisesRegex(ValueError, "missing_preflight"):
            self.read()

    def test_ack_or_unrelated_response_is_insufficient(self):
        self.data("response", 1)["request_id"] = "other"
        with self.assertRaisesRegex(ValueError, "overlap"):
            self.read()

    def test_rejected_or_conflicting_response(self):
        self.data("response", 1)["payload"]["success"] = False
        with self.assertRaisesRegex(ValueError, "dispatch_rejected"):
            self.read()
        self.rows = recording()
        self.data("response", 1)["payload"]["state"]["booking"]["requester"] = "other"
        with self.assertRaisesRegex(ValueError, "wrong_response"):
            self.read()

    def test_duplicate_or_changed_request(self):
        self.data("request", 1)["request_id"] = self.data("request")["request_id"]
        with self.assertRaisesRegex(ValueError, "duplicate_request"):
            self.read()
        self.data("request")["description"] = {}
        with self.assertRaisesRegex(ValueError, "unexpected_request"):
            self.read()

    def test_dispatch_failure_and_terminal_error(self):
        self.data("dispatch")["status"] = 4
        with self.assertRaisesRegex(ValueError, "dispatch_failed"):
            self.read()
        self.rows = recording()
        self.data("task", 1)["status"] = "failed"
        with self.assertRaisesRegex(ValueError, "failed"):
            self.read()

    def test_task_and_fleet_must_agree_on_owner(self):
        self.data("fleet")["robots"][0]["name"] = "tinyRobot1"
        with self.assertRaisesRegex(ValueError, "fleet_owner_mismatch"):
            self.read()
        self.rows = recording()
        self.data("task", 1)["assigned_to"]["name"] = "tinyRobot1"
        with self.assertRaisesRegex(ValueError, "completion_without_execution"):
            self.read()

    def test_changed_or_cleared_task_after_initial_match(self):
        for task_id, reason in (("another-job", "fleet_owner_mismatch"), ("", "overlap")):
            with self.subTest(task_id=task_id), self.assertRaisesRegex(ValueError, reason):
                self.rows = recording()
                gap = dict(type="fleet", run_id="test", received_ns=8 * SECOND,
                           sim_ns=8 * SECOND, data=dict(name=FLEET,
                           robots=[dict(name="tinyRobot2", task_id=task_id)]))
                self.rows.insert(8, gap)
                for seq, row in enumerate(self.rows, 1):
                    row["seq"] = seq
                self.read()

    def test_no_completion_with_missing_evidence(self):
        for source in ("fleet", "dispatch", "robot", "task"):
            with self.subTest(source=source), self.assertRaisesRegex(ValueError, "incomplete_run"):
                self.rows = recording()
                last = next(r for r in reversed(self.rows) if r["type"] == source)
                last["type"] = "other"
                self.read()

    def test_pose_stamp_must_be_within_continuous_ownership(self):
        # Delivery starts at 5s, ownership begins at 7s. Both samples pass freshness.
        self.data("robot")["stamp"] = 6 * SECOND
        with self.assertRaisesRegex(ValueError, "overlap"):
            self.read()
        self.rows = recording()
        self.data("robot", 1)["stamp"] += SECOND // 10
        with self.assertRaisesRegex(ValueError, "overlap"):
            self.read()
        self.rows = recording()
        fleet = self.rows[6]
        repeated = dict(fleet, sim_ns=8 * SECOND, received_ns=8 * SECOND)
        self.rows.insert(8, repeated)
        for i, row in enumerate(self.rows, 1):
            row["seq"] = i
        self.data("robot")["stamp"] = 7 * SECOND
        self.assertTrue(self.read()[0]["verified"])

    def test_reacquired_task_excludes_old_pose_even_if_fresh(self):
        fleet = self.rows[6]
        switch = dict(fleet, sim_ns=8 * SECOND, received_ns=8 * SECOND)
        gap = dict(switch, data=dict(name=FLEET, robots=[dict(name="tinyRobot2", task_id="")]))
        self.rows[7:7] = [gap, switch]
        for i, row in enumerate(self.rows, 1):
            row["seq"] = i
        self.data("robot")["stamp"] = 7 * SECOND
        with self.assertRaisesRegex(ValueError, "overlap"):
            self.read()

    def test_stale_or_stationary_robot(self):
        self.data("robot", 1)["stamp"] = self.data("robot")["stamp"]
        with self.assertRaisesRegex(ValueError, "invalid_pose"):
            self.read()
        self.rows = recording()
        self.data("robot", 1)["pose"] = [0.5, 0, 3]
        with self.assertRaisesRegex(ValueError, "overlap"):
            self.read()

    def test_launcher_zero_cannot_hide_a_child_crash(self):
        log = ""
        for i, name in enumerate(sorted(PROCESSES), 1):
            log += f"[INFO] [{name}-{i}]: process started with pid [{i}]\n"
            log += f"[INFO] [{name}-{i}]: process has finished cleanly [pid {i}]\n"
        self.assertEqual(clean_exits(log), sorted(PROCESSES))
        with self.assertRaisesRegex(ValueError, "unclean_child_shutdown"):
            clean_exits(log.replace("finished cleanly", "died", 1))
        self.data("shutdown")["clean_exits"].pop()
        with self.assertRaisesRegex(ValueError, "unclean_child_shutdown"):
            self.read()

    def test_both_tasks_require_clean_shutdown(self):
        self.data("shutdown")["exit_code"] = 1
        with self.assertRaisesRegex(ValueError, "launch_failed"):
            self.read()
        self.rows.pop()
        with self.assertRaisesRegex(ValueError, "incomplete_run"):
            self.read()

    def test_expired_wait_even_if_reply_is_available(self):
        within_deadline(9.99, 10, "late")
        for now in (10, 10.1):
            with self.assertRaisesRegex(TimeoutError, "late"):
                within_deadline(now, 10, "late")

    def test_pose_and_clock_freshness(self):
        now = 10 * SECOND
        sim = 4 * SECOND
        robots = {name: dict(received=now, stamp=sim, level="L1", pose=[0, 1, 0])
                  for name in ROBOTS}
        self.assertTrue(ready(now, sim, now, robots))
        self.assertFalse(ready(now, sim, now - 3 * SECOND, robots))
        for field, value in (("received", now - 3 * SECOND), ("stamp", sim - 3 * SECOND),
                             ("stamp", sim + SECOND), ("pose", [0, float("nan"), 0]),
                             ("level", "L2")):
            with self.subTest(field=field):
                bad = dict(robots, tinyRobot2={**robots["tinyRobot2"], field: value})
                self.assertFalse(ready(now, sim, now, bad))
        robots.pop("tinyRobot2")
        self.assertFalse(ready(now, sim, now, robots))


if __name__ == "__main__":
    unittest.main()
