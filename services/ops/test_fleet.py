"""No simulator or ROS installation required."""
import json
import tempfile
from pathlib import Path
import unittest

from fastapi.testclient import TestClient

from services.ops.fleet import GRAPH, create_app, digest, load, replay
from tests.test_fleet_simulation import recording
from tools.fleet_sim.evidence import DOORS


def fixture(root):
    graph = json.dumps(dict(building_name="building", levels={"L1": dict(
        vertices=[[0, 0, {"name": "coe"}], [1, 0, {"name": "lounge"}]], lanes=[[0, 1, {}]])},
        doors={d: dict(map="L1", endpoints=[[0, 0], [0, 1]]) for d in DOORS})).encode()
    manifest = f"{digest(graph)}  {GRAPH}\n".encode()
    (root / "graph.yaml").write_bytes(graph)
    (root / "assets.sha256").write_bytes(manifest)
    run = "d" * 32
    (root / "run.json").write_text(json.dumps(
        dict(run_id=run, simulation=True, assets_sha256=digest(manifest))))
    rows = recording()
    start = [("map", dict(name="building", levels=["L1"], doors=sorted(DOORS)))]
    start += [("door", dict(door_name=d, current_mode={"value": 0})) for d in sorted(DOORS)]
    rows[:0] = [dict(type=k, data=d, sim_ns=0, received_ns=0) for k, d in start]
    for i, row in enumerate(rows, 1):
        row.update(seq=i, run_id=run)
        data = row["data"]
        if row["type"] == "request":
            data["requester"] = run
        elif row["type"] == "task":
            data["booking"]["requester"] = run
        elif row["type"] == "response" and data["type"] == 2:
            data["payload"]["state"]["booking"]["requester"] = run
    path = root / "events.jsonl"
    path.write_text("".join(json.dumps(row) + "\n" for row in rows))
    (root / "result.json").write_text(json.dumps(dict(run_id=run, tasks=replay(path), shutdown=rows[-1]["data"])))
    return rows


class FleetReplay(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.rows = fixture(self.root)

    def test_read_only_and_generation(self):
        now = 100
        api = TestClient(create_app(self.root, lambda: now))
        path = "/v1/fleet/snapshot"
        first = api.get(path).json()
        self.assertEqual(first["pose_seq"]["tinyRobot2"], 0)
        self.assertEqual(first["recording"]["events"][6]["type"], "dispatched")
        now += 9
        tick = api.get(path, params={"known": first["instance"]}).json()
        self.assertNotIn("recording", tick)
        self.assertEqual(tick["pose_seq"], {"tinyRobot2": 13, "tinyRobot1": 0})
        self.assertGreater(tick["event_cursor"], first["event_cursor"])
        now += 100
        end = api.get(path, params={"known": "previous"}).json()
        self.assertEqual(end["at"], end["recording"]["duration"])
        self.assertEqual(api.post(path).status_code, 405)
        self.assertEqual(api.get("/v1/monitor").status_code, 404)

    def test_wrong_graph(self):
        (self.root / "graph.yaml").write_text("bad")
        with self.assertRaisesRegex(ValueError, "map_hash"):
            load(self.root)

    def test_incomplete_recording(self):
        (self.root / "events.jsonl").write_text(
            "".join(json.dumps(r) + "\n" for r in self.rows[:-1]))
        with self.assertRaisesRegex(ValueError, "incomplete_run"):
            load(self.root)

    def test_shutdown_disagrees(self):
        result = self.root / "result.json"
        data = json.loads(result.read_text())
        data["shutdown"]["exit_code"] = 1
        result.write_text(json.dumps(data))
        with self.assertRaisesRegex(ValueError, "result_mismatch"):
            load(self.root)

    def test_itinerary_versions_and_multi_door_heartbeat(self):
        before = [
            ("schedule", dict(participants=[dict(id=8, description=dict(
                name="tinyRobot1", owner="tinyRobot"))])),
            ("itinerary", dict(participant=8, plan=2, itinerary_version=173, itinerary=[])),
            ("itinerary", dict(participant=8, plan=3, itinerary_version=172, itinerary=[])),
            ("sessions", dict(all_sessions=[dict(door_name=d, sessions=[
                dict(requester_id="tinyRobot/tinyRobot1")]) for d in sorted(DOORS)])),
        ]
        self.rows[:0] = [dict(type=k, data=d, sim_ns=0, received_ns=0, run_id="d"*32)
                         for k, d in before]
        for i, row in enumerate(self.rows, 1):
            row["seq"] = i
        (self.root / "events.jsonl").write_text(
            "".join(json.dumps(r) + "\n" for r in self.rows))
        _, _, result = load(self.root)
        self.assertEqual(result["dropped"], 1)
        self.assertEqual([(p["plan_id"], p["itinerary_version"]) for p in result["plans"]], [(2, 173)])
        self.assertEqual([e["id"] for e in result["events"] if e["seq"] == 4], [1, 2, 3])

    def test_mixed_results(self):
        (self.root / "result.json").write_text('{"run_id":"other"}')
        with self.assertRaisesRegex(ValueError, "result_mismatch"):
            load(self.root)

    def test_projection_never_backfills_pre_booking_observations(self):
        request, response, task, dispatch = self.rows[5], self.rows[7], self.rows[8], self.rows[9]
        def early(row):
            return dict(row, sim_ns=request["sim_ns"], received_ns=request["received_ns"])

        self.rows[6:6] = [early(dispatch), early(dict(task, data=dict(task["data"], status="canceled")))]
        self.rows.insert(5, early(response))
        for i, row in enumerate(self.rows, 1):
            row["seq"] = i
        (self.root / "events.jsonl").write_text(
            "".join(json.dumps(r) + "\n" for r in self.rows))
        _, _, result = load(self.root)
        events = [(e["type"], e["seq"]) for e in result["events"] if e.get("mission") == "delivery"]
        self.assertEqual(events, [("requested", request["seq"]), ("accepted", response["seq"]),
                                  ("underway", task["seq"]), ("dispatched", dispatch["seq"]),
                                  ("completed", self.rows[16]["seq"])])

    def test_late_task_and_response_cannot_reopen_completed_delivery(self):
        completed = self.rows[13]
        late = dict(completed["data"], status="standby")
        self.rows[14:14] = [dict(completed, data=late),
                            dict(completed, type="response", data=self.rows[7]["data"])]
        for i, row in enumerate(self.rows, 1):
            row["seq"] = i
        (self.root / "events.jsonl").write_text(
            "".join(json.dumps(r) + "\n" for r in self.rows))
        _, _, result = load(self.root)
        self.assertEqual(result["dropped"], 2)
        events = [e["type"] for e in result["events"] if e.get("mission") == "delivery"]
        self.assertEqual(events, ["requested", "accepted", "underway", "dispatched", "completed"])

    def test_late_pose_between_missions_is_discarded(self):
        old = self.rows[12]
        self.rows.insert(14, dict(old, sim_ns=10**10, received_ns=10**10))
        for i, row in enumerate(self.rows, 1):
            row["seq"] = i
        (self.root / "events.jsonl").write_text(
            "".join(json.dumps(r) + "\n" for r in self.rows))
        _, _, result = load(self.root)
        self.assertEqual(result["dropped"], 1)
        self.assertEqual(len(result["poses"]["tinyRobot2"]), 2)
