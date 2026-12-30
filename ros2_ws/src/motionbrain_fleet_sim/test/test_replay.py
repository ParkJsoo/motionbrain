import unittest

from motionbrain_fleet_sim.replay import DOORS, office_map, project


class OfficeReplayTest(unittest.TestCase):
    def test_rejects_missing_observations(self):
        with self.assertRaisesRegex(ValueError, "missing_observations"):
            project([], {}, [])

    def test_office_lanes_must_reference_existing_vertices(self):
        level = {"vertices": [[0, 0, {}], [1, 0, {}]], "lanes": [[0, 1, {}], [1, 0, {}]]}
        door = {"map": "L1", "endpoints": [[0, 0], [1, 0]]}
        graph = {"building_name": "building", "levels": {"L1": level},
                 "doors": dict.fromkeys(DOORS, door)}
        self.assertEqual(office_map(graph)["lanes"], [(0, 1)])
        level["lanes"].append([1, 2, {}])
        with self.assertRaisesRegex(ValueError, "lane_index"):
            office_map(graph)
