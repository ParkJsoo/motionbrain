"""Project verified Office events into a bounded replay. No ROS runtime or publishers."""
from math import isfinite

ROBOTS = ("tinyRobot1", "tinyRobot2")
DOORS = ("coe_door", "hardware_door", "main_door")
MS = 1_000_000


def check(ok, reason):
    if not ok:
        raise ValueError(reason)


def coords(values, size=2):
    check(len(values) == size and all(isfinite(x) and abs(x) < 100 for x in values), "coordinates")
    return [round(x, 5) for x in values]


def office_map(graph):
    check(graph["building_name"] == "building" and list(graph["levels"]) == ["L1"]
          and sorted(graph["doors"]) == list(DOORS), "office_map")
    level = graph["levels"]["L1"]
    vertices = [dict(point=coords([x, y]), name=attrs.get("name", ""))
                for x, y, attrs in level["vertices"]]
    lanes = sorted({tuple(sorted((a, b))) for a, b, _ in level["lanes"]})
    check(all(0 <= a < b < len(vertices) for a, b in lanes), "lane_index")
    doors = {}
    for name, door in graph["doors"].items():
        check(door["map"] == "L1" and len(door["endpoints"]) == 2, "door_map")
        doors[name] = [coords(p) for p in door["endpoints"]]
    return dict(vertices=vertices, lanes=lanes, doors=doors)


def project(rows, graph, tasks):
    poses = {name: [] for name in ROBOTS}
    stamps = dict.fromkeys(ROBOTS, -1)
    plans, events = [], []
    members, versions, modes, sessions, status = {}, {}, {}, {}, {}
    booking = {task["booking_id"]: task for task in tasks}
    request = {task["request_id"]: task for task in tasks}
    requested, accepted, confirmed = set(), set(), set()
    mapped = False
    dropped = 0

    for row in rows:
        kind, data = row["type"], row["data"]
        at, seq = row["sim_ns"] // MS, row["seq"]
        common = dict(at=at, seq=seq)
        if kind == "map":
            check(data["name"] == "building" and data["levels"] == ["L1"]
                  and sorted(data["doors"]) == list(DOORS), "map_mismatch")
            mapped = True
        elif kind == "robot":
            name, stamp = data["name"], data["stamp"]
            check(data["level"] == "L1" and name in poses, "unknown_pose")
            if stamp <= stamps[name] or stamp > row["sim_ns"] + 250 * MS:
                dropped += 1
                continue
            stamps[name] = stamp
            poses[name].append(dict(**common, stamp=stamp // MS, pose=coords(data["pose"], 3)))
        elif kind == "schedule":
            members = {p["id"]: p["description"]["name"] for p in data["participants"]
                       if p["description"]["owner"] == "tinyRobot"}
        elif kind == "itinerary":
            robot = members.get(data["participant"])
            version = data["itinerary_version"]
            check(robot in poses, "unknown_participant")
            if version <= versions.get(robot, -1):
                dropped += 1
                continue
            versions[robot] = version
            paths = []
            for path in data["itinerary"]:
                check(path["map"] == "L1", "plan_level")
                points = path["trajectory"]["waypoints"]
                paths.append([[w["time"] // MS, *coords(w["position"][:2])] for w in points])
            plans.append(dict(**common, robot=robot, plan_id=data["plan"],
                              itinerary_version=version, paths=paths))
        elif kind == "door":
            door, mode = data["door_name"], data["current_mode"]["value"]
            check(door in DOORS and mode in (0, 1, 2), "door_state")
            modes[door] = mode
            events.append(dict(**common, type="door", door=door, mode=mode))
        elif kind == "sessions":
            current = {d["door_name"]: sorted({s["requester_id"] for s in d["sessions"]})
                       for d in data["all_sessions"]}
            for door in DOORS:
                owners = current.get(door, [])
                check(all(owner in {"tinyRobot/" + r for r in ROBOTS} for owner in owners),
                      "session_owner")
                if owners != sessions.get(door, []):
                    events.append(dict(**common, type="session", door=door,
                                       owners=[o.split("/")[1] for o in owners]))
                sessions[door] = owners
        elif kind == "request":
            requested.add(data["request_id"])
            events.append(dict(**common, type="requested", mission=request[data["request_id"]]["kind"]))
        elif kind == "response" and data["request_id"] in requested and data["type"] == 2:
            task = request[data["request_id"]]
            if task["booking_id"] in accepted:
                dropped += 1
                continue
            accepted.add(task["booking_id"])
            events.append(dict(**common, type="accepted", mission=task["kind"],
                               booking=task["booking_id"]))
        elif kind == "dispatch" and data["status"] == 3 and data["task_id"] in accepted:
            ident = data["task_id"]
            if ident not in confirmed:
                confirmed.add(ident)
                events.append(dict(**common, type="dispatched", mission=booking[ident]["kind"]))
        elif kind == "task" and data["booking"]["id"] in accepted:
            ident = data["booking"]["id"]
            state = data["status"]
            if state not in ("queued", "underway", "standby", "completed", "canceled", "failed"):
                continue
            previous = status.get(ident, (None, None))[0]
            if previous in ("completed", "canceled", "failed") or (state == "queued" and previous in ("underway", "standby")):
                dropped += 1
                continue
            assigned = data["assigned_to"]
            robot = assigned["name"]
            check(assigned["group"] == "tinyRobot" and robot in poses, "unexpected_assignee")
            if status.get(ident) != (state, robot):
                status[ident] = (state, robot)
                events.append(dict(**common, type=state, mission=booking[ident]["kind"], robot=robot))

    check(mapped and len(modes) == 3 and all(poses.values()), "missing_observations")
    for index, event in enumerate(events, 1):
        event["id"] = index  # One heartbeat can update multiple doors at the same raw seq.
    return dict(graph=office_map(graph), poses=poses, plans=plans, events=events,
                duration=at, dropped=dropped)
