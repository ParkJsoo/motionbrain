"""Read-only FastAPI for a completed Office recording on a private Unix socket."""
import argparse
from bisect import bisect_right
import hashlib
import io
import json
import os
from pathlib import Path
import re
import time
from uuid import uuid4

from fastapi import FastAPI
from fastapi.responses import JSONResponse
import yaml

from ros2_ws.src.motionbrain_fleet_sim.motionbrain_fleet_sim.replay import check, project
from tools.fleet_sim.evidence import replay

GRAPH = "install/share/rmf_demos_maps/maps/office/nav_graphs/0.yaml"


def digest(data):
    return hashlib.sha256(data).hexdigest()


def load(root):
    def read(name, limit=65536):
        with (root / name).open("rb") as stream:
            data = stream.read(limit + 1)
        check(len(data) <= limit, "oversized_recording")
        return data

    meta = json.loads(read("run.json"))
    run = meta["run_id"]
    check(meta["simulation"] is True and re.fullmatch("[0-9a-f]{32}", run), "simulation_only")
    manifest = read("assets.sha256")
    graph = read("graph.yaml")
    check(digest(manifest) == meta["assets_sha256"]
          and f"{digest(graph)}  {GRAPH}" in manifest.decode().splitlines(), "map_hash")
    result = json.loads(read("result.json"))
    raw = read("events.jsonl", 32 * 1024 * 1024)
    tasks = replay(io.BytesIO(raw))
    check(result["run_id"] == run == json.loads(raw.partition(b"\n")[0])["run_id"]
          and result.get("shutdown") == json.loads(raw.rstrip().rpartition(b"\n")[2])["data"]
          and tasks == result["tasks"], "result_mismatch")
    recording = project(map(json.loads, io.BytesIO(raw)), yaml.safe_load(graph), tasks)
    check(len(json.dumps(recording, allow_nan=False)) < 900_000, "snapshot_size")
    return run, digest(graph), recording


def latest(items, at):
    index = bisect_right(items, at, key=lambda item: item["at"])
    return items[index - 1]["seq"] if index else 0


def create_app(root, clock=time.monotonic):
    run, map_hash, recording = load(root)
    app = FastAPI(openapi_url=None, docs_url=None, redoc_url=None)
    instance = uuid4().hex
    started = None

    @app.get("/v1/fleet/snapshot")
    async def snapshot(known: str = ""):
        nonlocal started
        now = clock()
        if started is None:
            started = now
        at = min(int((now - started) * 1000), recording["duration"])
        payload = dict(instance=instance, run_id=run, map_hash=map_hash, at=at,
                       event_cursor=latest(recording["events"], at),
                       pose_seq={r: latest(items, at) for r, items in recording["poses"].items()})
        if known != instance:
            payload["recording"] = recording
        return JSONResponse(payload, headers={"Cache-Control": "no-store"})

    return app


if __name__ == "__main__":
    import uvicorn

    parser = argparse.ArgumentParser()
    parser.add_argument("directory", type=Path)
    parser.add_argument("--uds", required=True)
    args = parser.parse_args()
    socket = Path(args.uds)
    parent = socket.parent.stat()
    check(parent.st_uid == os.getuid() and not parent.st_mode & 0o077
          and not socket.exists() and not socket.is_symlink(), "private_socket_required")
    uvicorn.run(create_app(args.directory), uds=args.uds, access_log=False, proxy_headers=False)
