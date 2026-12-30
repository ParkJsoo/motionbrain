"""Local dispatch app. The web relay owns the private socket and process lifetime."""
import argparse
import asyncio
from contextlib import asynccontextmanager, suppress
import json
import os
from pathlib import Path
import subprocess
import time

import psycopg
import uvicorn

from .dispatch import app_for
from .fleet import check, latest, project
from .office_db import OfficeDB
from .office_worker import OfficeWorker


def create_dispatch(ledger, image):
    app = app_for(ledger)
    worker = OfficeWorker(ledger, image)

    async def supervise():
        while True:
            try:
                row = (await asyncio.to_thread(ledger.report))["mission"]
                if row and row["state"] == "queued":
                    try:
                        await worker.run(row["mission_id"])
                    except psycopg.Error:
                        # Lost the final commit. Never restart the child or reclaim this request.
                        while True:
                            await asyncio.sleep(1)
                            try:
                                await asyncio.to_thread(worker.finish, "storage_interrupted")
                                break
                            except psycopg.Error:
                                continue
                    return
                if row:
                    return
            except psycopg.Error:
                pass
            await asyncio.sleep(.4)

    @asynccontextmanager
    async def lifespan(_):
        watch = asyncio.create_task(supervise())
        try:
            yield
        finally:
            watch.cancel()
            with suppress(asyncio.CancelledError):
                await watch

    app.router.lifespan_context = lifespan

    @app.get("/v1/fleet/snapshot")
    async def snapshot():
        report = await asyncio.to_thread(ledger.report)
        mission = report["mission"]
        history = [dict(version=e["version"], state=e["state"], reason=e["reason"]) for e in report["events"]]
        payload = dict(run_id=report["run_id"], mission=mission, events=history,
                       frame=None, fresh=False, observation_error=False)
        if worker.graph and worker.trial:
            try:
                payload["frame"] = live_frame(worker, ledger.instance.hex)
                payload["fresh"] = time.monotonic() - worker.updated <= 2
            except (ValueError, TypeError, KeyError, IndexError, AttributeError, OverflowError):
                # Invalid telemetry must not hide a durable decision or block resolution.
                payload["observation_error"] = True
        return payload

    return app


def live_frame(worker, instance):
    rows = (e for e in worker.rows if e["type"] != "response" or
            (worker.trial.booking and e["data"]["payload"].get("success") is True))
    rec = project(rows, worker.graph, [worker.trial.result()])
    check(len(json.dumps(rec, allow_nan=False)) < 900_000, "snapshot_size")
    at = rec["duration"]
    return dict(instance=instance, run_id=worker.run_id, map_hash=worker.map_hash,
                at=at, event_cursor=latest(rec["events"], at), recording=rec,
                pose_seq={r: latest(items, at) for r, items in rec["poses"].items()})


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("directory", type=Path)
    parser.add_argument("--uds", required=True, type=Path)
    args = parser.parse_args()
    parent = args.uds.parent.stat()
    check(parent.st_uid == os.getuid() and not parent.st_mode & 0o077
          and not args.uds.exists() and not args.uds.is_symlink(), "private_socket_required")
    world = OfficeDB(args.directory)
    with world.open() as db:
        image = world.root / "office.id"
        if db.report()["mission"] is None:
            with (world.root / "build.log").open("wb") as output:
                subprocess.run(["docker", "build", "--iidfile", str(image), "tools/fleet_sim"],
                               stdout=output, stderr=subprocess.STDOUT, check=True)
        uvicorn.run(create_dispatch(db, image.read_text().strip() if image.exists() else ""),
                    uds=str(args.uds), access_log=False, proxy_headers=False)
