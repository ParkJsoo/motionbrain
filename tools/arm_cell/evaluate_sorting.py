"""Paired, fixed-seed comparisons for the offline workcell. No device or API imports."""
import argparse
import base64
from collections import Counter
from contextlib import ExitStack
from hashlib import sha256
from io import BytesIO
import json
import math
from pathlib import Path
from random import Random

import cv2
import mujoco as mj
import numpy as np
from PIL import Image

from learning.pink_prism_height import _pink_mask
from learning.relative_response_policy import RelativeResponsePolicy
from .sorting import Trial
from .sorting_world import ARMS, PICK, SIZE, TOP, URDF, model_xml

SCHEMA = "motionbrain.sorting.v1"


def cases():
    for i in range(10):
        seed = 8100+i
        rng = Random(seed)
        x, y = (rng.randint(-25, 25)/10000 for _ in range(2))
        yield dict(seed=seed, arm=ARMS[i % 2], destination="west" if i % 4 < 2 else "east",
                   offset=[.006 if i == 7 else x, y],
                   occluded={8: "side", 9: "near"}.get(i))


def dump(value):
    return json.dumps(value, allow_nan=False, separators=(",", ":"))


def thumbnail(image, width):
    thumb = image.copy()
    thumb.thumbnail((width, width))
    buf = BytesIO()
    thumb.save(buf, format="JPEG", quality=82)
    return base64.b64encode(buf.getvalue()).decode("ascii")


def error_mm(near, arm, actual):
    # Offline diagnostic only. Assume a known, upright part at the supply plane.
    x, y, w, h = cv2.boundingRect(_pink_mask(near))
    if not w or not h:
        return None
    scale = (PICK+.09-TOP-SIZE[2])*math.tan(math.radians(55)/2)/120
    sign = 1 if arm == ARMS[0] else -1
    estimate = np.array([x+w/2-160, 120-y-h/2])*scale*sign
    return round(float(np.linalg.norm(estimate-actual[:2]))*1000, 3)


class Capture:
    def __init__(self, folder, views, inputs):
        self.inputs = inputs
        self.folder, self.views = folder, views
        self.frames = []

    def __call__(self, trial, stage):
        data, score = trial.data, trial.score
        pair = []
        frame = dict(stage=stage, at=data.time, xyz=data.body("part").xpos.tolist(),
                     bottom=score.bottom, contacts=sorted(score.contact))
        # Fork both decisions from identical, pre-command RGB. The initial physics
        # and timestamps must match exactly. Never cache between seeds or stages.
        initial = stage.startswith("observe_")
        state = (data.time, data.qpos.tobytes(), data.qvel.tobytes(), data.ctrl.tobytes())
        for name, renderer in self.views.items():
            key = (stage, name)
            if initial and key in self.inputs:
                original, rgb = self.inputs[key]
                if state != original:
                    raise ValueError("initial_state_mismatch")
                rgb = rgb.copy()
            else:
                renderer.update_scene(data, camera=trial.arm+"/near" if name == "near" else name)
                rgb = renderer.render()
                if initial:
                    if trial.case["occluded"] == name:
                        # Explicit input fault, applied identically to both policies.
                        rgb[:] = 0
                    self.inputs[key] = state, rgb.copy()
            if name in ("side", "near"):
                pair.append(rgb)
            image = Image.fromarray(rgb)
            image.save(self.folder / (stage+"_"+name+".png"))
            frame[name] = thumbnail(image, 480 if name != "near" else 240)
        if stage.startswith("observe_"):
            frame["errorMm"] = error_mm(pair[1], trial.arm, frame["xyz"])
        self.frames.append(frame)
        return tuple(pair)


def attempt(folder, model, case, views, policy, inputs):
    folder.mkdir()
    capture = Capture(folder, views, inputs)
    trace = folder / "trace.jsonl"
    with trace.open("x") as log:
        def record(stage, data, score):
            log.write(dump(dict(tick=score.ticks, stage=stage, q=data.qpos.tolist(),
                                target=data.ctrl.tolist(), contact=sorted(score.contact),
                                bottom=score.bottom, fault=score.first_fault, collisions=sorted(score.collisions)))+"\n")

        trial = Trial(model, case, record)
        try:
            result = trial.run(capture, policy)
        except Exception as exc:
            # Keep the failed attempt and its denominator. Never repeat it with a new seed.
            result = dict(outcome="unknown", error=type(exc).__name__, decisions=[],
                          executed=trial.executed, collisions=sorted(trial.score.collisions),
                          firstFault=trial.score.first_fault)
            (folder / "error.txt").write_text(str(exc))
    return dict(**result, frames=capture.frames, trace=sha256(trace.read_bytes()).hexdigest())


def compare(rows):
    if len(rows) == 2:
        a, b = rows.values()
        if (len(a["decisions"]) != 2 or len(b["decisions"]) != 2
                or [d["images"] for d in a["decisions"]] != [d["images"] for d in b["decisions"]]):
            return False
    return True


def evaluate(output, artifact):
    policies = {"rule": None}
    digest = None
    if artifact:
        raw = artifact.read_bytes()
        policies["fixed"] = RelativeResponsePolicy(json.loads(raw))
        digest = sha256(raw).hexdigest()
    xml = model_xml()
    model = mj.MjModel.from_xml_string(xml)
    if not output.resolve().is_relative_to(URDF.parents[4]/".local"):
        raise ValueError("private_output_required")
    output.mkdir(mode=0o700, parents=True)
    (output / "model.xml").write_text(xml)
    manifest = dict(schema=SCHEMA, simulation=True, engine="MuJoCo "+mj.__version__,
                    policy=digest, urdf=sha256(URDF.read_bytes()).hexdigest(),
                    scene=sha256(xml.encode()).hexdigest(), cases=list(cases()))
    (output / "manifest.json").write_text(dump(manifest))
    rows = []
    with ExitStack() as stack:
        views = {name: stack.enter_context(mj.Renderer(model, h, w))
                 for name, h, w in (("side", 1080, 1920), ("near", 240, 320), ("cell", 360, 640))}
        for case in manifest["cases"]:
            results, inputs = {}, {}
            for name, policy in policies.items():
                folder = output / f"{case['seed']}-{name}"
                result = attempt(folder, model, case, views, policy, inputs)
                results[name] = result
                (folder / "result.json").write_text(dump(result))
                print(folder.name, result["outcome"], flush=True)
            rows.append(dict(results=results, comparable=compare(results)))
    stats = {}
    for name in policies:
        trials = [row["results"][name] for row in rows]
        stats[name] = dict(attempts=len(trials), executed=sum(t["executed"] for t in trials),
                           interventions=0, collisions=sum(bool(t.get("collisions")) for t in trials),
                           outcomes=dict(Counter(t["outcome"] for t in trials)))
    valid = all(r["comparable"] for r in rows) and all("unknown" not in s["outcomes"] for s in stats.values())
    (output / "report.json").write_text(dump(dict(**manifest, rows=rows, stats=stats, valid=valid)))
    print(dump(stats))
    return valid


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--policy", type=Path, help="Frozen RelativeResponsePolicy v1 JSON")
    args = parser.parse_args()
    raise SystemExit(0 if evaluate(args.output, args.policy) else 1)
