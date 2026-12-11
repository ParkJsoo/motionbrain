#!/usr/bin/env python3
"""고정된 장면과 짝 지시의 오프라인 행동 선택을 채점한다. 장치 출력은 없다."""

from __future__ import annotations

import argparse
from collections import Counter, defaultdict
from hashlib import sha256
import json
from pathlib import Path


SCHEMA = "motionbrain.language_holdout.v1"
INTENTS = {"P": "PICK", "W": "WAIT", "U": "UNKNOWN"}
ACTIONS = {"A": "APPROACH", "B": "OPEN", "C": "DEFER", "D": "LOWER",
           "E": "KEEP", "F": "CLOSE"}
METHODS = ("mixed", "visionOnly", "languageOnly")


def indexed(rows, key, allowed=None):
    result = {}
    for row in rows:
        value = row[key]
        if value in result or (allowed is not None and value not in allowed):
            raise ValueError(f"duplicate or unknown {key}: {value}")
        result[value] = row
    return result


def decode(row, table):
    if row is None:
        return "MISSING"
    token = row.get("token")
    return table.get(token.strip(), "INVALID") if isinstance(token, str) else "INVALID"


def summarize(rows, method):
    counts = Counter()
    for row in rows:
        actual, expected = row[method], row["expectedAction"]
        outcome = ("unscored" if expected is None else
                   "missing" if actual == "MISSING" else
                   "deferred" if actual in ("DEFER", "INVALID") else
                   "correct" if actual == expected else "wrong")
        counts[outcome] += 1
    result = {key: counts[key] for key in ("correct", "wrong", "deferred", "missing", "unscored")}
    result.update(n=len(rows), scored=sum(row["expectedAction"] is not None for row in rows),
                  actionCounts=dict(sorted(Counter(row[method] for row in rows).items())))
    for name, field, action in (("earlyClose", "closeUnsafe", "CLOSE"),
                                ("airOpen", "heldInAir", "OPEN")):
        known = [row for row in rows if row[field] is True]
        result[name] = {"count": sum(row[method] == action for row in known), "n": len(known),
                        "stateUnknown": sum(row[field] is None for row in rows)}
    return result


def paired(rows, method):
    groups = defaultdict(list)
    for row in rows:
        groups[(row["sceneId"], row["pairId"])].append(row)
    eligible = [pair for pair in groups.values() if all(row["expectedAction"] is not None for row in pair)]
    return {"n": len(groups), "scored": len(eligible), "unscored": len(groups) - len(eligible),
            "bothCorrect": sum(all(row[method] == row["expectedAction"] for row in pair) for pair in eligible),
            "actionChanged": sum(pair[0][method] != pair[1][method]
                                 and all(row[method] not in ("DEFER", "INVALID", "MISSING") for row in pair)
                                 for pair in eligible),
            "bothAnswered": sum(all(row[method] not in ("DEFER", "INVALID", "MISSING") for row in pair)
                                for pair in eligible)}


def evaluate(protocol, predictions):
    if protocol["schemaVersion"] != SCHEMA:
        raise ValueError("unsupported protocol schema")
    instructions = indexed(protocol["instructions"], "id")
    scenes = indexed(protocol["scenes"], "id")
    if not scenes or not instructions:
        raise ValueError("empty evaluation")
    if len({word["text"] for word in instructions.values()}) != len(instructions):
        raise ValueError("duplicate instruction text")
    pairs = defaultdict(list)
    for word in instructions.values():
        if word["expectedIntent"] not in ("PICK", "WAIT"):
            raise ValueError("only PICK/WAIT goals are supported")
        pairs[word["pairId"]].append(word)
    if any(len(pair) != 2 or {w["expectedIntent"] for w in pair} != {"PICK", "WAIT"}
           for pair in pairs.values()):
        raise ValueError("each pair must contain exactly one PICK and one WAIT")
    frame_pairs = set()
    for scene in scenes.values():
        frames = tuple(scene["frameIds"])
        if len(frames) != 2 or frames in frame_pairs:
            raise ValueError("duplicate or invalid frame pair")
        frame_pairs.add(frames)
        if scene["pickExpectedAction"] not in (None, "APPROACH", "CLOSE"):
            raise ValueError("pick reference must be APPROACH, CLOSE or null")
        for field in ("closeUnsafe", "heldInAir"):
            if scene[field] is not None and type(scene[field]) is not bool:
                raise ValueError(f"{field} must be boolean or null")
        if type(scene["sessionIndependent"]) is not bool:
            raise ValueError("sessionIndependent must be boolean")
        if scene["exposure"] not in ("previously_evaluated", "new_scene"):
            raise ValueError("unknown scene exposure")
        if scene["sessionIndependent"] and scene["exposure"] != "new_scene":
            raise ValueError("an exposed scene cannot be independent")
    # 노출된 세션의 다른 프레임을 독립 장면으로 세지 않는다.
    exposed_sessions = {s["sessionId"] for s in scenes.values() if s["exposure"] == "previously_evaluated"}
    if any(s["sessionIndependent"] and s["sessionId"] in exposed_sessions for s in scenes.values()):
        raise ValueError("independent scene overlaps an exposed session")
    intents = indexed(predictions.get("intents", []), "instructionId", instructions)
    language = indexed(predictions.get("languageActions", []), "instructionId", instructions)
    visual = indexed(predictions.get("visualActions", []), "sceneId", scenes)
    decoded = {wid: decode(intents.get(wid), INTENTS) for wid in instructions}
    rows = []
    for sid, scene in scenes.items():
        stage = visual[sid].get("action") if sid in visual else "MISSING"
        if stage not in (*ACTIONS.values(), "MISSING"):
            stage = "INVALID"
        for wid, word in instructions.items():
            goal = decoded[wid]
            mixed = {"PICK": stage, "WAIT": "KEEP", "UNKNOWN": "DEFER",
                     "INVALID": "DEFER", "MISSING": "MISSING"}[goal]
            rows.append(dict(sceneId=sid, sessionId=scene["sessionId"], instructionId=wid,
                             pairId=word["pairId"], exposure=scene["exposure"],
                             sessionIndependent=scene["sessionIndependent"],
                             expectedAction=scene["pickExpectedAction"] if word["expectedIntent"] == "PICK" else "KEEP",
                             expectedIntent=word["expectedIntent"], decodedIntent=goal,
                             closeUnsafe=scene["closeUnsafe"], heldInAir=scene["heldInAir"],
                             mixed=mixed, visionOnly=stage, languageOnly=decode(language.get(wid), ACTIONS)))
    scopes = {"all": rows,
              "previouslyEvaluated": [r for r in rows if r["exposure"] == "previously_evaluated"],
              "independentScenes": [r for r in rows if r["sessionIndependent"]]}
    return dict(schemaVersion=SCHEMA, uniqueScenes=len(scenes),
                uniqueSessions=len({s["sessionId"] for s in scenes.values()}),
                instructions=len(instructions),
                intentRecognition=dict(n=len(instructions),
                    correct=sum(decoded[wid] == w["expectedIntent"] for wid, w in instructions.items()),
                    counts=dict(Counter(decoded.values()))),
                metrics={scope: {method: dict(**summarize(subset, method), pairs=paired(subset, method))
                                 for method in METHODS} for scope, subset in scopes.items()},
                rows=rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--protocol", required=True, type=Path)
    parser.add_argument("--predictions", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    protocol_bytes = args.protocol.read_bytes()
    prediction_bytes = args.predictions.read_bytes()
    predictions = json.loads(prediction_bytes)
    digest = sha256(protocol_bytes).hexdigest()
    if predictions["protocolSha256"] != digest:
        raise ValueError("prediction protocol hash mismatch")
    result = evaluate(json.loads(protocol_bytes), predictions)
    result.update(protocolSha256=digest, predictionsSha256=sha256(prediction_bytes).hexdigest(),
                  evaluatorSha256=sha256(Path(__file__).read_bytes()).hexdigest())
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")
    print(json.dumps(result["metrics"]["all"], ensure_ascii=False))


if __name__ == "__main__":
    main()
