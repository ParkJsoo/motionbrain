"""Read the policy recorder from a separate observer. Never publish a vote."""
import argparse
from contextlib import contextmanager
import json
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from learning.artifacts import _decode_json, _read
from learning.dual_view_policy import usable
from learning import robot_yolo as data
from learning.robot_yolo_stream import Recorder, consume, require
from learning.yolo_advice import external_boxes
from tools import stream_robot_yolo as stream


def settings(path):
    config = _decode_json(path.read_bytes())
    args = argparse.Namespace(model=Path(config['model']), verifier_training=Path(config['verifierTraining']),
                              gripper_templates=config['gripperTemplates'], engine=config['engine'],
                              fast_prediction=config.get('fastPrediction', False))
    if (args.engine not in ('coreml', 'ort-cpu') or type(args.fast_prediction) is not bool
            or (args.fast_prediction and args.engine != 'coreml')
            or not isinstance(args.gripper_templates, list) or not args.gripper_templates
            or not all(isinstance(t, str) and t for t in args.gripper_templates)):
        raise ValueError('invalid policy observer settings')
    return args


def near_clocks(root, boot):
    clocks = {}
    for path in root.glob('gripper*/capture-*/source-binding.json'):
        record = _decode_json(_read(root, path.relative_to(root).as_posix()))['record']
        stamp = record['frame']['frameId']
        if (record['hostClockId'] != root.name or not stamp.startswith(boot + ':')
                or stamp in clocks):
            raise ValueError('unbound gripper frame')
        clocks[stamp] = dict(sourceEarliest=record['sourceEarliest'], sourceLatest=record['sourceLatest'],
                             availableAt=record['persistedAt'])
    return clocks


def compare(root, reader, predictions, mode):
    plan_raw = _read(root, 'plan.json')
    plan = _decode_json(plan_raw)
    expected = plan['external']
    require(reader.identity, sessionId=root.name, deviceUniqueId=expected['deviceUniqueId'],
            viewConfigurationId=expected['viewConfigurationId'])
    if reader.config != expected['configurationSha256']:
        raise ValueError('observer camera configuration changed')
    near = near_clocks(root, plan['gripperBootId'])
    by_id = {}
    for f, line in zip(reader.files, predictions.splitlines(), strict=True):
        row = _decode_json(line)
        require(row, frameId=f['frameId'], index=f['frameIndex'], controlEligible=False,
                mode=mode, sourceEarliest=f['sourceEarliest'], stdoutReadAt=f['stdoutReadAt'])
        by_id[f['frameId']] = f, row
    raw = _read(root, 'decisions.jsonl')
    if not raw.endswith(b'\n'):
        raise ValueError('empty or truncated decisions')
    pairs = []
    previous = None
    for line in raw.splitlines():
        vote = _decode_json(line)
        f, row = by_id[vote['frameId']]
        ext = dict(sourceEarliest=f['sourceEarliest'], sourceLatest=f['sourceLatest'],
                   availableAt=f['stdoutReadAt'])
        # The camera can run faster than the policy. Frame gaps are normal,
        # but each vote must still identify the preceding decision.
        link = vote['previousPair']
        if previous is None:
            if link is not None:
                raise ValueError('missing initial decision')
        elif (not isinstance(link, dict)
              or any(link.get(k) != previous[k] for k in
                     ('frameId', 'nearFrameId', 'extClock', 'nearClock', 'action'))
              or f['frameIndex'] <= by_id[previous['frameId']][0]['frameIndex']
              or vote['decidedAt'] < previous['decidedAt']):
            raise ValueError('broken decision history')
        if (vote['extClock'] != ext
                or vote['nearClock'] != near.pop(vote['nearFrameId'], None)
                or not isinstance(vote['nearClock'], dict)):
            raise ValueError('unbound or repeated decision')
        previous = vote
        pair = dict(frameId=f['frameId'], nearFrameId=vote['nearFrameId'], pixelSha256=f['pixelSha256'],
                    decidedAt=vote['decidedAt'], recordedAction=vote['action'], reason=vote.get('reason'),
                    pairFreshAtDecision=usable(vote, 0, vote['decidedAt'], plan['maxAge'], plan['maxSkew']),
                    policySideBox=(vote.get('features') or {}).get('sideBox'),
                    status=row['status'], controlEligible=False)
        if row['status'] == 'processed':
            # Convert the final crop boxes to original image pixels. The policy
            # box may be registered to a table reference, so keep it separate.
            pair['externalBoxes'] = external_boxes(row['boxes'])
            pair['readToDetectionMs'] = row['readToDetectionMs']
            if mode == 'follow':
                pair['completedByDecision'] = (f['stdoutReadAt'] + row['readToDetectionMs']/1000
                                               <= vote['decidedAt'])
        elif row['status'] not in ('superseded', 'staleBefore', 'staleAfter') or 'boxes' in row:
            raise ValueError('invalid detector result')
        if mode == 'follow' and 'yoloAdvice' in vote:
            pair['yoloAdvice'] = vote['yoloAdvice']
        pairs.append(pair)
    return dict(controlEligible=False, trainingEligible=False, mode=mode, planSha256=data.sha(plan_raw),
                decisionsSha256=data.sha(raw), predictionsSha256=data.sha(predictions), pairs=pairs)


def run(root, config, output, *, ready=None, finished=None, advice_buffer=None):
    follow = ready is not None
    if (follow and output != root/'yolo-observer') or (not follow and output.is_relative_to(root)):
        raise ValueError('observer output must be separate')
    args = settings(config)
    stream.cv2.setNumThreads(0)
    stream.cv2.ocl.setUseOpenCL(False)
    detector, digest = stream.prepare(args, output)
    folder = root/'external-stream'
    if follow:
        ready.set()
        deadline = time.monotonic() + 35
        while not (folder/'host-ingress/0000.json').exists():
            if finished.is_set() or time.monotonic() >= deadline:
                raise ValueError('missing policy stream')
            time.sleep(.01)
    reader = Recorder(folder)
    with (output/'predictions.jsonl').open('x') as log:
        options = dict(advice_buffer=advice_buffer) if advice_buffer is not None else {}
        summary = consume(reader, detector, log, follow=follow, **options)
    if follow and not finished.wait(45):
        raise ValueError('policy capture not confirmed')
    result = compare(root, reader, _read(output, 'predictions.jsonl'), summary['mode'])
    encoded = json.dumps(result, allow_nan=False).encode()
    with (output/'comparison.json').open('xb') as sink:
        sink.write(encoded)
    summary.update(decisions=len(result['pairs']), comparisonSha256=data.sha(encoded),
                   verifier=detector.verifier.info, trainingEligible=False)
    return stream.complete(args, output, detector, digest, summary)


@contextmanager
def observer(ctx, root, config, *, ready, finished, advice_buffer=None):
    # Single-writer flags remain usable if the other process dies while waiting.
    job = ctx.Process(target=run, args=(root, config, root/'yolo-observer'),
                      kwargs=dict(ready=ready, finished=finished, advice_buffer=advice_buffer))
    job.start()
    try:
        deadline = time.monotonic() + 90
        while not ready.wait(.1):
            if not job.is_alive() or time.monotonic() >= deadline:
                raise RuntimeError('YOLO observer preparation failed')

        def finish():
            finished.set()
            job.join(timeout=15)
            return job.exitcode == 0

        yield finish
    finally:
        if job.is_alive():
            job.terminate()
            job.join(timeout=2)
            if job.is_alive():
                job.kill()
                job.join(timeout=2)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='Replay an existing dual-view observation without camera access')
    for key in ('session', 'config', 'output'):
        parser.add_argument('--'+key, type=Path, required=True)
    options = parser.parse_args()
    print(json.dumps(run(options.session.resolve(strict=True), options.config, options.output.resolve())))
