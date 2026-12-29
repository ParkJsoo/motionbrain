"""Compare two local instances with the same saved test frames. No image output."""
import argparse
import json
from pathlib import Path
from time import perf_counter

import httpx
import numpy as np

from learning import robot_yolo as yolo
from learning.yolo_tracking import Box, iou, match
from .engine import PROVIDERS


def box(row):
    return Box(row['label'], *row['xywh'], row['score'])


def compare(left, right):
    if left['cropSha256'] != right['cropSha256']:
        raise ValueError('different input pixels')
    a, b = (dict(enumerate(map(box, result['boxes']))) for result in (left, right))
    pairs = match(a, b, .95)
    p, q = left['pillar'], right['pillar']
    return dict(boxesAgree=len(pairs) == len(a) == len(b),
                pillarAgrees=(left['pillarSource'] == right['pillarSource'] and
                              ((p is None and q is None) or
                               (p is not None and q is not None and iou(box(p), box(q)) >= .95))),
                cpuUnmatched=len(a) - len(pairs), coremlUnmatched=len(b) - len(pairs),
                scoreDelta=max((abs(a[i].score - b[j].score) for i, j in pairs.items()), default=0))


def request(client, model, frame, raw):
    start = perf_counter()
    response = client.post('/v1/detect', content=raw,
                           headers={'Content-Type': 'image/png', 'X-Frame-Id': frame})
    total = (perf_counter() - start) * 1000
    result = response.raise_for_status().json()
    if (result['sourceFrameId'] != frame or result['detectionSourceFrameId'] != frame
            or result['modelSha256'] != model or result['imageSha256'] != yolo.sha(raw)
            or result['imageSize'] != [yolo.SIZE]*2 or result['controlEligible'] is not False):
        raise ValueError('unexpected response identity or contract')
    result['timingMs']['http'] = total
    return result


def summarize(results):
    timings = [r['timingMs'] for r in results]
    return dict(frames=len(results), sequentialFps=round(1000 * len(results) / sum(
        t['http'] for t in timings), 2),
        missing={name: sum(not any(b['label'] == name for b in r['boxes']) for r in results)
                 for name in yolo.CLASSES},
        pillarNull=sum(r['pillar'] is None for r in results),
        ms={key: dict(zip(('p50', 'p95'), np.round(np.percentile(
            [t[key] for t in timings], [50, 95]), 3).tolist())) for key in timings[0]})


def run(dataset, cpu, coreml):
    clients = {'ort-cpu': cpu, 'coreml': coreml}
    models = {}
    for name, client in clients.items():
        info = client.get('/v1/model').raise_for_status().json()
        if info.pop('provider') != PROVIDERS[name] or info['controlEligible'] is not False:
            raise ValueError('wrong provider or pipeline')
        models[name] = info
    if models['ort-cpu'] != models['coreml']:
        raise ValueError('model or pipeline mismatch')
    model = models['ort-cpu']['modelSha256']
    groups, source = yolo.dataset(dataset)
    manifest = json.loads(yolo.read(dataset / 'manifest.json', source['manifestSha256']))
    hashes = {row['name']: row['sha256'] for row in manifest['rows']}
    results = {name: [] for name in clients}
    differences = []
    for split in yolo.TEST_SPLITS:
        for frame, image, _ in groups[split]:
            raw = yolo.read(dataset / 'raw' / (frame + '.png'), hashes[frame])
            for name, client in clients.items():
                result = request(client, model, frame, raw)
                if result['cropSha256'] != yolo.sha(image.tobytes()):
                    raise ValueError('input differs from verified OpenCV pixels')
                results[name].append(result)
            differences.append(compare(results['ort-cpu'][-1], results['coreml'][-1]))
    return dict(modelSha256=model, manifestSha256=source['manifestSha256'],
                frames={split: len(groups[split]) for split in yolo.TEST_SPLITS},
                providers={name: summarize(rows) for name, rows in results.items()},
                totals={key: sum(row[key] for row in differences)
                        for key in ('boxesAgree', 'pillarAgrees', 'cpuUnmatched', 'coremlUnmatched')},
                maxMatchedScoreDelta=max(row['scoreDelta'] for row in differences))


def local(port):
    return httpx.Client(base_url=f'http://127.0.0.1:{port}', trust_env=False, timeout=10)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dataset', type=Path)
    parser.add_argument('--cpu-port', type=int, default=18473)
    parser.add_argument('--coreml-port', type=int, default=18474)
    args = parser.parse_args()
    with local(args.cpu_port) as cpu, local(args.coreml_port) as coreml:
        print(json.dumps(run(args.dataset, cpu, coreml), indent=2))
