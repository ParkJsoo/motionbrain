#!/usr/bin/env python3
"""탁상 양안 기록 비교. 새 디렉터리에 진단과 선택적 로컬 Rerun 영상만 쓴다."""
import argparse
from collections import Counter, defaultdict
from contextlib import contextmanager
import hashlib
import json
from pathlib import Path
import statistics
import sys

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from learning.action_journal import journal_snapshot
from learning.perception_replay import read, replay, require


def _encode(value):
    return json.dumps(value, allow_nan=False, ensure_ascii=False, sort_keys=True)


def labels_from(files):
    labels = {}
    for view, path in files.items():
        if path is None:
            continue
        field = 'frameId' if view == 'side' else 'nearFrameId'
        for row in read(path):
            key = view, row[field]
            require(key not in labels, 'duplicate_label')
            labels[key] = row
    return labels


def metrics(errors):
    result = {}
    for name, values in sorted(errors.items()):
        valid = [float(x) for x in values if x is not None]
        result[name] = dict(labeled=len(values), measured=len(valid),
                            median=statistics.median(valid) if valid else None,
                            mean=statistics.mean(valid) if valid else None,
                            worst=(min(valid) if name.endswith('IoU') else max(valid)) if valid else None)
    return result


def overlay(record, side, near, mask):
    """원본 복사본에만 겹쳐 그린다. 집게 위 영상의 가린 픽셀은 칠하지 않는다."""
    g = record['geometry']
    a = np.asarray(side.convert('RGB')).copy()
    b = np.asarray(near.convert('RGB')).copy()
    if mask is not None:
        b[mask > 0] = .6*b[mask > 0] + .4*np.array([40, 255, 165])
    if 'sideBox' in g:
        x, y, w, h = g['sideBox']
        cv2.rectangle(a, (x, y), (x+w-1, y+h-1), (32, 230, 170), 3)
        cv2.line(a, (x+w//2, y), (x+w//2, y+h), (245, 230, 85), 2)
        cv2.drawMarker(a, tuple(np.rint(g['sideTip']).astype(int)), (60, 221, 255), cv2.MARKER_CROSS, 34, 3)
        depths = (record['features'] or {}).get('edgeOverlapDepth')
        for i, d in enumerate(depths or []):
            cv2.line(a, (x-24+8*i, y), (x-24+8*i, y+d), (255, 150, 40), 4)
    if 'nearBox' in g:
        x, y, w, h = g['nearBox']
        cv2.line(b, (x+w//2, y), (x+w//2, y+h), (245, 230, 85))
        for i, key in enumerate(('left', 'right')):
            x, y = np.rint(g[key]).astype(int)
            dx = round(42*np.tan(np.deg2rad(g['axisDeg'][i])))
            cv2.line(b, (x, y), (x-dx, y-42), (80, 215, 255), 1)
            cv2.circle(b, (x, y), 3, (80, 215, 255), -1)
            cv2.line(b, (g['inner'][i], y-4), (g['inner'][i], y+4), (255, 150, 40), 2)
    return a, b


@contextmanager
def recording(path):
    if path is None:
        yield None
        return
    import rerun as rr
    stream = rr.RecordingStream('motionbrain_table_review')
    stream.save(str(path))
    try:
        def log(index, record, side, near, mask):
            stream.set_time('pair', sequence=index)
            for name, image in zip(('side', 'near'), overlay(record, side, near, mask)):
                stream.log(name, rr.Image(image).compress(jpeg_quality=90))
            for name in ('gap', 'innerGap', 'objectPixels'):
                if name in record['geometry']:
                    stream.log('measured/'+name, rr.Scalars(record['geometry'][name]))
            for group in ('within', 'cross'):
                if group in record:
                    scores = record[group]['fixed']['scores']
                    stream.log('similarity/'+group, rr.Scalars(min(map(min, scores))))
            if 'comparison' in record:
                decision = record['comparison']
                for name, step in decision['approach']['scenarios'].items():
                    stream.log('depth/'+name, rr.Scalars(step['depthPx'][1]))
                if record['features']:
                    stream.log('depth/current', rr.Scalars(max(record['features']['distalDepth'])))
                stream.log('candidates', rr.TextLog(_encode(decision)))
            if 'postObservation' in record:
                stream.log('outcome', rr.TextLog(_encode(record['postObservation'])))
            stream.log('diagnostic', rr.TextLog(_encode({k: record.get(k) for k in
                       ('capture', 'index', 'original', 'diagnostics', 'within', 'cross', 'interval')})))
        yield log
        stream.flush()
    finally:
        stream.disconnect()


def run(cohort, journal, output, *, side_labels=None, near_labels=None, rrd=False, compare_actions=False):
    """목록은 사용자가 보관한 신뢰 가능한 로컬 촬영 경로만 받는다."""
    inputs = read(cohort)
    require(isinstance(inputs, list) and inputs, 'empty_cohort')
    labels = labels_from({'side': side_labels, 'near': near_labels})
    with journal_snapshot(journal) as (rows, _, exists):
        require(exists, 'missing_journal')
        commands = {r['commandId']: r for r in rows}
    output.mkdir(mode=0o700, parents=True, exist_ok=False)
    seen, used = set(), set()
    errors = defaultdict(list)
    refs, sessions = {}, {}
    groups = defaultdict(Counter)
    total = 0
    with recording(output/'replay.rrd' if rrd else None) as log, (output/'pairs.jsonl').open('x') as fp:
        def emit(record, side, near, mask):
            nonlocal total
            record['capture'] = name
            for view, result in record['annotations'].items():
                for metric, value in result['metrics'].items():
                    errors[f"{view}/{result['visibility']}/{metric}"].append(value)
            fp.write(_encode(record)+'\n')
            if log:
                log(total, record, side, near, mask)
            total += 1

        for item in inputs:
            name = item['name']
            require(isinstance(name, str) and name and name not in sessions, 'duplicate_capture')
            path = Path(item['directory'])
            source = item.get('reference')
            require(source is None or source in refs, 'reference_must_precede_capture')
            config = read(path/'plan.json')['external']
            if source is not None:
                require(config == refs[source][0], 'reference_configuration_changed')
            anchors, summary = replay(path, commands, labels, seen, emit, read(Path(item['before'])),
                                      read(Path(item['after'])), refs[source][1] if source else None,
                                      item.get('anchorIndices', [0, 1]), compare_actions=compare_actions)
            if compare_actions:
                group = item.get('group', name)
                require(isinstance(group, str) and group, 'missing_group')
                groups[group].update(summary['comparison']['counts'])
                summary['group'] = group
            refs[name] = config, anchors
            if summary['execution']:
                cid = summary['execution']['commandId']
                require(cid not in used, 'reused_command')
                used.add(cid)
            sessions[name] = dict(summary, reference=source,
                                  planSha256=hashlib.sha256((path/'plan.json').read_bytes()).hexdigest())
    require(set(labels) <= seen, 'unused_labels')
    endpoints = defaultdict(int)
    for session in sessions.values():
        pair = session['annotatedEndpoints']
        if pair:
            endpoints[pair['labelRelation']+'_'+pair['geometry']] += 1
    result = dict(schema='motionbrain.table_perception_replay.v1', controlEligible=False,
                  trainingEligible=False, pairs=total, sessions=sessions, annotationMetrics=metrics(errors),
                  annotatedEndpointCounts=dict(endpoints))
    if compare_actions:
        result.update(comparisonGroups=groups, schema='motionbrain.table_decision_replay.v1')
    # 중단된 디렉터리는 최종 요약이 없으므로 검증 완료 자료로 사용하지 않는다.
    temporary = output/'summary.partial'
    temporary.write_text(_encode(result)+'\n')
    temporary.rename(output/'summary.json')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('cohort', 'journal', 'output'):
        parser.add_argument('--'+name, type=Path, required=True)
    parser.add_argument('--near-labels', type=Path)
    parser.add_argument('--side-labels', type=Path)
    parser.add_argument('--rrd', action='store_true')
    parser.add_argument('--compare-actions', action='store_true', help='사전 닫기·추가 접근·보류와 사후 관측을 분리')
    result = run(**vars(parser.parse_args()))
    print(_encode(dict(pairs=result['pairs'], sessions=len(result['sessions']), controlEligible=False)))


if __name__ == '__main__':
    main()
