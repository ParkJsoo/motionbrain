"""고정된 두 축 정책에 명령별 M3 모의 응답과 저장 영상 판정을 짝지어 적용한다."""

from dataclasses import dataclass
import hashlib
import json
from pathlib import Path

import numpy as np

from .m3_motion import classify


GATES = ('shadow', 'wrist', 'radius', 'tip')
RESPONSES = ('unconfirmed', 'small', 'normal')
VERDICTS = ('move', 'flag', 'hold')
# parallel_arm.ACTIONS에서 M3 명령이 차지하는 열
COMMANDS = {('down', 350): 4, ('up', 350): 5, ('down', 450): 6, ('up', 450): 7}


def batch_count(rounds, replay):
    # 판정 방식마다 일반 목표와 소폭 상승을 유도하는 두 조건을 같은 순서로 반복한다.
    return rounds if replay is None else len(GATES) * (rounds + 2)


@dataclass(frozen=True)
class Replay:
    fingerprint: str
    groups: dict
    responses: np.ndarray
    decisions: np.ndarray

    @classmethod
    def load(cls, path):
        raw = Path(path).read_bytes()
        rows = json.loads(raw)
        if not isinstance(rows, list):
            raise ValueError('expected M3 measurement array')
        groups = {key: [] for key in COMMANDS.values()}
        responses, decisions = [], []
        for index, row in enumerate(rows):
            if not (isinstance(row, dict) and row.get('percent') == 60
                    and row.get('direction') in ('up', 'down')
                    and type(row.get('duration_ms')) is int and row['duration_ms'] in (350, 450)
                    and row.get('response') in RESPONSES and isinstance(row.get('motion'), dict)):
                raise ValueError(f'invalid M3 sample {index}')
            try:
                v = classify(row['direction'], **row['motion'])
            except TypeError as exc:
                raise ValueError(f'invalid M3 measurements at sample {index}') from exc
            groups[COMMANDS[row['direction'], row['duration_ms']]].append(index)
            responses.append(RESPONSES.index(row['response']))
            decisions.append([0, *(VERDICTS.index(x) for x in (v.wrist, v.radius, v.tip))])
        if not all(groups.values()):
            raise ValueError('each 60% M3 action requires at least one sample')
        return cls(hashlib.sha256(raw).hexdigest(),
                   {a: np.array(indices) for a, indices in groups.items()},
                   np.array(responses), np.array(decisions))

    def sample(self, action, draw):
        # 팔·결정 시점별 난수를 고정해 조기 종료된 팔이 다른 팔의 추출에 영향을 주지 않는다.
        ids = np.full(len(action), -1)
        for aid, pool in self.groups.items():
            use = action == aid
            ids[use] = pool[(draw[use] * len(pool)).astype(int)]
        return ids, np.where(ids >= 0, self.responses[ids], -1)

    def verdict(self, ids, gate):
        return np.where(ids >= 0, self.decisions[ids, gate], 0)


def summarize(history, columns, results, rounds):
    """같은 시작점끼리 직전 판정 방식과 비교한다. 후속 구동은 팔별 회차 수다."""
    col = columns.index
    active = history[:, :, col('active')] == 1
    data = history[active]
    batch, lane, step = (data[:, col(k)].astype(int) for k in ('episode', 'lane', 'step'))
    kind, verdict = (data[:, col(k)] for k in ('kind', 'verdict'))
    first = np.full(results.shape, np.inf)
    last = np.full(results.shape, -1)
    np.minimum.at(first, (batch, lane), np.where(kind == 0, step, np.inf))
    np.maximum.at(last, (batch, lane), np.where(data[:, col('action')] != 0, step, -1))
    counts = {}
    for name, mask in [('small', kind == 1), ('small_stop', (kind == 1) & (verdict != 0)),
                       ('flag', verdict == 1), ('hold', verdict == 2)]:
        counts[name] = np.bincount(batch[mask], minlength=len(results))
    report = {}
    for key, start, end in [('ordinary', 0, rounds), ('up25', rounds, rounds + 1),
                            ('up100', rounds + 1, rounds + 2)]:
        group = report[key] = {}
        for i, gate in enumerate(GATES):
            offset = i * (rounds + 2)
            ix = slice(offset + start, offset + end)
            wins = results[ix] == 1
            metrics = dict(episodes=int(wins.size), success=int(wins.sum()),
                           unconfirmed=int(np.isfinite(first[ix]).sum()),
                           later=int((last[ix] > first[ix]).sum()),
                           **{name: int(count[ix].sum()) for name, count in counts.items()})
            if i:
                metrics.update(gain=int((wins & ~previous).sum()), lost=int((previous & ~wins).sum()))
            group[gate] = metrics
            previous = wins
    return report
