#!/usr/bin/env python3
"""Read saved robot-arm panels with a local Ollama model. No live inputs or actions."""
import argparse
import base64
import hashlib
from http.client import HTTPConnection, HTTPException
from io import BytesIO
import json
from pathlib import Path
import re
import sys
import time

from PIL import Image

MODEL = 'qwen2.5vl:3b'
DIGEST = 'fb90415cde1ef08aa669ae74b082d49b158729b6db1ab183c941417d507e71a1'
MODEL_DIGESTS = {
    MODEL: DIGEST,
    'qwen2.5vl:7b': '5ced39dfa4bac325dc183dd1e4febaa1c46b3ea28bce48896c8e69c1e79611cc',
    'gemma3:4b-it-q4_K_M': '68ceab7e468a31c988b44d5a4984a0e21f58c4f7158c6ce29c1804babac38df7',
}
CLUES = {
    'air_held': ('closed', 'gap'),
    'table_supported_jaws_closed': ('closed', 'on_table'),
    'released_standing': ('open', 'on_table'),
}
STATES = tuple(CLUES)
INTRO = 'Inspect the pink block and black gripper in this single camera panel.'
LAYOUT = 'Left: side view. Top right: view from above the jaws. Bottom right: side detail.'
DETAIL_LAYOUT = """Top: view from above. Look at the black tips beside the pink square.
Closed means tips against the pink sides. Open means visible space on both sides.
Bottom: side view. Inspect the bottom of the pink block relative to the white table."""
QUESTION = """Ignore the sample number. Choose one state from visible evidence only:
air_held: jaws hold the block and a clear gap separates its base from the table.
table_supported_jaws_closed: the base appears on the table and jaws are still closed.
released_standing: the block stands on the table and the jaws are visibly open or away.
unknown: views conflict or the gap or jaw state is unclear. Do not infer force.
Report the visible jaws first (closed, open, unclear), then the space beneath
the base (gap, on_table, unclear), then state. Return only the three JSON fields."""
PROMPT = '\n'.join((INTRO, LAYOUT, QUESTION))
DETAIL_PROMPT = '\n'.join((INTRO, DETAIL_LAYOUT, QUESTION))
DETAIL_BOX = (960, 45, 1280, 600)
FORMAT = {
    'type': 'object',
    'properties': {
        'jaws': {'type': 'string', 'enum': ['closed', 'open', 'unclear']},
        'base': {'type': 'string', 'enum': ['gap', 'on_table', 'unclear']},
        'state': {'type': 'string', 'enum': [*STATES, 'unknown']},
    },
    'required': ['jaws', 'base', 'state'],
    'additionalProperties': False,
}
OBSERVATION_FORMAT = {
    'type': 'object',
    'properties': {
        'sides': {'type': 'string', 'enum': ['flush', 'space', 'unclear']},
        'height': {'type': 'string', 'enum': ['above', 'near', 'unclear']},
    },
    'required': ['sides', 'height'],
    'additionalProperties': False,
}
OPTIONS = {'temperature': 0, 'seed': 42, 'num_ctx': 4096, 'num_predict': 160}


def decode_json(data):
    def unique(items):
        result = dict(items)
        if len(result) != len(items):
            raise ValueError('duplicate JSON key')
        return result

    value = json.loads(data, object_pairs_hook=unique)
    if not isinstance(value, dict):
        raise ValueError('expected a JSON object')
    return value


def request(port, path, payload=None, *, timeout=60):
    # No proxies, DNS, redirects, automatic pulls or retries.
    with_body = payload is not None
    conn = HTTPConnection('127.0.0.1', port, timeout=timeout)
    try:
        conn.request('POST' if with_body else 'GET', path,
                     body=json.dumps(payload).encode() if with_body else None,
                     headers={'Content-Type': 'application/json'})
        response = conn.getresponse()
        if response.status != 200:
            raise ValueError(f'{path} returned HTTP {response.status}')
        body = response.read(1024 * 1024 + 1)
        if len(body) > 1024 * 1024:
            raise ValueError('oversized response')
        return decode_json(body)
    finally:
        conn.close()


def pinned_digest(model):
    if model not in MODEL_DIGESTS:
        raise ValueError('unsupported local model')
    return MODEL_DIGESTS[model]


def check_model(port, model=MODEL):
    digest = pinned_digest(model)
    models = request(port, '/api/tags')['models']
    matches = [m['digest'] for m in models if m['name'] == model]
    if matches != [digest]:
        raise ValueError(f'expected local {model} with digest {digest}')


def panel(path):
    if not path.is_file() or path.stat().st_size > 4_000_000:
        raise ValueError('expected a saved PNG up to 4 MB')
    raw = path.read_bytes()
    with Image.open(BytesIO(raw), formats=['PNG']) as im:
        if im.width * im.height > 2_000_000 or im.is_animated:
            raise ValueError('expected one panel up to 2 MP')
        im.load()
    return hashlib.sha256(raw).hexdigest(), raw


def load_cases(dataset):
    key = (dataset / 'source-key.json').read_bytes()
    rows = decode_json(key)['rows']
    if not isinstance(rows, list) or not 1 <= len(rows) <= 32:
        raise ValueError('expected 1 to 32 labeled panels')
    cases = []
    ids, hashes = set(), set()
    for row in rows:
        name, truth = row['id'], row['className']
        if not re.fullmatch('[0-9]{1,4}', name) or name in ids or truth not in STATES:
            raise ValueError('invalid id, duplicate id or invalid label')
        digest, raw = panel(dataset / 'inputs' / (name + '.png'))
        if digest != row['inputSha256'] or digest in hashes:
            raise ValueError('changed or duplicate image')
        cases.append((name, truth, digest, raw))
        ids.add(name)
        hashes.add(digest)
    return hashlib.sha256(key).hexdigest(), cases


def detail_panel(raw):
    with Image.open(BytesIO(raw), formats=['PNG']) as im:
        if im.size != (1280, 690):
            raise ValueError('detail mode requires the 1280x690 robot panel layout')
        out = BytesIO()
        im.crop(DETAIL_BOX).save(out, format='PNG')
        return out.getvalue()


def from_observations(answer):
    # Visible geometry only. A closed grip near resting height cannot
    # distinguish a supported block from a small lift.
    jaws = {'flush': 'closed', 'space': 'open', 'unclear': 'unclear'}[answer['sides']]
    base = {'above': 'gap', 'near': 'on_table', 'unclear': 'unclear'}[answer['height']]
    state = {('closed', 'gap'): 'air_held', ('open', 'on_table'): 'released_standing'}.get(
        (jaws, base), 'unknown')
    return dict(answer, jaws=jaws, base=base, state=state, stateSource='observationRule')


def structured_chat(port, raw, prompt, *, model, schema, **request_options):
    """Run one local query. The caller validates the decoded fields against its schema."""
    pinned_digest(model)
    message = {'role': 'user', 'content': prompt}
    if raw is not None:
        message['images'] = [base64.b64encode(raw).decode('ascii')]
    payload = {'model': model, 'stream': False, 'messages': [message],
               'format': schema, 'options': OPTIONS, 'keep_alive': '30s'}
    start = time.monotonic()
    result = request(port, '/api/chat', payload, **request_options)
    elapsed = round((time.monotonic() - start) * 1000, 2)
    if (result['model'] != model or result['done'] is not True
            or result['done_reason'] != 'stop' or result['message']['role'] != 'assistant'):
        raise ValueError(f"unexpected model or incomplete response (reason={result.get('done_reason')!r}, "
                         f"tokens={result.get('eval_count')}, chars={len(result['message']['content'])})")
    content = result['message']['content']
    return decode_json(content), content, elapsed


def predict(port, raw, prompt=PROMPT, *, model=MODEL, observations=False):
    if raw is None and not observations:
        raise ValueError('image required for state prediction')
    schema = OBSERVATION_FORMAT if observations else FORMAT
    answer, content, elapsed = structured_chat(port, raw, prompt, model=model, schema=schema)
    fields = schema['properties']
    if answer.keys() != fields.keys() or any(answer[k] not in spec['enum'] for k, spec in fields.items()):
        raise ValueError('invalid answer')
    if observations:
        answer = from_observations(answer)
    clues = CLUES.get(answer['state'])
    consistent = None if clues is None else clues == (answer['jaws'], answer['base'])
    return {**answer, 'cluesConsistent': consistent, 'requestMs': elapsed, 'rawContent': content}


def score(rows):
    correct = sum(r['state'] == r['expected'] for r in rows)
    abstained = sum(r['state'] == 'unknown' for r in rows)
    return {'total': len(rows), 'correct': correct, 'abstained': abstained,
            'wrong': len(rows) - correct - abstained,
            'inconsistent': sum(r['cluesConsistent'] is False for r in rows)}


def write_new(path, value):
    with path.open('x', encoding='utf-8') as out:
        json.dump(value, out, ensure_ascii=False, indent=2, allow_nan=False)
        out.write('\n')


def run(port, output, *, dataset=None, image=None, detail=False):
    if (dataset is None) == (image is None):
        raise ValueError('choose one input')
    if not 1 <= port <= 65535:
        raise ValueError('invalid port')
    if dataset is not None:
        key_hash, cases = load_cases(dataset)
    else:
        key_hash, cases = None, [('single', None, *panel(image))]
    prompt = DETAIL_PROMPT if detail else PROMPT
    if detail:
        cases = [(name, truth, sha, detail_panel(raw)) for name, truth, sha, raw in cases]
        if len({raw for _, _, _, raw in cases}) != len(cases):
            raise ValueError('duplicate detail image')
    output.mkdir(parents=True, exist_ok=False)
    check_model(port)
    plan = {'schema': 'motionbrain.local_vlm.v1', 'model': MODEL, 'digest': DIGEST,
            'ollama': request(port, '/api/version')['version'], 'prompt': prompt,
            'cropBox': list(DETAIL_BOX) if detail else None,
            'format': FORMAT, 'options': OPTIONS, 'keySha256': key_hash,
            'inputSha256': {name: sha for name, _, sha, _ in cases},
            'controlEligible': False, 'trainingEligible': False}
    write_new(output / 'plan.json', plan)
    rows = []
    for name, truth, sha, raw in cases:
        try:
            prediction = predict(port, raw, prompt)
        except (OSError, HTTPException, KeyError, TypeError, ValueError) as exc:
            write_new(output / 'failure.json', {'id': name, 'error': type(exc).__name__,
                                                'completed': False, 'previousRows': len(rows)})
            raise
        row = {'id': name, 'inputSha256': sha, 'expected': truth,
               'sentSha256': hashlib.sha256(raw).hexdigest(), **prediction}
        write_new(output / f'{name}.json', row)
        rows.append(row)
    check_model(port)
    result = {'completed': True, 'plan': plan, 'rows': rows,
              'score': score(rows) if dataset is not None else None}
    write_new(output / 'evaluation.json', result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--dataset', type=Path, help='directory with source-key.json and inputs/')
    source.add_argument('--image', type=Path, help='one unlabeled PNG panel')
    parser.add_argument('--detail', action='store_true', help='use the two right panels of a 1280x690 image')
    parser.add_argument('--port', type=int, default=19538, help='Ollama port on 127.0.0.1')
    parser.add_argument('--output', required=True, type=Path, help='new directory for private results')
    args = parser.parse_args()
    try:
        result = run(args.port, args.output, dataset=args.dataset, image=args.image, detail=args.detail)
    except (OSError, HTTPException, KeyError, TypeError, ValueError,
            Image.DecompressionBombError) as exc:
        print(f'Evaluation incomplete: {exc}', file=sys.stderr)
        return 1
    print(json.dumps(result['score'] or result['rows'][0], ensure_ascii=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
