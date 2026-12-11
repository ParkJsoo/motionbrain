#!/usr/bin/env python3
"""기존 정책 SDF에 가정 기반 충돌체·접촉 센서를 추가한다. 실물 접근 없음."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from learning.gazebo_contact import add_contact_model


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--object-mass', type=float, default=.02)
    parser.add_argument('--friction', type=float, default=.6)
    args = parser.parse_args()
    if not args.output.resolve().is_relative_to(ROOT / '.local'):
        parser.error('산출물은 .local 아래에 저장해야 합니다')
    if args.output.exists():
        raise FileExistsError(args.output)
    raw = args.source.read_bytes()
    tree, manifest = add_contact_model(ET.ElementTree(ET.fromstring(raw)), object_mass=args.object_mass, friction=args.friction)
    args.output.mkdir(parents=True)
    path = args.output/'world.sdf'
    ET.indent(tree)
    tree.write(path, encoding='unicode')
    manifest.update(sourceSha256=hashlib.sha256(raw).hexdigest(), worldSha256=hashlib.sha256(path.read_bytes()).hexdigest())
    (args.output/'contact-model.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps(dict(world=str(path), robotCollisions=manifest['robotCollisions'], calibrationStatus=manifest['calibrationStatus'])))


if __name__ == '__main__':
    main()
