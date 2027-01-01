"""고정된 가상 재관측 결과를 URDF 충돌체와 자유 기둥으로 재검사한다."""
import argparse
from collections import Counter
import hashlib
from io import BytesIO
import json
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from learning.gazebo_contact import COLLISION_VISUALS, JAW_LINKS
from learning.parallel_arm import ORIGIN
from learning.pick_reach import COUNT, STEPS, Scene
from learning.robot_visualization import generate_models
from tools.arm_cell.cycle import JOINTS
from tools.arm_cell.sorting_world import URDF, OPEN, CLOSE, DT

SHIFTS = dict(fixed=0., current=0., half=.5, one=1., one_half=1.5, servo=0., stall=0., prior_model=0.)
JAWS = tuple(JAW_LINKS.values())


def xyz(values):
    return ' '.join(map(str, values))


def model_for(size):
    with tempfile.TemporaryDirectory() as folder:
        generate_models(URDF, folder)
        root = ET.parse(Path(folder)/'model.xml').getroot()
    root.find('option').attrib.update(integrator='implicitfast', cone='elliptic', impratio='10')
    world = root.find('worldbody')
    # 고정 베이스와 바닥은 서로 닿는 것이 정상이다.
    world.find("geom[@name='floor']").attrib.update(contype='1', conaffinity='4')
    for link, indices in COLLISION_VISUALS.items():
        for i in indices:
            geom = world.find(f".//geom[@name='{link}_visual_{i}']")
            geom.attrib.update(contype='2', conaffinity='4' if link == 'base_link' else '5')
            if link in JAWS:
                geom.attrib.update(friction='1.2 .002 .0001', solref='.005 1', condim='4')
    root.find("actuator/position[@joint='gripper_joint']").attrib.update(
        kp='3', kv='.12', forcerange='-.3 .3')
    part = ET.SubElement(world, 'body', name='part')
    ET.SubElement(part, 'freejoint', name='free')
    ET.SubElement(part, 'geom', name='part', type='box', size=xyz(np.array(size)/2), mass='.02',
                  contype='4', conaffinity='3', solref='.005 1', friction='.9 .002 .0001', condim='4')
    model = mj.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))
    if (model.opt.timestep != DT or model.nq != 13 or model.nu != 5
            or tuple(model.joint(i).name for i in range(7)) != (*JOINTS, 'gripper_opposing_joint', 'free')
            or tuple(model.actuator(i).name for i in range(5)) != JOINTS):
        raise ValueError('unexpected_contact_model')
    return model


def anchor(scene):
    """가상 팔의 초기 피치와 기둥 크기 가설. 절대 M3 또는 실물 거리 측정값이 아니다."""
    points = np.asarray(scene.chain)
    dx, dy = np.diff(points, axis=0).T
    pitch = np.arctan2(-dy, -dx)
    pitch[0] = np.deg2rad(90+scene.shoulder-ORIGIN[0])
    angles = np.r_[0., pitch[0], np.diff(pitch)]
    x, y, w, h = scene.box
    scale = (y+h-points[0, 1])/.07
    if not 1000 <= scale <= 10000 or not .005 <= w/scale <= .05 or not .02 <= h/scale <= .12:
        raise ValueError('unsupported_object_scale')
    return angles, np.array([w,w,h])/scale, (points[-1,0]-x-w/2)/scale


def classify_contacts(model, data, *, closing=False):
    jaws = set()
    force = np.empty(6)
    for i, contact in enumerate(data.contact):
        bodies = {model.body(model.geom_bodyid[g]).name for g in contact.geom}
        if bodies == {'world', 'part'}:
            continue
        if 'world' in bodies:
            return 'table', jaws
        if 'part' in bodies:
            link, = bodies - {'part'}
            if link not in JAWS:
                return 'body', jaws
            if not closing:
                return 'early_jaw', jaws
            mj.mj_contactForce(model, data, i, force)
            if force[0] > 0:
                jaws.add(link)
    return None, jaws


def closure(model, data):
    """열린 자세에서 정지한 뒤 모의 동역학으로 닫는다. 들어 올리기는 판정하지 않는다."""
    data.ctrl[:4] = data.qpos[:4]
    bilateral = 0
    touched = set()
    for tick in range(1, 2001):
        data.ctrl[4] = OPEN+(CLOSE-OPEN)*min(tick/250, 1.)
        mj.mj_step(model, data)
        if (not np.isfinite(data.qpos).all() or data.warning.number.any()
                or abs(data.time-tick*DT) > 1e-7):
            raise ValueError('invalid_contact_step')
        if (np.any(data.qpos[:6] < model.jnt_range[:6,0])
                or np.any(data.qpos[:6] > model.jnt_range[:6,1])
                or abs(sum(data.qpos[4:6])) > .012):
            return 'joint_limit'
        reason, jaws = classify_contacts(model, data, closing=True)
        if reason:
            return reason
        if data.body('part').xmat[8] < np.cos(np.deg2rad(10)):
            return 'tilt'
        touched.update(jaws)
        bilateral = bilateral+1 if len(jaws) == 2 else 0
    if bilateral >= 50:
        return 'bilateral'
    return 'transient' if len(touched) == 2 else 'single' if touched else 'miss'


def inspect(model, angles, center, path, passed):
    """각 축 0.5° 이내 간격으로 보간한다. 접근 중 물체에 닿으면 닫지 않는다."""
    data = mj.MjData(model)
    data.joint('free').qpos[:3] = center
    data.qpos[4:6] = [OPEN, -OPEN]
    q = angles+np.deg2rad(path)
    before = q[0]
    for idx, end in enumerate(q):
        largest = np.max(np.abs(end-before))
        if idx and largest < 1e-12:
            continue
        steps = max(1, int(np.ceil(largest/np.deg2rad(.5))))
        for i in range(1, steps+1):
            state = before+(end-before)*(i/steps)
            if np.any(state < model.jnt_range[:4,0]) or np.any(state > model.jnt_range[:4,1]):
                return 'approach_limit'
            data.qpos[:4] = state
            mj.mj_forward(model, data)
            reason, _ = classify_contacts(model, data)
            if reason:
                return 'approach_'+reason
        before = end
    return 'close_'+closure(model, data) if passed else 'optical_hold'


def evaluate(scene, paths, passed, names, *, lateral=0., radial=0.):
    if (len(set(names)) != len(names) or not set(names) <= SHIFTS.keys()
            or paths.shape != (len(names), STEPS+1, COUNT, 4)
            or passed.shape != (len(names), COUNT) or passed.dtype != np.bool_
            or not np.isfinite(paths).all() or np.any(paths[:,0] != 0)):
        raise ValueError('invalid_contact_paths')
    angles, size, offset = anchor(scene)
    model = model_for(size)
    initial = mj.MjData(model)
    initial.qpos[:6] = [*angles, OPEN, -OPEN]
    mj.mj_forward(model, initial)
    reference = initial.body('tool0').xpos.copy()
    results = {}
    for name, batch, mask in zip(names, paths, passed):
        center = [reference[0]+offset+(radial-SHIFTS[name])*size[0], lateral*size[1], size[2]/2]
        outcomes = [inspect(model, angles, center, lane, ok) for lane, ok in zip(batch.swapaxes(0,1),mask)]
        results[str(name)] = dict(center=center, optical=int(mask.sum()), counts=dict(Counter(outcomes)),
                                  passedCounts=dict(Counter(o for o,ok in zip(outcomes,mask) if ok)))
    return dict(size=size.tolist(), tool=reference.tolist(), cases=results)


def load_batch(scene_path, source, engine):
    raw = scene_path.read_bytes()
    manifest = (source/'result.json').read_bytes()
    report = json.loads(manifest)
    if report['sha256'][0] != hashlib.sha256(raw).hexdigest():
        raise ValueError('contact_scene_mismatch')
    def bound(name):
        data = (source/name).read_bytes()
        if hashlib.sha256(data).hexdigest() != report.get('artifacts', {}).get(name):
            raise ValueError('contact_artifact_mismatch')
        return np.load(BytesIO(data), allow_pickle=False)
    with (bound(f'{engine}.npz') as sim, bound('actions.npz') as action,
          bound(f'{engine}-passed.npz') as masks):
        paths, passed, names = sim['paths'], masks['passed'], sim['cases']
        targets = action['targets']
        if (not np.array_equal(names, masks['cases']) or not np.array_equal(names, action['cases'])
                or set(names) != set(report[engine]) or paths.shape != targets.shape
                or not np.isfinite(targets).all() or np.max(np.abs(paths-targets)) > .02
                or [report[engine][name]['preclose'] for name in names] != passed.sum(1).tolist()):
            raise ValueError('contact_batch_mismatch')
    return Scene(**json.loads(raw)), paths, passed, names, hashlib.sha256(manifest).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene', type=Path, required=True)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--engine', choices=('mujoco', 'gazebo'), default='mujoco')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    scene, paths, passed, names, digest = load_batch(args.scene, args.source, args.engine)
    report = dict(controlEligible=False, trainingEligible=False, replayEngine=args.engine,
                  contactEngine='mujoco', sourceSha256=digest,
                  nominal=evaluate(scene, paths, passed, names))
    # 상대 위치 보정 오차에 대한 민감도만 본다. 영상 통과 여부는 변경하지 않는다.
    indices = [list(names).index(name) for name in ('current','one','one_half')]
    for tag, lateral, radial in [('left', -.2, 0), ('right', .2, 0), ('nearer', 0, -.25), ('farther', 0, .25)]:
        report[tag] = evaluate(scene, paths[indices], passed[indices], names[indices],
                               lateral=lateral, radial=radial)
    with args.output.open('x') as output:
        json.dump(report, output, indent=2, allow_nan=False)


if __name__ == '__main__':
    main()
