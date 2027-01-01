"""격리된 Gazebo Harmonic 서버와 100대 동시 학습용 시스템 플러그인."""

import json
import math
import os
from pathlib import Path
import subprocess
import tempfile
from xml.etree import ElementTree as ET

from learning.parallel_arm import (COUNT, DIRECTIONS, HORIZON, JOINTS, OFFSETS,
                                   experiment, read_policy, validate)
from learning.arm_windows import Windows
from learning.m3_replay import Replay, batch_count

TICKS = 4
DT = .1


def world_xml(model=None):
    """사용자 월드에서는 각 팔의 관절과 링크만 가져온다. 화면과 접촉은 생략한다."""
    root = ET.fromstring(f"""
    <sdf version="1.11"><world name="parallel">
      <gravity>0 0 0</gravity>
      <physics name="offline" type="ignored">
        <max_step_size>{DT}</max_step_size><real_time_factor>0</real_time_factor>
      </physics>
      <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics">
        <engine filename="gz-physics-bullet-featherstone-plugin"
                name="gz::physics::bullet_featherstone::Plugin"/>
      </plugin>
      <plugin filename="gz-sim-python-system-loader-system"
              name="gz::sim::systems::PythonSystemLoader">
        <module_name>gazebo_parallel_arm</module_name>
      </plugin>
    </world></sdf>""")
    world = root.find('world')
    source = ET.parse(model) if model else None
    for i in range(COUNT):
        name = f'arm_{i}'
        arm = ET.SubElement(world, 'model', name=name)
        ET.SubElement(arm, 'pose').text = f'{i % 10} {i // 10} 0 0 0 0'
        if source is not None:
            original = source.find(f"./world/model[@name='{name}']")
            if original is None:
                raise ValueError(f'missing {name}')
            for link in original.findall('link'):
                child = ET.SubElement(arm, 'link', name=link.attrib['name'])
                child.extend(e for e in link if e.tag in ('pose', 'inertial'))
            arm.extend(original.findall('joint'))
            if arm.findall('.//plugin') or arm.findall('.//include'):
                raise ValueError('embedded plugins and includes are unsupported')
            continue
        arm.extend(ET.fromstring("""
          <base><link name="Model"/>
          <joint name="fixed" type="fixed"><parent>world</parent><child>Model</child>
          </joint></base>"""))
        for joint, offset, axis in zip(JOINTS, OFFSETS, DIRECTIONS):
            parent, child = joint.split('_')
            arm.extend(ET.fromstring(f"""
              <pair><link name="{child}">
                <pose relative_to="{parent}">{offset} 0 0 0</pose>
                <inertial><mass>0.1</mass><inertia>
                  <ixx>.0003</ixx><iyy>.0003</iyy><izz>.0003</izz>
                  <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
                </inertia></inertial>
              </link>
              <joint name="{joint}" type="revolute">
                <parent>{parent}</parent><child>{child}</child>
                <axis><xyz>{axis}</xyz></axis>
              </joint></pair>"""))
    return ET.tostring(root, encoding='utf-8')


def run_gazebo(model, *, mode, output, rounds, seed, policy=None, stress=None, stress_seed=0,
               windows=None, observer=None, timing=None, motion_replay=None):
    validate(mode, rounds, seed, policy, stress, stress_seed, windows, observer, timing, motion_replay)
    output = Path(output).resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent) as directory:
        temp = Path(directory)
        inputs = temp / 'inputs'
        inputs.mkdir()
        results = temp / 'results'
        results.mkdir()
        (inputs / 'arms.sdf').write_bytes(world_xml(model))
        config = dict(mode=mode, rounds=rounds, seed=seed, stress=stress, stress_seed=stress_seed)
        contract = None
        if windows is not None:
            (inputs / 'windows.json').write_bytes(Path(windows).read_bytes())
            bank = Windows.load(inputs / 'windows.json', mode == 'train', timed=bool(timing))
            if observer == 'filtered':
                contract = bank.contract()
            config.update(windows='/inputs/windows.json', observer=observer, timing=timing)
        if policy is not None:
            (inputs / 'policy.json').write_bytes(Path(policy).read_bytes())
            read_policy(inputs / 'policy.json', contract)
            config['policy'] = '/inputs/policy.json'
        if motion_replay is not None:
            (inputs / 'motion.json').write_bytes(Path(motion_replay).read_bytes())
            Replay.load(inputs / 'motion.json')
            config['motion_replay'] = '/inputs/motion.json'
        (inputs / 'config.json').write_text(json.dumps(config))
        output.mkdir(exist_ok=False)
        batches = batch_count(rounds, motion_replay)
        ticks = batches * HORIZON * TICKS + 2
        _server(inputs, results, ticks, 60 + batches * 5)
        run = results / 'run'
        metrics = json.loads((run / 'result.json').read_bytes())
        for name in ['episodes.npz'] + (['policy.json'] if mode == 'train' else []) + ['result.json']:
            (run / name).rename(output / name)
        return metrics


def _server(inputs, results, ticks, timeout):
    subprocess.run([
        'docker', 'run', '--rm', '--init', '--network', 'none', '--pull', 'never',
        '--cap-drop', 'ALL', '--security-opt', 'no-new-privileges',
        '--user', f'{os.getuid()}:{os.getgid()}', '-e', 'HOME=/tmp',
        '-e', 'GZ_IP=127.0.0.1', '-e', 'PYTHONDONTWRITEBYTECODE=1',
        '-v', f'{inputs}:/inputs:ro', '-v', f'{results}:/results',
        '-v', f'{Path(__file__).resolve().parent}:/code/learning:ro',
        '--entrypoint', '/bin/bash', 'motionbrain-visual-tools:jazzy', '-ec',
        'source /opt/ros/jazzy/setup.bash; '
        'export PYTHONPATH=/code:/code/learning:$PYTHONPATH; '
        f'timeout {timeout} gz sim -s -r -v 2 --iterations {ticks} /inputs/arms.sdf'
    ], check=True)


def replay_batches(directory, deltas):
    """여러 배치의 순차 관절 변화를 엔진에서 재생한다. 각 배치는 상대 영점에서 시작한다."""
    with tempfile.TemporaryDirectory(dir=Path(directory).resolve()) as temp:
        inputs, results = Path(temp)/'inputs', Path(temp)/'results'
        inputs.mkdir()
        results.mkdir()
        (inputs/'arms.sdf').write_bytes(world_xml())
        (inputs/'config.json').write_text(json.dumps(dict(deltas=deltas.tolist()), allow_nan=False))
        _server(inputs, results, deltas.shape[0] * deltas.shape[1] * TICKS + 2, 120)
        return json.loads((results/'measured.json').read_bytes())


def _replay(deltas):
    import numpy as np
    batches = []
    for batch in deltas:
        current = np.zeros((COUNT, len(JOINTS)))
        frames = []
        for step in batch:
            delta = np.asarray(step)
            axis = np.argmax(np.abs(delta), axis=1)
            current = yield current, axis, delta[np.arange(COUNT), axis]
            frames.append(current)
        batches.append(frames)
    return batches


def _record(deltas):
    batches = yield from _replay(deltas)
    Path('/results/measured.json').write_text(json.dumps(batches, allow_nan=False))


class ParallelArms:
    def configure(self, entity, sdf, ecm, manager):
        from gz.sim8 import World
        self.world = World(entity)
        self.arms = []
        self.tick = 0
        config = json.loads(Path('/inputs/config.json').read_bytes())
        self.loop = (_record(config['deltas']) if 'deltas' in config else
                     experiment(engine='gazebo', output='/results/run', **config))
        self.request = next(self.loop)

    def setup(self, ecm):
        from gz.sim8 import Joint, Model
        for i in range(COUNT):
            model = Model(self.world.model_by_name(ecm, f'arm_{i}'))
            joints = [Joint(model.joint_by_name(ecm, name)) for name in JOINTS]
            for joint in joints:
                if not joint.valid(ecm):
                    raise ValueError(f'invalid arm {i}')
                joint.enable_position_check(ecm)
            self.arms.append(joints)

    def pre_update(self, info, ecm):
        if info.paused or self.request is None:
            return
        if not self.arms:
            self.setup(ecm)
        angles, axes, change = self.request
        for i, joints in enumerate(self.arms):
            if self.tick == 0:
                for joint, angle in zip(joints, angles[i]):
                    joint.reset_position(ecm, [math.radians(angle)])
                    joint.set_velocity(ecm, [0.])
            elif self.tick >= 2:
                rate = math.radians(change[i]) / DT if self.tick == 2 else 0.
                joints[axes[i]].set_velocity(ecm, [rate])

    def post_update(self, info, ecm):
        if info.paused or self.request is None:
            return
        self.tick = (self.tick + 1) % TICKS
        if self.tick == 0:
            measured = [[math.degrees(j.position(ecm)[0]) for j in joints] for joints in self.arms]
            try:
                self.request = self.loop.send(measured)
            except StopIteration:
                self.request = None


def get_system():
    return ParallelArms()
