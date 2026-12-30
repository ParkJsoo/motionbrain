"""Two stationary arms and a free prism. Simulation coordinates use SI units."""
from copy import deepcopy
from math import atan2, acos, cos, sin, pi, sqrt
from pathlib import Path
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from learning.gazebo_contact import COLLISION_VISUALS, JAW_LINKS
from learning.robot_visualization import generate_models
from .cycle import ARMS, JOINTS

URDF = Path(__file__).resolve().parents[2] / "ros2_ws/src/motionbrain_description/urdf/motionbrain.urdf"
TOP, RADIUS, BIN, HALF = .025, .25, .12, .045
SIZE = (.020, .020, .064)
PICK, HIGH, OPEN, CLOSE = .068, .123, .36, .01
DT = .002
SIDES = {"west": -1, "east": 1}


def xyz(*values):
    return " ".join(map(str, values))


def pose(arm, x, height, grip=OPEN):
    """Horizontal gripper, elbow-up branch of the nominal URDF kinematics."""
    d = sqrt(RADIUS**2 + x**2) - .095
    z = height - .07
    elbow = -acos((d*d + z*z - .09**2 - .11**2) / (2*.09*.11))
    shoulder = atan2(z, d) - atan2(.11*sin(elbow), .09 + .11*cos(elbow))
    yaw = atan2(-x if arm == ARMS[0] else x, RADIUS)
    return np.array([yaw, shoulder, elbow, -shoulder-elbow, grip])


def box(parent, name, center, half, color, **attrs):
    return ET.SubElement(parent, "geom", name=name, type="box", pos=xyz(*center),
                         size=xyz(*half), rgba=color, **attrs)


def model_xml():
    with TemporaryDirectory() as path:
        generate_models(URDF, path)
        root = ET.parse(Path(path) / "model.xml").getroot()
    root.find("option").attrib.update(cone="elliptic", impratio="10", integrator="implicitfast")
    root.find("visual/global").attrib.update(offwidth="1920", offheight="1080")
    ET.SubElement(root.find("visual"), "map", znear=".004")
    world = root.find("worldbody")
    template = world.find("body")
    world.remove(template)
    motors, constraints = root.find("actuator"), root.find("equality")
    controls, couplings = list(motors), list(constraints)
    motors.clear()
    constraints.clear()
    for i, arm in enumerate(ARMS):
        sign = 1 - 2*i
        robot = deepcopy(template)
        robot.attrib.update(pos=xyz(0, -sign*RADIUS, 0), euler=xyz(0, 0, sign*pi/2))
        # Reuse the Gazebo link selection. Ignore contacts within the same approximate arm.
        for link, indices in COLLISION_VISUALS.items():
            body = robot if link == "base_link" else robot.find(f".//body[@name='{link}']")
            for n in indices:
                geom = body.find(f"geom[@name='{link}_visual_{n}']")
                geom.attrib.update(contype=str(2 << i), conaffinity=str(1 | (4 >> i)))
                if link in JAW_LINKS.values():
                    geom.attrib.update(friction="1.2 .002 .0001", solref=".005 1", condim="4")
        ET.SubElement(robot.find(".//body[@name='gripper_link']"), "camera", name="near",
                      pos=".05 0 .09", xyaxes="0 -1 0 1 0 0", fovy="55")
        for node in robot.iter():
            if "name" in node.attrib:
                node.set("name", arm + "/" + node.get("name"))
        world.append(robot)
        for parent, items in ((motors, controls), (constraints, couplings)):
            for node in deepcopy(items):
                for key in ("name", "joint", "joint1", "joint2"):
                    if key in node.attrib:
                        node.set(key, arm + "/" + node.get(key))
                if parent is motors and node.get("name").endswith("/gripper_joint"):
                    node.attrib.update(kp="3", kv=".12", forcerange="-.3 .3")
                parent.append(node)
    ET.SubElement(world, "camera", name="side", pos=".67 0 .10", xyaxes="0 1 0 0 0 1", fovy="35")
    ET.SubElement(world, "camera", name="cell", pos=".56 -.55 .55",
                  xyaxes=".7 .71 0 -.39 .39 .84", fovy="47")
    box(world, "supply", (0, 0, TOP/2), (.042, .042, TOP/2), ".27 .42 .47 1")
    for name, sign in SIDES.items():
        x = BIN*sign
        color = ".12 .5 .72 1" if sign == -1 else ".12 .63 .43 1"
        box(world, name, (x, 0, TOP/2), (HALF, HALF, TOP/2), color)
        for axis in (0, 1):
            for side in (-1, 1):
                center, half = [x, 0, TOP+.009], [HALF+.002, HALF+.002, .009]
                center[axis] += side*(HALF+.001)
                half[axis] = .001
                box(world, f"{name}_wall_{axis}_{side}", center, half, color)
    obj = ET.SubElement(world, "body", name="part", pos=xyz(0, 0, TOP+SIZE[2]/2))
    ET.SubElement(obj, "freejoint", name="free")
    box(obj, "part", (0, 0, 0), np.array(SIZE)/2, ".95 .05 .44 1", mass=".02",
        solref=".005 1", friction=".9 .002 .0001", condim="4")
    return ET.tostring(root, encoding="unicode")


def reset(model, arm, offset):
    data = mj.MjData(model)
    for name in ARMS:
        q = pose(name, 0, PICK if name == arm else HIGH)
        if name != arm:
            q[0] = 1.45
        for joint, value in zip(JOINTS, q):
            data.joint(name+"/"+joint).qpos[0] = value
            data.actuator(name+"/"+joint).ctrl[0] = value
        data.joint(name+"/gripper_opposing_joint").qpos[0] = -q[-1]
    data.joint("free").qpos[:2] = offset
    mj.mj_forward(model, data)
    return data
