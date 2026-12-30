"""Build an independent ROS 2 / Gazebo contact check for the first sorting fixture."""
from copy import deepcopy
import json
import os
from math import pi
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET

from learning.gazebo_contact import OBJECT, ROBOT, add_contact_model
from learning.robot_visualization import generate_models
from .evaluate_sorting import cases
from .gazebo_result import check
from .sorting import trajectory
from .sorting_world import ARMS, HIGH, JOINTS, PICK, RADIUS, SIZE, TOP, URDF, model_xml, pose, xyz


def geometry(link, name, size, rgba, static):
    for kind in (("visual", "collision") if static else ("visual",)):
        item = ET.SubElement(link, kind, name=name)
        shape = ET.SubElement(ET.SubElement(item, "geometry"), "box")
        ET.SubElement(shape, "size").text = xyz(*size)
        if kind == "visual":
            ET.SubElement(ET.SubElement(item, "material"), "diffuse").text = rgba


def build(folder):
    case = next(cases())
    generate_models(URDF, folder)
    tree = ET.parse(folder / "world.sdf")
    world = tree.find("world")
    world.set("name", "sorting")
    physics = ET.SubElement(world, "physics", name="sorting_step", type="ignored")
    ET.SubElement(physics, "max_step_size").text = ".002"
    ET.SubElement(physics, "real_time_factor").text = ".8"
    for geom in ET.fromstring(model_xml()).findall("worldbody/geom[@type='box']"):
        name = geom.get("name")
        prop = ET.SubElement(world, "model", name=name)
        ET.SubElement(prop, "static").text = "true"
        ET.SubElement(prop, "pose").text = geom.get("pos")+" 0 0 0"
        geometry(ET.SubElement(prop, "link", name=name), name,
                 [2*float(v) for v in geom.get("size").split()], geom.get("rgba"), True)
    part = ET.SubElement(world, "model", name=OBJECT)
    ET.SubElement(part, "pose").text = xyz(*case["offset"], TOP+SIZE[2]/2, 0, 0, 0)
    geometry(ET.SubElement(part, "link", name="object"), "pink", SIZE, ".95 .05 .44 1", False)
    tree, manifest = add_contact_model(tree, friction=.9)
    world = tree.find("world")
    base = world.find(f"model[@name='{ROBOT}']")
    world.remove(base)
    initial = {}
    for index, arm in enumerate(ARMS):
        sign = 1 - 2*index
        robot = deepcopy(base)
        robot.set("name", arm)
        robot.find("self_collide").text = "false"
        ET.SubElement(robot, "pose").text = xyz(0, -sign*RADIUS, 0, 0, 0, sign*pi/2)
        q = pose(arm, 0, PICK if index == 0 else HIGH)
        if index:
            q[0] = 1.45
        initial[arm] = q.tolist()
        for sensor in robot.findall("link/sensor/topic"):
            sensor.text = "/factory/"+arm+sensor.text
        for plugin in robot.findall("plugin"):
            joint = plugin.findtext("joint_name")
            topic = "/factory/"+arm+"/"+(joint or "joint_states")
            if joint:
                plugin.find("initial_position").text = str(q[JOINTS.index(joint)])
                ET.SubElement(plugin, "topic").text = topic
            else:
                plugin.find("topic").text = topic
        init = ET.SubElement(robot, "plugin", filename="gz-sim-python-system-loader-system",
                             name="gz::sim::systems::PythonSystemLoader")
        ET.SubElement(init, "module_name").text = "tools.arm_cell.sorting_initial"
        ET.SubElement(init, "arm").text = arm
        world.append(robot)
    tree.write(folder / "world.sdf")
    # Mechanical cross-check only. No policy decisions or MuJoCo observations are replayed.
    stages = [(name, end.tolist(), ramp*2, dwell*2)
              for name, end, ramp, dwell in trajectory(ARMS[0], case["destination"])]
    (folder / "plan.json").write_text(json.dumps(dict(case=case, initial=initial, stages=stages,
        poseTopic=manifest["objectPoseTopic"], baseline=TOP, size=SIZE)))


def main():
    root = Path(__file__).resolve().parents[2]
    parent = root / ".local/arm-cell"
    parent.mkdir(parents=True, exist_ok=True)
    folder = Path(tempfile.mkdtemp(dir=parent, prefix="pick-"))
    print(folder, flush=True)
    build(folder)
    image = subprocess.check_output(["docker", "image", "inspect", "--format", "{{.Id}}",
                                     "motionbrain-visual-tools:jazzy"], text=True).strip()
    (folder / "image.id").write_text(image)
    process = subprocess.run(["docker", "run", "--rm", "--init", "--pull", "never", "--network", "none",
                    "--read-only", "--tmpfs", "/tmp:rw,exec", "--cap-drop", "ALL",
                    "--security-opt", "no-new-privileges", "--user", f"{os.getuid()}:{os.getgid()}",
                    "-e", "HOME=/tmp", "-e", "GZ_IP=127.0.0.1",
                    "-e", "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST", "-e", "PYTHONPATH=/work",
                    "--mount", f"type=bind,src={folder},dst=/output",
                    "--mount", f"type=bind,src={root}/tools/arm_cell,dst=/work/tools/arm_cell,readonly",
                    "--mount", f"type=bind,src={root}/learning/robot_visualization.py,dst=/work/learning/robot_visualization.py,readonly",
                    "--mount", f"type=bind,src={root}/learning/gazebo_contact.py,dst=/work/learning/gazebo_contact.py,readonly",
                    "--entrypoint", "bash", image, "-ec",
                    "source /opt/ros/jazzy/setup.bash; exec timeout -k 8 60 python3 -Bu /work/tools/arm_cell/contact_probe.py"],
                   check=False)
    try:
        result = check(folder, clean=process.returncode == 0)
    except (OSError, KeyError, TypeError, ValueError):
        result = dict(outcome="not_verified", reason="missing_or_invalid_record")
    result["exitCode"] = process.returncode
    (folder / "result.json").write_text(json.dumps(result, allow_nan=False))
    print(result)
    if result["outcome"] != "placed_west":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
