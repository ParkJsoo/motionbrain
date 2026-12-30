"""Initialize both jaw hinges before the first Gazebo physics step."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET

from gz.sim8 import Joint, Model

from .cycle import JOINTS


class Initial:
    def configure(self, entity, sdf, ecm, _events):
        arm = ET.fromstring(sdf.to_string("")).findtext("arm")
        q = json.loads(Path("/output/plan.json").read_text())["initial"][arm]
        model = Model(entity)
        for name, value in zip((*JOINTS, "gripper_opposing_joint"), [*q, -q[-1]], strict=True):
            joint = Joint(model.joint_by_name(ecm, name))
            if not joint.valid(ecm):
                raise ValueError("missing_joint")
            joint.reset_position(ecm, [value])


def get_system():
    return Initial()
