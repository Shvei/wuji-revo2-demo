"""Load the bundled kinematic display model and validate its six measured joints."""
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from revo2_command_model.revo2_joints import joint_names_for_side


def load_description(side):
    if side not in ('left', 'right'):
        raise ValueError('side must be left or right')
    share = Path(get_package_share_directory('revo2_feedback_rviz'))
    robot = ET.parse(share/'urdf'/f'revo2_{side}.urdf').getroot()
    active = {j.get('name') for j in robot.findall('joint')
              if j.get('type') != 'fixed' and j.find('mimic') is None}
    if active != set(joint_names_for_side(side)):
        raise ValueError('URDF must have the six named measured Revo2 joints')
    for mesh in robot.iter('mesh'):
        prefix = 'package://revo2_feedback_rviz/'
        filename = mesh.get('filename')
        if not filename.startswith(prefix) or not (share/filename.removeprefix(prefix)).is_file():
            raise ValueError('Missing bundled Revo2 mesh: ' + filename)
    return ET.tostring(robot, encoding='unicode')
