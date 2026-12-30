# Copyright 2026 Wuji Technology
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

"""Wuji 21-DoF model loader from wuji_bringup/launch/glove_view.launch.py."""
from pathlib import Path
import xml.etree.ElementTree as ET

JOINT_NAMES = (
    'thumb_cmc_rot', 'thumb_cmc_flex', 'thumb_cmc_abd', 'thumb_mcp', 'thumb_ip',
    'index_finger_mcp_flex', 'index_finger_mcp_abd', 'index_finger_pip', 'index_finger_dip',
    'middle_finger_mcp_flex', 'middle_finger_mcp_abd', 'middle_finger_pip', 'middle_finger_dip',
    'ring_finger_mcp_flex', 'ring_finger_mcp_abd', 'ring_finger_pip', 'ring_finger_dip',
    'pinky_mcp_flex', 'pinky_mcp_abd', 'pinky_pip', 'pinky_dip',
)


def load_glove_description(path, hand_side):
    """Validate the 21-DoF layout, namespace names, and resolve mesh files for ROS."""
    if hand_side not in ('left', 'right'):
        raise ValueError('hand_side must be left or right')
    path = Path(path).expanduser().resolve(strict=True)
    robot = ET.parse(path).getroot()
    if robot.tag != 'robot':
        raise ValueError('URDF root must be robot')
    model_name = robot.attrib.get('name', '')
    if ((model_name.startswith('left_hand') and hand_side != 'left') or
            (model_name.startswith('right_hand') and hand_side != 'right')):
        raise ValueError('Display URDF handedness does not match hand_side')
    links = {item.attrib['name'] for item in robot.findall('link')}
    children = {item.attrib['link'] for item in robot.findall('joint/child')}
    prefix = 'l_' if hand_side == 'left' else 'r_'
    root_names = links - children
    raw = root_names == {'wrist'}
    if not raw and root_names != {prefix + 'wrist'}:
        raise ValueError('Glove model root must be wrist or the matching side-prefixed wrist')
    expected = set(JOINT_NAMES if raw else (prefix + name for name in JOINT_NAMES))
    movable = [item.attrib['name'] for item in robot.findall('joint')
               if item.attrib.get('type') != 'fixed']
    if len(movable) != 21 or set(movable) != expected:
        raise ValueError('URDF must use the standard Glove 21-DoF joint names, not a Hand 2 model')
    if raw:
        for item in robot.findall('link') + robot.findall('joint'):
            item.attrib['name'] = prefix + item.attrib['name']
        for item in robot.findall('joint/parent') + robot.findall('joint/child'):
            item.attrib['link'] = prefix + item.attrib['link']
        for item in robot.findall('joint/mimic'):
            item.attrib['joint'] = prefix + item.attrib['joint']
    for mesh in robot.findall('.//mesh'):
        filename = mesh.attrib['filename']
        if '://' not in filename:
            mesh_path = (path.parent / filename).resolve(strict=True)
            mesh.attrib['filename'] = mesh_path.as_uri()
    return ET.tostring(robot, encoding='unicode')
