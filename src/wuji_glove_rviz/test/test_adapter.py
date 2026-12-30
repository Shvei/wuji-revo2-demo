import xml.etree.ElementTree as ET
from pathlib import Path
from urllib.parse import urlparse

import pytest
from geometry_msgs.msg import TransformStamped
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
from visualization_msgs.msg import Marker
from wuji_msgs.msg import FingerJointAngles, HandJointAngles, TrackedPose, TrackedPoseArray

from wuji_glove_rviz.adapter import DISPLAY_FRAME, FINGERS, LANDMARKS, display_wrist, joint_state, skeleton_markers
from wuji_glove_rviz.model import JOINT_NAMES, load_glove_description


def sample(side):
    angles, sk = HandJointAngles(), TrackedPoseArray()
    angles.header.frame_id = side[0] + '_hand_emf_tx'
    sk.header.frame_id = side[0] + '_wrist'
    sk.header.stamp = angles.header.stamp = Time(sec=42, nanosec=720)
    angles.fingers = [FingerJointAngles(name=f, angles=[i + j/10. for j in range(n)])
                      for i, (f, n) in enumerate(zip(FINGERS, (5,4,4,4,4)))]
    for i, name in enumerate(reversed(LANDMARKS)):
        pt = TrackedPose(name=name)
        pt.pose.position.x = i * .003
        sk.poses.append(pt)
    return angles, sk


@pytest.mark.parametrize('side', ('left', 'right'))
def test_installed_model_matches_joint_state_and_contains_meshes(side):
    angles, _ = sample(side)
    state = joint_state(angles, side)
    path = Path(get_package_share_directory('wuji_glove_rviz'))/'glove_model/urdf'/f'{side}.urdf'
    model = ET.fromstring(load_glove_description(path, side))
    expected = [side[0]+'_'+n for n in JOINT_NAMES]
    assert [j.get('name') for j in model.findall('joint') if j.get('type') != 'fixed'] == expected
    assert state.name == expected and len(state.position) == 21
    assert list(state.position) == [q for f in angles.fingers for q in f.angles]
    assert state.header.stamp == angles.header.stamp
    assert all(Path(urlparse(m.get('filename')).path).is_file() for m in model.findall('.//mesh'))


def test_skeleton_uses_named_sdk_points_without_retarget_rotation_and_expires():
    _, sk = sample('left')
    dots, bones = skeleton_markers(sk, 'left').markers
    assert (dots.type, bones.type) == (Marker.SPHERE_LIST, Marker.LINE_LIST)
    assert len(dots.points) == 21 and len(bones.points) == 40
    assert dots.points[0] == sk.poses[-1].pose.position == bones.points[0]
    assert bones.points[1] == sk.poses[-2].pose.position
    assert dots.header == sk.header == bones.header
    assert dots.frame_locked and bones.frame_locked
    assert 0 < bones.lifetime.nanosec < 1_000_000_000


def test_bad_frames_do_not_draw_wrong_hand_or_publish_partial_model():
    angles, sk = sample('right')
    with pytest.raises(ValueError): joint_state(angles, 'left')
    with pytest.raises(ValueError): skeleton_markers(sk, 'left')
    angles.fingers[3].angles[0] = float('nan')
    with pytest.raises(ValueError): joint_state(angles, 'right')
    sk.poses[0].name = 'wrist'
    with pytest.raises(ValueError): skeleton_markers(sk, 'right')


@pytest.mark.parametrize('side', ('left', 'right'))
def test_display_wrist_preserves_rotation_and_stamp_not_nominal_translation(side):
    tf = TransformStamped(child_frame_id=side[0] + '_wrist')
    tf.header.frame_id, tf.header.stamp = 'waist', Time(sec=77, nanosec=1000)
    tf.transform.translation.z = -.5
    tf.transform.rotation.x = tf.transform.rotation.w = 0.7
    out = display_wrist(tf, side, 77_003_000_000)
    assert out.header.stamp == tf.header.stamp and out.header.frame_id == DISPLAY_FRAME
    assert out.child_frame_id == tf.child_frame_id and out.transform.translation.z == 0.
    assert out.transform.rotation.x == out.transform.rotation.w == pytest.approx(2**-.5)
    assert tf.header.frame_id == 'waist' and tf.transform.translation.z == -.5


@pytest.mark.parametrize('parent,child,w,stamp', [
    ('r_wrist','waist',1.,42), ('waist','l_wrist',1.,42), ('waist','r_wrist',0.,42),
    ('waist','r_wrist',float('nan'),42), ('waist','r_wrist',float('inf'),42),
    ('waist','r_wrist',1.,0), ('waist','r_wrist',1.,41), ('waist','r_wrist',1.,43),
])
def test_invalid_wrist_never_substitutes_identity(parent, child, w, stamp):
    tf = TransformStamped(child_frame_id=child)
    tf.header.frame_id, tf.header.stamp.sec = parent, stamp
    tf.transform.rotation.w = w
    with pytest.raises(ValueError):
        display_wrist(tf, 'right', 42_000_000_000)
