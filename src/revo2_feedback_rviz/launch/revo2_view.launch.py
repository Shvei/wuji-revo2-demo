"""One read-only RViz for actual Revo2 feedback and optional existing Wuji topics."""
import math
from pathlib import Path
from signal import SIGINT

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction
from launch.events import matches_action
from launch.events.process import SignalProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from revo2_feedback_rviz.model import load_description
from wuji_glove_rviz.adapter import DISPLAY_FRAME
from wuji_glove_rviz.model import load_glove_description


def attach(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context).strip()
    side = arg('side')
    if side not in ('left', 'right'):
        raise ValueError('side must be left or right')
    share = Path(get_package_share_directory('revo2_feedback_rviz'))
    view_ns = '/' + (arg('view_ns') or f'revo2_demo/actual/{side}').strip('/')
    if view_ns == '/':
        raise ValueError('view_ns must be a non-root namespace')
    revo_ns, glove_view_ns = view_ns + '/revo2', view_ns + '/glove'
    feedback = arg('feedback_topic') or f'/revo2_demo/live/{side}/bridge/feedback_position'
    if not feedback.startswith('/'):
        raise ValueError('feedback_topic must be an absolute ROS topic')
    bridge_ns = arg('bridge_ns') or f'/revo2_demo/live/{side}/bridge'
    if not bridge_ns.startswith('/'):
        raise ValueError('bridge_ns must be absolute')
    target_topic = arg('target_topic') or f'/revo2_demo/live/{side}/target_joint_states'
    with_glove = arg('with_glove') == 'true'
    tf = [(t, view_ns+t) for t in ('/tf', '/tf_static')]
    clock = {'use_sim_time': arg('use_sim_time') == 'true'}
    adapter = Node(package='revo2_feedback_rviz', executable='feedback_view_adapter',
                   namespace=revo_ns, output='screen', remappings=[('feedback_position', feedback), ('target_joint_states', target_topic),
                               ('sent_speed', bridge_ns+'/sent_speed'), ('bridge_telemetry', bridge_ns+'/telemetry')],
                   parameters=[arg('config'), clock, {'side': side}])
    state = Node(package='robot_state_publisher', executable='robot_state_publisher',
                 name='revo2_state_publisher', namespace=revo_ns, output='log', remappings=tf,
                 parameters=[clock, {'robot_description': ParameterValue(load_description(side), value_type=str),
                                    'publish_frequency': 30.0}])
    actions = [adapter, state]

    def static_pose(name, child, xyz, rpy):
        values = [float(v) for v in (xyz + ' ' + rpy).split()]
        if len(values) != 6 or not all(map(math.isfinite, values)):
            raise ValueError('Display pose requires three finite xyz and three finite rpy numbers')
        return Node(package='tf2_ros', executable='static_transform_publisher', name=name,
                    namespace=view_ns, output='log', remappings=tf, parameters=[clock],
                    arguments=[*sum(([flag, str(value)] for flag, value in zip(
                        ('--x', '--y', '--z', '--roll', '--pitch', '--yaw'), values)), []),
                        '--frame-id', DISPLAY_FRAME, '--child-frame-id', child])

    # This transform is layout only; never imply a measured glove-to-robot registration.
    actions.append(static_pose('display_revo2_base', side+'_hand_base_link',
                               arg('revo2_xyz'), arg('revo2_rpy')))
    rviz_remaps = tf + [('revo2_robot_description', revo_ns+'/robot_description'),
                        ('teleop_dashboard', revo_ns+'/dashboard_markers')]
    if with_glove:
        glove_ns = '/' + arg('glove_ns').strip('/')
        if glove_ns == '/':
            raise ValueError('glove_ns must be a non-root input namespace')
        glove_share = Path(get_package_share_directory('wuji_glove_rviz'))
        description = load_glove_description(glove_share/'glove_model/urdf'/f'{side}.urdf', side)
        inputs = [(t, glove_ns+'/'+t) for t in ('joint_angles', 'hand_skeleton', 'wrist_transform')]
        actions.extend([
            Node(package='wuji_glove_rviz', executable='glove_view_adapter', namespace=glove_view_ns,
                 output='screen', remappings=tf+inputs,
                 parameters=[clock, {'side': side, 'pose_mode': arg('pose_mode')}]),
            Node(package='robot_state_publisher', executable='robot_state_publisher',
                 name='glove_state_publisher', namespace=glove_view_ns, output='log', remappings=tf,
                 parameters=[clock, {'robot_description': ParameterValue(description, value_type=str),
                                    'publish_frequency': 30.0}]),
        ])
        if arg('pose_mode') == 'fixed':
            actions.append(static_pose('display_glove_wrist', side[0]+'_wrist', '0 0 0', '0 0 0'))
        rviz_remaps += [('glove_robot_description', glove_view_ns+'/robot_description'),
                        ('glove_skeleton_markers', glove_view_ns+'/skeleton_markers')]
    if arg('gui') == 'true':
        # Closing this RViz stops only these view processes, not an enclosing teleop.
        close_view = [EmitEvent(event=SignalProcess(signal_number=SIGINT,
                      process_matcher=matches_action(proc))) for proc in actions]
        actions.append(Node(package='rviz2', executable='rviz2', name='hands_rviz', namespace=view_ns,
                            output='screen', remappings=rviz_remaps, parameters=[clock], on_exit=close_view,
                            arguments=['-d', str(share/'rviz'/('combined.rviz' if with_glove else 'revo2.rviz')),
                                       '-f', DISPLAY_FRAME]))
    return actions


def generate_launch_description():
    share = get_package_share_directory('revo2_feedback_rviz')
    return LaunchDescription([
        DeclareLaunchArgument('side', default_value='right', choices=['left', 'right']),
        DeclareLaunchArgument('with_glove', default_value='true', choices=['true', 'false'],
                              description='Show the glove and actual Revo2 in the same RViz window.'),
        DeclareLaunchArgument('glove_ns', default_value='glove', description='Existing glove input namespace.'),
        DeclareLaunchArgument('feedback_topic', default_value='',
                              description='Existing Int32MultiArray measured-position topic; defaults to the live bridge.'),
        DeclareLaunchArgument('bridge_ns', default_value='', description='Bridge namespace for sent speed and telemetry.'),
        DeclareLaunchArgument('target_topic', default_value='', description='Retargeted target JointState topic.'),
        DeclareLaunchArgument('view_ns', default_value='', description='Private display namespace; default revo2_demo/actual/<side>.'),
        DeclareLaunchArgument('pose_mode', default_value='sdk', choices=['sdk', 'fixed']),
        DeclareLaunchArgument('revo2_xyz', default_value='0.24 0 0', description='Display-only offset, metres.'),
        DeclareLaunchArgument('revo2_rpy', default_value='0 0 0', description='Display-only orientation, radians.'),
        DeclareLaunchArgument('config', default_value=str(Path(share)/'config/feedback.yaml'),
                              description='Display calibration, separate from demo command travel.'),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=attach),
    ])
