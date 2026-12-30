"""Attach to existing glove topics. The display has its own description, TF and joints."""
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

from wuji_glove_rviz.model import load_glove_description
from wuji_glove_rviz.adapter import DISPLAY_FRAME


def attach(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    side = arg('side')
    input_ns = '/' + arg('glove_ns').strip('/')
    if input_ns == '/':
        raise ValueError('glove_ns must name the namespace of a glove publisher')
    view_ns = f'{input_ns}/view_{side}'
    share = Path(get_package_share_directory('wuji_glove_rviz'))
    urdf = arg('urdf_path') or share / 'glove_model' / 'urdf' / f'{side}.urdf'
    desc = load_glove_description(urdf, side)
    # RViz and this state publisher share private TF topics; no transforms are
    # added to the user's global robot tree or to another instance's preview.
    tf = [(t, view_ns + t) for t in ('/tf', '/tf_static')]
    mode = arg('pose_mode')
    clock = {'use_sim_time': arg('use_sim_time') == 'true'}
    inputs = [(t, f'{input_ns}/{t}') for t in ('joint_angles', 'hand_skeleton', 'wrist_transform')]
    adapter = Node(package='wuji_glove_rviz', executable='glove_view_adapter',
                   namespace=view_ns, parameters=[clock, {'side': side, 'pose_mode': mode}], output='screen',
                   remappings=tf + inputs)
    state = Node(package='robot_state_publisher', executable='robot_state_publisher',
                 namespace=view_ns, remappings=tf, output='log',
                 parameters=[clock, {'robot_description': ParameterValue(desc, value_type=str),
                              'publish_frequency': 30.0}])
    actions = [adapter, state]
    if arg('gui') == 'true':
        # Close only the two view nodes, NOT an enclosing teleop launch.
        close_view = [EmitEvent(event=SignalProcess(signal_number=SIGINT,
                      process_matcher=matches_action(proc))) for proc in (adapter, state)]
        actions.append(Node(package='rviz2', executable='rviz2', name='glove_rviz',
                            namespace=view_ns, parameters=[clock], remappings=tf, output='screen', on_exit=close_view,
                            arguments=['-d', str(share / 'rviz' / 'glove.rviz'),
                                       '-f', DISPLAY_FRAME if mode == 'sdk' else side[0] + '_wrist']))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('glove_ns', default_value='glove', description='Existing Wuji input namespace.'),
        DeclareLaunchArgument('side', default_value='right', choices=['left', 'right']),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('pose_mode', default_value='sdk', choices=['sdk', 'fixed'],
                              description='sdk: follow measured wrist orientation; fixed: fingers only.'),
        DeclareLaunchArgument('urdf_path', default_value='', description='Optional compatible Wuji glove URDF.'),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false'],
                              description='Open RViz; false publishes only the visualization data.'),
        OpaqueFunction(function=attach),
    ])
