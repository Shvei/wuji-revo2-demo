"""Inspect viewer composition only; never execute a hardware launch action."""
import runpy
from unittest.mock import Mock

from ament_index_python.packages import get_package_share_path
from launch import LaunchContext
import pytest


@pytest.mark.parametrize('hardware', [True, False])
def test_combined_view_requires_real_feedback_and_replaces_glove_only_window(hardware, monkeypatch):
    share=get_package_share_path('wuji_revo2_bringup')
    build=runpy.run_path(str(share/'launch/teleop.launch.py'))['build_nodes']
    ctx=LaunchContext()
    ctx.launch_configurations.update(source='glove',side='right',serial_number='offline-fixture',
            hardware=str(hardware).lower(),arm_model='nero',firmware='default',can_channel='offline',
            active_channel='all',rviz='true',revo2_rviz='true',pose_mode='sdk',home_on_start='false',
            config='operator.yaml',glove_ns='glove',control_mode='',max_units_per_s='')
    nodes=Mock(); includes=Mock()
    monkeypatch.setitem(build.__globals__,'Node',nodes)
    monkeypatch.setitem(build.__globals__,'IncludeLaunchDescription',includes)
    if not hardware:
        with pytest.raises(ValueError,match='revo2_rviz requires hardware'):
            build(ctx)
        nodes.assert_not_called(); includes.assert_not_called()
        return
    build(ctx)
    views=[dict(c.kwargs['launch_arguments']) for c in includes.call_args_list
           if dict(c.kwargs['launch_arguments']).get('with_glove')=='true']
    assert len(views)==1 and views[0]['feedback_topic']=='/revo2_demo/live/right/bridge/feedback_position'
    assert views[0]['config'].endswith('/revo2_feedback_rviz/config/feedback.yaml')
    assert views[0]['config'] != 'operator.yaml'
    assert len(includes.call_args_list)==2  # one existing glove source + one combined view, not two RViz viewers
    assert sum(c.kwargs.get('name')=='bridge' for c in nodes.call_args_list)==1
