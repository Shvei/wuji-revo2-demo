"""ROS bridge with the real feedback guards and a deterministic fake transport/clock."""

from types import SimpleNamespace

import pytest
import rclpy
from rclpy.parameter import Parameter
from revo2_command_model.revo2_joints import REVO2_JOINT_UPPER_LIMITS_RAD as LIMITS
from revo2_pyagx_bridge.backend import Hand
from revo2_pyagx_bridge.bridge_node import Bridge
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool


@pytest.fixture
def rig():
    rclpy.init(args=[])
    nodes = []

    def make(channel='index_finger', **params):
        s = SimpleNamespace(sent=[], speeds=[], time=0., available=True, track=True, target=list(LIMITS))
        s.fb = SimpleNamespace(side='right', positions=[7, 8, 6, 9, 10, 11],
                               states=[0]*6, currents=[0]*6)

        def send(cmd):
            s.sent.append(cmd.copy())
            if s.track:
                s.fb.positions = cmd.copy()

        transport = SimpleNamespace(send=send, send_speed=s.speeds.append, close=lambda: None,
                                    poll=lambda _: s.fb if s.available else None)
        params = dict({'allow_hardware': True, 'home_on_start': True, 'active_channel': channel}, **params)
        n = Bridge(hand_factory=lambda *a, **kw: Hand(*a, **kw, factory=lambda *_: transport),
                   parameter_overrides=[Parameter(k, value=v) for k, v in params.items()])
        nodes.append(n)
        start = n.gate.clock()
        n.gate.clock = lambda: start + s.time
        n.gate.wall = lambda: 10**10 + round(s.time * 1e9)

        def tick(dt=.05, *, glove=True):
            s.time += dt
            if glove:
                msg = JointState(name=list(n.gate.names), position=s.target)
                msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(n.gate.wall(), 10**9)
                n.on_target(msg)
            n.tick()

        def destroy():
            nodes.remove(n)
            n.destroy_node()

        s.node, s.tick, s.transport, s.destroy = n, tick, transport, destroy
        s.enable = lambda value: n.enable(SetBool.Request(data=value), SetBool.Response())
        return s

    try:
        yield make
    finally:
        for n in nodes:
            n.destroy_node()
        rclpy.shutdown()
