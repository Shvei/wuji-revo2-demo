"""Real pyAgxArm encode/decode, python-can's in-process virtual bus, no SocketCAN."""

import time
import uuid
from types import SimpleNamespace

import can
import pyAgxArm
from revo2_pyagx_bridge.agx_backend import PyAgxArmBackend
from revo2_pyagx_bridge.backend import Hand


def test_six_channels_through_real_pyagxarm_on_virtual_bus():
    channel = "test-" + uuid.uuid4().hex

    # Only replace transport selection; factory, effector, parsers and cmd are real.
    def config(**kwargs):
        kwargs["interface"] = "virtual"
        return pyAgxArm.create_agx_arm_config(**kwargs)

    sdk = SimpleNamespace(create_agx_arm_config=config, AgxArmFactory=pyAgxArm.AgxArmFactory)
    bus = can.Bus(interface="virtual", channel=channel)
    hand = None
    try:
        hand = Hand(
            "right",
            "piper",
            "default",
            channel,
            factory=lambda *args: PyAgxArmBackend(*args, sdk=sdk),
        )
        assert bus.recv(0.05) is None  # connect did not send any move or enable command
        # Independent virtual device supplies status, position and current frames.
        deadline = time.monotonic() + 2
        while True:
            for addr, payload in (
                (0x1C0, [2, 0] + [0] * 6),
                (0x1C1, [0, 0, 1, 2, 3, 4, 5, 6]),
                (0x1C3, [0, 0, 0x80, 0x7F, 0x87, 0x73, 0, 0]),  # -128, +127, -121, +115
            ):
                bus.send(can.Message(arbitration_id=addr, data=payload, is_extended_id=False))
            time.sleep(0.015)
            try:
                assert hand.feedback().tolist() == [1, 2, 3, 4, 5, 6]
                assert hand.backend.poll(0.3).currents == (-128, 127, -121, 115, 0, 0)
                break
            except ValueError:
                if time.monotonic() > deadline:
                    raise
        hand.send([4, 16, 9, 1, 22, 6])
        msg = bus.recv(0.3)
        assert msg is not None and msg.arbitration_id == 0x1B1
        assert bytes(msg.data) == bytes([0, 0, 4, 16, 9, 1, 22, 6])
        hand.send_speed([-100, 1, -7, 0, 99, 100])
        msg = bus.recv(0.3)
        assert msg is not None and msg.arbitration_id == 0x1B2
        assert bytes(msg.data) == bytes([0, 0, 156, 1, 249, 0, 99, 100])
    finally:
        if hand:
            hand.close()
        bus.shutdown()
