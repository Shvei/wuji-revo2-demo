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

"""Lazy pyAgxArm adapter. Constructed only when dry_run is explicitly false."""
import fcntl
import os
from pathlib import Path
import re
import stat
import tempfile
import time

from revo2_command_model.contract import CHANNELS
from .feedback import Feedback, finite


class CanOwnerLock:
    """Advisory single-writer lock for this backend, not a lock on unrelated CAN clients."""

    def __init__(self, channel, directory=None):
        if not re.fullmatch(r'[A-Za-z0-9_.-]{1,15}', channel):
            raise ValueError('can_channel must be a Linux interface name')
        directory = Path(directory or Path(tempfile.gettempdir()) / f'wuji-revo2-{os.getuid()}')
        directory.mkdir(mode=0o700, exist_ok=True)
        info = directory.lstat()
        if not stat.S_ISDIR(info.st_mode) or info.st_uid != os.getuid():
            raise ValueError('CAN ownership lock directory must be owned by this user')
        self.fd = None
        fd = os.open(directory / (channel + '.lock'), os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW,
                     0o600)
        try:
            info = os.fstat(fd)
            if not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid():
                raise ValueError('invalid CAN ownership lock file')
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            self.fd = fd
        except BlockingIOError as error:
            os.close(fd)
            raise RuntimeError(f'Another Wuji Revo2 backend owns CAN {channel}') from error
        except Exception:
            os.close(fd)
            raise

    def close(self):
        if self.fd is not None:
            fd, self.fd = self.fd, None
            os.close(fd)  # Do not unlink: another process must keep locking the same inode.


class PyAgxArmBackend:
    def __init__(self, arm_model, firmware_version, can_channel, *, sdk=None):
        if arm_model not in ('nero', 'piper', 'piper_h', 'piper_l', 'piper_x'):
            raise ValueError('hardware mode requires an explicit supported arm_model')
        if not firmware_version or not can_channel:
            raise ValueError('hardware mode requires firmware_version and can_channel')
        self.robot = None
        self.hand = None
        self.owner_lock = None
        try:
            if sdk is None:
                self.owner_lock = CanOwnerLock(can_channel)
                import pyAgxArm as sdk  # No SDK import or connection in dry-run mode.
            config = sdk.create_agx_arm_config(
                robot=arm_model, firmeware_version=firmware_version,
                interface='socketcan', channel=can_channel)
            self.robot = sdk.AgxArmFactory.create_arm(config)
            self.hand = self.robot.init_effector(self.robot.OPTIONS.EFFECTOR.REVO2)
            self.robot.connect()
        except Exception:
            self.close()
            raise

    def poll(self, timeout, now=None):
        now = time.time() if now is None else now
        if self.hand is None or not self.hand.is_ok():
            return None
        status = self.hand.get_hand_status()
        position = self.hand.get_finger_pos()
        current = self.hand.get_finger_current()
        if any(item is None for item in (status, position, current)):
            return None
        for item in (status, position, current):
            stamp = finite(item.timestamp, 'feedback timestamp')
            if stamp <= 0 or not -0.1 <= now - stamp <= timeout:
                return None
        side = {1: 'left', 2: 'right'}.get(status.msg.left_or_right)
        if side is None:
            return None
        return Feedback(
            tuple(getattr(position.msg, name) for name in CHANNELS),
            tuple(getattr(current.msg, name) for name in CHANNELS),
            tuple(getattr(status.msg, name) for name in CHANNELS), side,
            status_stamp=status.timestamp, position_stamp=position.timestamp,
            current_stamp=current.timestamp)

    def send(self, positions):
        if len(positions) != 6 or any(type(x) is not int or not 0 <= x <= 100
                                      for x in positions):
            raise ValueError('send requires six integer positions within 0..100')
        if self.hand is None:
            raise RuntimeError('Revo2 backend is closed')
        # Always explicit: omitted SDK kwargs default to zero, NOT "keep previous".
        self.hand.position_ctrl(**dict(zip(CHANNELS, positions)))

    def send_speed(self, speeds):
        if len(speeds) != len(CHANNELS) or any(type(x) is not int or not -100 <= x <= 100 for x in speeds):
            raise ValueError('send_speed requires six integer speeds within -100..100')
        if self.hand is None:
            raise RuntimeError('Revo2 backend is closed')
        self.hand.speed_ctrl(**dict(zip(CHANNELS, speeds)))

    def close(self):
        try:
            self.hand = None
            if self.robot is not None:
                robot, self.robot = self.robot, None
                robot.disconnect()  # This is NOT a physical emergency stop.
        finally:
            if self.owner_lock is not None:
                self.owner_lock.close()
                self.owner_lock = None
