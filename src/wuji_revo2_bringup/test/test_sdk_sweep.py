"""No CAN, SDK session or background ROS node; test the actual operator loop."""
import csv
from dataclasses import replace
import io
from itertools import groupby

import pytest
from revo2_pyagx_bridge.backend import Hand
from revo2_pyagx_bridge.feedback import Feedback
import test_revo2_sdk as sweep


class Bench:
    def __init__(self, hz=20, peak=100, speed=10):
        self.ns = 0
        self.sent = []
        self.sample = lambda fb: fb
        self.args = sweep.arguments(['--hz', str(hz), '--peak', str(peak), '--speed', str(speed)])
        self.io = io.StringIO()
        self.hand = Hand('right', 'nero', 'default', 'fake', max_abs_current_sdk=100,
                         factory=lambda *_: self)

    def sleep(self, sec):
        self.ns += round(sec * 1e9)

    def now(self):
        return self.ns / 1e9

    def poll(self, timeout):
        # Only freshen at ~20 Hz, even when sampled at 100 Hz.
        t = self.ns // 50_000_000 * 0.05 + 2000.0
        pos = self.sent[-1][1] if self.sent else (8, 15, 0, 7, 12, 33)
        return self.sample(Feedback(pos, (0,)*6, (0,)*6, 'right', t, t, t))

    def send(self, cmd):
        self.sent.append((self.now(), tuple(cmd)))

    def run(self):
        writer = csv.writer(self.io)
        writer.writerow(sweep.COLUMNS)
        sweep.run_trial(self.hand, self.args, writer, clock=self.now,
                        wall=lambda: self.now()+2000.0, sleep=self.sleep)

    def rows(self):
        return list(csv.DictReader(io.StringIO(self.io.getvalue())))


@pytest.mark.parametrize('hz', [20, 50, 100])
def test_rate_changes_repeats_not_trajectory(hz):
    b = Bench(hz=hz)
    b.run()
    assert [k for k, _ in groupby(cmd[2] for _, cmd in b.sent)] == [*range(101), *range(99, -1, -1)]
    assert all(cmd[:2]+cmd[3:] == (8, 15, 7, 12, 33) for _, cmd in b.sent)
    assert len(b.sent) == pytest.approx(hz * 20 + 1, abs=2)
    assert b.sent[-1][0] == pytest.approx(20.0, abs=2/hz)
    assert b.rows()[-1]['event'] == 'complete'
    if hz == 100:
        tx = [r for r in b.rows() if r['event']=='sent']
        assert len({r['status_stamp'] for r in tx}) < len(tx)/2


@pytest.mark.parametrize('why, change', [
    ('stalled', lambda f: replace(f, states=(0, 0, 2, 0, 0, 0))),
    ('exceeds', lambda f: replace(f, currents=(0, 0, -104, 0, 0, 0))),
    ('unknown', lambda f: replace(f, states=(0, 0, 0, 0, 255, 0))),
    ('missing/stale', lambda f: None),
    ('trails', lambda f: replace(f, positions=(8, 15, 99, 7, 12, 33))),
])
def test_fault_latches_and_never_sends_zero_or_retries(why, change):
    b = Bench()
    b.sample = lambda f: change(f) if len(b.sent) == 10 else f
    with pytest.raises(ValueError, match=why):
        b.run()
    assert len(b.sent) == 10 and b.sent[-1][1][2] != 0
    trip, *tail = b.rows()[-7:]
    assert trip['event'] == 'stop' and why in trip['detail']
    assert int(trip['last_sent']) == b.sent[-1][1][2]
    assert all(r['event']=='after_stop' for r in tail)


@pytest.mark.parametrize('why, change', [
    ('SDK 0', lambda f: replace(f, positions=(8, 15, 9, 7, 12, 33))),
    ('idle', lambda f: replace(f, states=(1, 0, 0, 0, 0, 0))),
    ('side', lambda f: replace(f, side='left')),
    ('stalled', lambda f: replace(f, states=(0, 0, 2, 0, 0, 0))),
    ('missing/stale', lambda f: None),
])
def test_startup_is_read_only_until_valid(why, change):
    b = Bench()
    b.sample = change
    with pytest.raises(ValueError, match=why):
        b.run()
    assert not b.sent


def test_final_zero_must_be_measured_on_new_frames():
    b = Bench(peak=2)
    b.sample = lambda f: replace(f, status_stamp=2000.0, position_stamp=2000.0)
    with pytest.raises(ValueError, match='未及时确认'):
        b.run()
    assert b.sent[-1][1][2] == 0 and not any(r['event']=='complete' for r in b.rows())


def test_delayed_wakeup_aborts_before_catchup():
    b = Bench()
    sleep = b.sleep
    b.sleep = lambda sec: sleep(sec + (0.4 if len(b.sent) == 3 else 0))
    with pytest.raises(ValueError, match='control loop timeout'):
        b.run()
    assert len(b.sent) == 3


def test_keyboard_interrupt_does_not_send_a_return_command():
    b = Bench()

    def interrupt():
        raise KeyboardInterrupt()

    b.sample = lambda f: interrupt() if len(b.sent) == 10 else f
    with pytest.raises(KeyboardInterrupt):
        b.run()
    assert len(b.sent) == 10 and b.sent[-1][1][2] != 0
    assert b.rows()[-1]['detail'] == 'Ctrl+C'


def test_dry_run_does_not_construct_hardware(monkeypatch, tmp_path):
    monkeypatch.setattr('revo2_pyagx_bridge.backend.Hand', lambda *a, **kw: pytest.fail('opened CAN'))
    out = tmp_path / 'test.csv'
    assert sweep.main(['--hz','100','--csv',str(out)]) == 0
    assert not out.exists()
