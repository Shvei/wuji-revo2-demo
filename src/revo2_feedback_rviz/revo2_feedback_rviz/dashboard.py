"""Display-only tracking statistics and portable RViz text markers."""
from collections import deque
import json
import math

import numpy as np
from std_msgs.msg import Header
from visualization_msgs.msg import Marker, MarkerArray
from revo2_command_model.contract import finite_vector
from revo2_command_model.revo2_joints import joint_names_for_side

LABELS = ('ThumbFlex', 'ThumbBase', 'Index', 'Middle', 'Ring', 'Pinky')


class Dashboard:
    def __init__(self, side, timeout):
        self.side, self.timeout = side, timeout
        self.actual = self.sdk = self.target = self.speed = self.telemetry = None
        self.actual_at = self.target_at = self.speed_at = self.telemetry_at = None
        self.arrivals = {k: deque() for k in ('feedback', 'target', 'speed')}
        self.errors = deque()

    def arrival(self, kind, now):
        self.arrivals[kind].append(now)

    def observe_feedback(self, sdk, angles, now):
        self.sdk, self.actual, self.actual_at = list(sdk), np.asarray(angles).copy(), now
        self.arrival('feedback', now)
        if self.target is not None:
            self.errors.append((now, self.target - self.actual))

    def observe_target(self, msg, now):
        names = list(joint_names_for_side(self.side))
        if len(msg.name) != 6 or set(msg.name) != set(names):
            raise ValueError('Dashboard target must name the six matching Revo2 joints')
        q = finite_vector(msg.position, 6, 'dashboard target')
        self.target = q[[msg.name.index(name) for name in names]]
        self.target_at = now
        self.arrival('target', now)

    def observe_speed(self, values, now):
        self.speed = finite_vector(values, 6, 'last sent SDK speed')
        self.speed_at = now
        self.arrival('speed', now)

    def observe_telemetry(self, text, now):
        data = json.loads(text)
        if not isinstance(data, dict):
            raise ValueError('Bridge telemetry must be a JSON object')
        for key in ('positions_sdk', 'currents_sdk', 'motor_states', 'pd_error_rad', 'pd_actual_rad', 'pd_target_rad',
                    'last_sent_speed_sdk'):
            if data.get(key) is not None:
                finite_vector(data[key], 6, key)
        mask=data.get('active_mask')
        if mask is not None and (not isinstance(mask,list) or len(mask)!=6 or any(type(v) is not bool for v in mask)):
            raise ValueError('active_mask must contain six booleans')
        self.telemetry, self.telemetry_at = data, now

    def rate(self, kind, now):
        times = self.arrivals[kind]
        while times and times[0] < now - 2.0:
            times.popleft()
        return (len(times)-1)/(times[-1]-times[0]) if len(times) > 1 and times[-1] > times[0] else 0.0

    def fresh(self, stamp, now):
        return stamp is not None and 0 <= now-stamp <= self.timeout

    def markers(self, now, stamp):
        while self.errors and self.errors[0][0] < now-2.0:
            self.errors.popleft()
        live = self.fresh(self.actual_at, now)
        goal_live = self.fresh(self.target_at, now)
        telem = self.telemetry if self.fresh(self.telemetry_at, now) else {}
        telem = telem or {}
        mode = telem.get('mode', '--')
        state = 'ENABLED' if telem.get('armed') else 'DISABLED' if telem else 'telemetry waiting'
        home = telem.get('home_phase')
        if home in ('waiting', 'moving'):
            state = 'HOMING/' + home
        age = '--' if self.actual_at is None else f'{max(0, now-self.actual_at)*1000:.0f}ms'
        mask=telem.get('active_mask')
        active='ALL' if mask and all(mask) else ','.join(n for n,flag in zip(LABELS,mask) if flag) if mask else '--'
        lines = [f'Revo2 {self.side}: {"LIVE" if live else "WAITING/STALE"}  age={age}  {mode} {state} active={active}',
                 'Degrees: Goal / Actual / Err=Goal-Actual | PDerr=filtered control error',
                 'Finger          Goal     Actual     Err     PDerr   VlastSDK   I-SDK  State']
        raw_error = self.target-self.actual if self.target is not None and self.actual is not None else None
        pd_error = telem.get('pd_error_rad')
        current, states = telem.get('currents_sdk'), telem.get('motor_states')
        speed = telem.get('last_sent_speed_sdk')
        if speed is None:
            speed = self.speed
        def angle(values, i):
            return f'{math.degrees(values[i]):+6.1f}' if values is not None else '    --'
        def sdk(values, i):
            return f'{values[i]:+5.0f}' if values is not None else '   --'
        for i, label in enumerate(LABELS):
            label += '*' if mask is not None and mask[i] else ''
            lines.append(f'{label:<10} {angle(self.target,i)} {angle(self.actual,i)} '
                         f'{angle(raw_error,i)} {angle(pd_error,i)} {sdk(speed,i)} {sdk(current,i)} {sdk(states,i)}')
        rates = [self.rate(k, now) for k in ('target', 'feedback', 'speed')]
        lines.append('Rates Hz: target={:.1f} feedback={:.1f} sent-speed={:.1f}'.format(*rates))
        if self.errors:
            samples = np.asarray([e for _, e in self.errors])
            scope='active' if mask and any(mask) else 'all-channel'
            if mask and any(mask):
                samples=samples[:,mask]
            rms = math.degrees(float(np.sqrt(np.mean(samples*samples))))
            peak = math.degrees(float(np.max(np.abs(samples))))
            lines.append(f'2s {scope} model error: RMS={rms:.1f}deg peak={peak:.1f}deg (not PDerr)')
        if telem:
            lines.append('PD: Kp={} Kd={} Vmax={}rad/s SDKcap={}'.format(
                telem.get('velocity_kp','--'), telem.get('velocity_kd','--'),
                telem.get('velocity_max','--'), telem.get('max_abs_speed_sdk','--')))
        if not goal_live:
            lines.append('Target WAITING/STALE: displayed error may refer to the last target')
        if telem.get('fault'):
            lines.append('Last fault: ' + str(telem['fault'])[:120])
        lines.append('*=active; VlastSDK is NOT measured velocity; I-SDK: observation only')
        result = []
        for index, text in enumerate(lines):
            m = Marker(header=Header(frame_id='glove_world', stamp=stamp), ns='teleop_dashboard', id=index,
                       type=Marker.TEXT_VIEW_FACING, action=Marker.ADD, text=text)
            m.pose.orientation.w = 1.0
            m.pose.position.x, m.pose.position.y, m.pose.position.z = 0.12, -0.08, 0.46-index*0.022
            m.scale.z = 0.008
            # Humble's text marker uses scale.x as space width. Without this,
            # MovableText retains its metre-scale default spaces after resizing.
            m.scale.x = 0.0048
            m.color.r, m.color.g, m.color.b, m.color.a = 0.9, 0.95, 1.0, 1.0
            if index == 0 and not live:
                m.color.r, m.color.g, m.color.b = 1.0, 0.65, 0.15
            m.lifetime.sec = 1  # never leave text from a dead viewer indefinitely
            result.append(m)
        return MarkerArray(markers=result)
