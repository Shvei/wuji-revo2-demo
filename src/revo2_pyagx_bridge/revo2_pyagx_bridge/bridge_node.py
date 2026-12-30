from dataclasses import fields
import json

from rcl_interfaces.msg import ParameterDescriptor, ParameterType
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from revo2_command_model.contract import CHANNELS, PERIOD, finite_vector
from revo2_command_model.live_parameters import LiveParameters
from revo2_command_model.ros_utils import mapping_from_params, param, spin, stamp_ns
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64MultiArray, Int32MultiArray, String
from std_srvs.srv import SetBool

from .backend import FeedbackUnavailable, Hand, MotorFeedbackFault
from .control import Gate, check_tracking, position_rate
from .homing import StartupHome
from .speed_control import CONTROL_PERIOD, AngularSpeedPD, SdkSpeedAdapter, SpeedProfile


class Bridge(Node):
    def __init__(self, *, hand_factory=Hand, **kwargs):
        super().__init__("bridge", **kwargs)
        if not param(self, "allow_hardware", False) or self.get_parameter("use_sim_time").value:
            raise ValueError("bridge requires allow_hardware:=true and a real wall clock")
        self.set_descriptor("use_sim_time", ParameterDescriptor(type=ParameterType.PARAMETER_BOOL, read_only=True))
        side = param(self, "side", "right")
        self.side = side
        channel = param(self, "active_channel", "all")
        home_on_start = param(self, "home_on_start", False)
        # 启动自动使能只执行一次；故障或人工禁用后不会再次自动启动。
        self.auto_enable_pending = param(self, "auto_enable", False)
        self.rate_params = LiveParameters(self, {"max_units_per_s": 15.0},
                                          lambda v: position_rate(v["max_units_per_s"]))
        self.gate = Gate(
            side,
            mapping_from_params(self),
            self.rate_params.current,
            active_channel=channel,
        )
        mode = param(self, "control_mode", "position")
        if mode not in ("position", "speed"):
            raise ValueError("control_mode must be position or speed")
        self.pd = None
        if mode == "speed":
            defaults = {f.name: f.default for f in fields(SpeedProfile)}
            ranges = {k: (0.0, 1.0) for k in defaults if k.endswith("alpha")}
            self.speed_params = LiveParameters(
                self, dict(defaults, sdk_speed_per_rad_s=20.0, max_abs_speed_sdk=100),
                self._speed_config, ranges=dict(ranges, max_abs_speed_sdk=(1, 100)),
            )
            profile, self.speed_adapter = self.speed_params.current
            self.pd = AngularSpeedPD(profile)
        self.control_mode = mode
        self.last_fault = ""
        self.last_speed_sent = None
        self.last_io_time = None
        self.speed_stop_pending = False
        self.create_subscription(JointState, "target_joint_states", self.on_target, 1)
        self.create_subscription(Empty, "input_fault", lambda _: self.trip("Wuji input fault"), 1)
        self.measured = self.create_publisher(Int32MultiArray, "~/feedback_position", 1)
        self.sent = self.create_publisher(Int32MultiArray, "~/sent_position", 1)
        self.sent_speed = self.create_publisher(Int32MultiArray, "~/sent_speed", 1) if self.pd else None
        self.telemetry = self.create_publisher(String, "~/telemetry", 1)
        self.pd_errors = self.create_publisher(Float64MultiArray, "~/pd_error", 1) if self.pd else None
        self.create_service(SetBool, "~/enable", self.enable)
        self.create_timer(CONTROL_PERIOD if self.pd else PERIOD, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        # Accept old YAML/launch keys without restoring the removed current trip.
        # NOT_SET defaults keep obsolete thresholds out of normal configurations.
        for name in ("max_abs_current_sdk", "effective_max_abs_current_sdk"):
            legacy = self.declare_parameter(
                name, None,
                ParameterDescriptor(
                    read_only=True, dynamic_typing=True,
                    description="已弃用且不生效：电流只用于观测，不按数值禁用遥操。",
                ),
            )
            if legacy.value is not None:
                self.get_logger().warning(
                    f"{name}={legacy.value!r} is deprecated and ignored; "
                    "current feedback is observation-only."
                )
        transport = param(self, "hand_transport", "classic")
        if transport != "classic":
            raise ValueError("Only classic Revo2 transport is supported")
        self.hand = hand_factory(
            side,
            param(self, "arm_model", ""),
            param(self, "firmware", ""),
            param(self, "can_channel", ""),
        )
        self.home = StartupHome(self.gate) if home_on_start else None
        self.last_sent = None  # last successful SDK write in this motion session, not a planned step
        activation = "DISABLED until ~/enable is called."
        if self.auto_enable_pending:
            activation = "AUTO-ENABLE requested; motion may start after valid feedback and fresh glove input."
        self.get_logger().info(
            f"Revo2 {transport} transport initialized; waiting for valid feedback. "
            f"{mode} teleop {activation} "
            "Current feedback is observation-only; no demo software current trip."
        )
        if self.home:
            self.get_logger().warning(
                f"Startup homing requested ({channel} -> SDK 0, max {self.home.rate:g} units/s); "
                "motion may start after valid feedback and glove input. ~/enable false cancels it."
            )

    def _speed_config(self, values):
        profile = SpeedProfile(**{f.name: values[f.name] for f in fields(SpeedProfile)})
        adapter = SdkSpeedAdapter(self.gate.mapping, values["sdk_speed_per_rad_s"], values["max_abs_speed_sdk"])
        return profile, adapter

    def write_speed(self, speeds):
        # A failed SDK call can have an uncertain delivery outcome. Clear the stop
        # obligation only AFTER an all-zero write actually returns successfully.
        if any(speeds):
            self.speed_stop_pending = True
        self.hand.send_speed(speeds)
        self.last_speed_sent = tuple(speeds)
        self.speed_stop_pending = any(speeds)
        self.last_sent = tuple(speeds)
        if self.context.ok():
            self.sent_speed.publish(Int32MultiArray(data=speeds))

    def stop_speed(self):
        if self.speed_stop_pending:
            try:
                self.write_speed([0] * len(CHANNELS))
            except Exception as exc:
                self.get_logger().error(f"Could not complete zero-speed stop: {exc}; verify a physical stop.")
                return False
        return True

    def trip(self, reason, *, was_armed=False):
        self.auto_enable_pending = False
        self.last_fault = str(reason)
        active = self.gate.armed or was_armed
        homing = self.home is not None and self.home.pending
        target = getattr(self.home, 'goal', None) if homing else self.gate.target
        last_sent = self.last_sent  # preserve the pre-stop snapshot
        self.gate.disarm()
        if active:
            self.stop_speed()
        if homing:
            self.home.abort(str(reason))
            self.get_logger().error(f"Startup homing ABORTED: {reason}; no automatic retry or teleop.")
        elif active:
            self.get_logger().error(f"DISABLED: {reason}; explicit re-enable required")
        if (homing or active) and isinstance(reason, MotorFeedbackFault):
            snapshot = reason.snapshot(target, last_sent, speed=self.pd is not None and not homing)
            self.get_logger().error('Trip snapshot (cached feedback): ' + snapshot)

    def on_target(self, msg):
        was_armed = self.gate.armed
        try:
            if self.home and self.home.phase == 'moving':
                self.gate.fresh()  # a late target must not hide a gap during homing
            self.gate.receive(msg.name, msg.position, stamp_ns(msg.header))
        except ValueError as exc:
            self.trip(str(exc), was_armed=was_armed)
            self.get_logger().warn(f"Target rejected: {exc}", throttle_duration_sec=1.0)

    def _arm_teleop(self, measured):
        # 手动和自动使能都从实测位置建立新会话，不重放使能前的手套目标。
        self.gate.enable(measured)
        if self.pd:
            self.pd.reset()
        self.last_sent = None
        self.last_fault = ""
        self.auto_enable_pending = False

    def enable(self, req, res):
        # 人工请求优先，并取消尚未执行的启动自动使能。
        self.auto_enable_pending = False
        if not req.data:
            if self.home and self.home.pending:
                self.trip('cancelled by operator')
            else:
                self.gate.disarm()
            res.success = self.stop_speed()
            res.message = ("Disabled; not a physical emergency stop." if res.success else
                           "Disabled but zero-speed stop failed; use the physical stop.")
        elif self.home and self.home.phase != 'done':
            res.success = False
            res.message = f"Startup homing: {self.home.phase}. " + (
                f"{self.home.reason}; inspect before restarting." if self.home.reason else "Wait for completion."
            )
        elif self.gate.armed:
            res.success, res.message = True, "Already enabled."
        elif self.speed_stop_pending:
            res.success, res.message = False, "Previous zero-speed stop failed; inspect and retry disable first."
        else:
            try:
                self.gate.fresh()
                measured = self.hand.feedback(require_idle=True) if self.pd else self.hand.feedback()
                self._arm_teleop(measured)
                res.success, res.message = True, "Enabled for new frames only."
            except Exception as exc:
                self.trip(str(exc))
                res.success, res.message = False, str(exc)
        return res

    def publish_observation(self, now):
        """Read-only snapshot of this tick; never repoll CAN or change control state."""
        fb = getattr(self.hand, "last_feedback", None)
        def values(field):
            raw = getattr(fb, field, None)
            if raw is None:
                return None
            try:
                return finite_vector(raw, len(CHANNELS), field).tolist()
            except (ValueError, TypeError):
                return None
        positions = values("positions")
        valid_side = fb is not None and fb.side == self.side
        pd_current = (self.pd is not None and self.gate.armed and valid_side and positions is not None
                      and self.pd.last_time == now)
        data = {
            "stamp": self.get_clock().now().nanoseconds / 1e9,
            "mode": self.control_mode, "armed": self.gate.armed,
            "auto_enable_pending": self.auto_enable_pending,
            "active_mask": self.gate.active.tolist(),
            "home_phase": self.home.phase if self.home else None, "fault": self.last_fault,
            "positions_sdk": positions if valid_side else None,
            "currents_sdk": values("currents") if valid_side else None,
            "motor_states": values("states") if valid_side else None,
            "position_source_stamp": getattr(fb, "position_stamp", None) or None,
            "last_sent_speed_sdk": self.last_speed_sent,
            "pd_target_rad": self.pd.target.tolist() if pd_current else None,
            "pd_actual_rad": self.speed_adapter.angles(finite_vector(positions, 6, "positions")).tolist() if pd_current else None,
            "pd_error_rad": self.pd.error.tolist() if pd_current else None,
            "pd_velocity_rad_s": self.pd.command.tolist() if pd_current else None,
            "velocity_kp": self.pd.p.velocity_kp if self.pd else None,
            "velocity_kd": self.pd.p.velocity_kd if self.pd else None,
            "velocity_max": self.pd.p.velocity_max if self.pd else None,
            "max_abs_speed_sdk": self.speed_adapter.max_speed if self.pd else None,
        }
        self.telemetry.publish(String(data=json.dumps(data, allow_nan=False)))
        if pd_current:
            self.pd_errors.publish(Float64MultiArray(data=data["pd_error_rad"]))

    def tick(self):
        was_armed = self.gate.armed
        now = self.gate.clock()
        io_due = (self.pd is None or self.last_io_time is None or now - self.last_io_time >= PERIOD - 1e-9)
        if io_due:
            self.last_io_time = now
        elif not was_armed:
            return  # read-only and position homing still use the original 20 Hz cadence
        try:
            if self.rate_params.refresh():
                self.gate.rate = self.rate_params.current
            if self.pd and self.speed_params.refresh():
                profile, self.speed_adapter = self.speed_params.current
                self.pd.configure(profile)
            homing = self.home is not None and self.home.pending
            if homing:
                self.home.check_time()  # applies even if the first CAN frames never arrive
                try:
                    measured = self.hand.feedback(require_idle=not self.home.command_started)
                except FeedbackUnavailable:
                    if self.home.phase == 'waiting':
                        return  # only the initial, bounded acquisition period permits this
                    raise
            elif self.auto_enable_pending and self.pd:
                # 自动启动沿用手动速度遥操的空闲检查，不接管仍在运动的电机。
                measured = self.hand.feedback(require_idle=True)
            else:
                measured = self.hand.feedback()  # cached feedback only, never a polling command
            if io_due:
                self.measured.publish(Int32MultiArray(data=[int(x) for x in measured]))
            if homing:
                values = self.home.step(measured)
                if self.home.phase == 'done':
                    self.gate.disarm()  # discard all pre-home glove targets
                    activation = "Glove control remains DISABLED."
                    if self.auto_enable_pending:
                        activation = "Waiting for fresh glove input before automatic teleop enable."
                    self.get_logger().info("Startup homing complete: measured zero. " + activation)
            elif self.gate.armed:
                self.gate.mapping.check_feedback_range(measured)
                if self.pd:
                    # In speed mode position error drives the PD; no position command was sent.
                    target = self.gate.active_target()
                    if target is not None:
                        velocity = self.pd.step(self.speed_adapter.angles(target),
                                                self.speed_adapter.angles(measured), now)
                        if io_due:
                            self.write_speed(self.speed_adapter.speeds(velocity, measured, self.gate.active))
                    return
                check_tracking(measured, self.gate.applied)
                values = self.gate.step()
            elif self.auto_enable_pending:
                if self.home and self.home.phase != 'done':
                    return
                if self.gate.target is None:
                    return
                try:
                    self.gate.fresh()
                except ValueError:
                    return  # 启动时只等待有效输入，不用过期的缓存目标开启遥操。
                if self.speed_stop_pending:
                    raise ValueError("Previous zero-speed stop failed; inspect and retry disable first.")
                self._arm_teleop(measured)
                self.get_logger().warning(
                    "Teleop AUTO-ENABLED; following new glove frames. "
                    "Faults remain latched; ~/enable false disables teleoperation."
                )
                return
            else:
                return
            if values is not None:
                self.hand.send(values)
                self.last_sent = tuple(values)
                self.sent.publish(Int32MultiArray(data=values))
        except Exception as exc:
            startup_fault = self.auto_enable_pending and not isinstance(exc, FeedbackUnavailable)
            if was_armed or self.gate.armed or startup_fault or (self.home and self.home.pending):
                self.trip(exc, was_armed=was_armed)
            self.get_logger().warn(f"No output: {exc}", throttle_duration_sec=1.0)
        finally:
            if io_due and self.context.ok():
                try:
                    self.publish_observation(now)
                except Exception as exc:
                    # A visualization/serialization failure must not trip teleop.
                    self.get_logger().warning(f"Read-only telemetry unavailable: {exc}", throttle_duration_sec=5.0)

    def destroy_node(self):
        try:
            self.gate.disarm()
            try:
                self.stop_speed()
            finally:
                self.hand.close()
        finally:
            super().destroy_node()


def main(args=None):
    spin(Bridge, args)
