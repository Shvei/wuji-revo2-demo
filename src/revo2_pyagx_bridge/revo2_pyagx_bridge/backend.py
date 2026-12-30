"""Validate feedback from the classic-CAN Revo2 backend."""

from revo2_command_model.contract import CHANNELS, TIMEOUT, finite_vector

from .agx_backend import PyAgxArmBackend


class FeedbackUnavailable(ValueError):
    """CAN feedback has not arrived yet or is stale."""


class MotorFeedbackFault(ValueError):
    """Keep the triggering poll for diagnostics; never poll again to explain a trip."""

    def __init__(self, reason, fb, indices):
        super().__init__(reason)
        self.fb, self.indices = fb, tuple(indices)

    def snapshot(self, target, last_sent, *, speed=False):
        def field(values, i):
            # A state fault takes precedence even if another feedback vector is incomplete.
            return 'n/a' if values is None or i >= len(values) else str(values[i])

        label = 'last_sent_speed' if speed else 'last_sent'
        return '; '.join(
            f'{CHANNELS[i]}: target={field(target, i)} {label}={field(last_sent, i)} '
            f'position={field(self.fb.positions, i)} current_sdk={field(self.fb.currents, i)} '
            f'state={field(self.fb.states, i)}' for i in self.indices
        )


class Hand:
    def __init__(self, side, arm_model, firmware, can_channel, *,
                 max_abs_current_sdk=None, factory=None, hand_transport="classic"):
        if side not in ("left", "right"):
            raise ValueError("unsupported hand side")
        if hand_transport != "classic":
            raise ValueError("Only classic Revo2 transport is supported")
        self.side = side
        self.last_feedback = None  # exact most recent poll, used only for read-only telemetry
        # Legacy keyword is accepted but ignored: current is observation-only,
        # matching the reference teleop. No device-side current settings are written.
        if factory is not None:
            self.backend = factory(arm_model, firmware, can_channel)
        else:
            self.backend = PyAgxArmBackend(arm_model, firmware, can_channel)

    def feedback(self, *, require_idle=False):
        return self.validate_feedback(self.backend.poll(TIMEOUT), require_idle=require_idle)

    def validate_feedback(self, fb, *, require_idle=False):
        """Validate one poll; diagnostics can log that exact sample, even on a trip."""
        self.last_feedback = fb
        if fb is None:
            detail = "missing/stale Revo2 status/position/current"
            if hasattr(self.backend, "diagnostic"):
                detail += "; " + self.backend.diagnostic()
            raise FeedbackUnavailable(detail)
        if fb.side != self.side:
            raise ValueError("wrong Revo2 hand side")
        if len(fb.states) != len(CHANNELS):
            raise ValueError(f"invalid Revo2 motor status: expected {len(CHANNELS)} channels, got {len(fb.states)}")
        state_faults = [i for i, code in enumerate(fb.states) if code not in (0, 1)]
        if state_faults:
            detail = ', '.join(f"{CHANNELS[i]}={fb.states[i]} ({'stalled' if fb.states[i] == 2 else 'unknown'})"
                               for i in state_faults)
            raise MotorFeedbackFault("Revo2 motor state fault: " + detail, fb, state_faults)
        if require_idle and any(fb.states):
            raise ValueError("all six Revo2 motors must be idle before starting motion")
        # Check feedback integrity, not current magnitude. Signed current values
        # remain available to diagnostics, including values outside -100..100.
        finite_vector(fb.currents, len(CHANNELS), "currents")
        positions = finite_vector(fb.positions, 6, "feedback positions")
        if any(v < 0 or v > 100 or not v.is_integer() for v in positions):
            raise ValueError("invalid Revo2 position feedback")
        return positions

    def send(self, values):
        self.backend.send(values)

    def send_speed(self, values):
        self.backend.send_speed(values)

    def close(self):
        self.backend.close()
