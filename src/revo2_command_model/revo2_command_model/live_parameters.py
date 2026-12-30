"""Validated ROS 2 Humble parameter groups for single-threaded control nodes."""

from array import array

from rcl_interfaces.msg import FloatingPointRange, IntegerRange, ParameterDescriptor, SetParametersResult


def _value(parameter):
    # Startup overrides may be lists, while parameter services deliver array.array.
    value = parameter.value
    return value.tolist() if isinstance(value, array) else value


class LiveParameters:
    """Build a configuration from a complete snapshot, never from a partial GUI edit."""

    def __init__(self, node, defaults, build, *, ranges=None):
        self.node, self.build = node, build
        self.values = {}
        for name, default in defaults.items():
            descriptor = ParameterDescriptor()
            if ranges and name in ranges:
                lo, hi = ranges[name]
                if type(default) is int:
                    descriptor.integer_range = [IntegerRange(from_value=lo, to_value=hi, step=1)]
                else:
                    descriptor.floating_point_range = [FloatingPointRange(from_value=lo, to_value=hi)]
            self.values[name] = _value(node.declare_parameter(name, default, descriptor))
        self.current = build(self.values)
        self.dirty = False
        node.add_on_set_parameters_callback(self._validate)

    def _read(self):
        return {p.name: _value(p) for p in self.node.get_parameters(list(self.values))}

    def _validate(self, parameters):
        changes = {p.name: _value(p) for p in parameters if p.name in self.values}
        if changes:
            try:
                self.build(self._read() | changes)
            except (ValueError, TypeError, OverflowError) as exc:
                return SetParametersResult(successful=False, reason=str(exc))
            # Humble has no post-set callback. Another validator could still reject
            # the batch. Mark for a read, but do not modify controller state here.
            self.dirty = True
        return SetParametersResult(successful=True)

    def refresh(self):
        """Adopt only committed values before the next frame/tick; no polling when idle."""
        if self.dirty:
            self.dirty = False
            values = self._read()
            changed = {k for k in values if values[k] != self.values[k]}
            if changed:
                self.current = self.build(values)
                self.values = values
                return changed
        return ()
