"""Simple discrete PID controller implementation."""


def _clamp(
    value: float,
    min_value: float | None,
    max_value: float | None,
) -> float:
    """Clamp a value within optional lower and upper bounds."""
    if min_value is not None and value < min_value:
        return min_value
    if max_value is not None and value > max_value:
        return max_value
    return value


class PIDController:
    """Discrete-time Proportional-Integral-Derivative (PID) controller."""

    def __init__(
        self,
        kp: float,
        ki: float = 0.0,
        kd: float = 0.0,
        setpoint: float = 0.0,
        output_limits: tuple[float | None, float | None] = (None, None),
    ) -> None:
        """Initialize gains, target setpoint, and optional output limits."""
        min_out, max_out = output_limits
        if min_out is not None and max_out is not None and min_out > max_out:
            raise ValueError("output_limits lower bound cannot exceed upper bound")

        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.setpoint = setpoint
        self.output_limits = output_limits
        self._integral = 0.0
        self._prev_error: float | None = None

    def reset(self) -> None:
        """Reset accumulated integral and previous error history."""
        self._integral = 0.0
        self._prev_error = None

    def set_target(self, setpoint: float) -> None:
        """Update the controller target setpoint."""
        self.setpoint = setpoint

    def _should_integrate(self, raw_output: float, error: float) -> bool:
        """Return False when output is saturated and error pushes deeper into saturation."""
        min_out, max_out = self.output_limits
        if max_out is not None and raw_output > max_out and error > 0.0:
            return False
        if min_out is not None and raw_output < min_out and error < 0.0:
            return False
        return True

    def update(self, measurement: float, dt: float) -> float:
        """Compute PID control output with conditional-integration anti-windup."""
        if dt <= 0.0:
            raise ValueError("dt must be positive")

        error = self.setpoint - measurement
        candidate_integral = self._integral + error * dt

        if self._prev_error is None:
            derivative = 0.0
        else:
            derivative = (error - self._prev_error) / dt
        self._prev_error = error

        p_term = self.kp * error
        d_term = self.kd * derivative
        raw_output = p_term + (self.ki * candidate_integral) + d_term

        if self._should_integrate(raw_output, error):
            self._integral = candidate_integral

        final_output = p_term + (self.ki * self._integral) + d_term
        min_out, max_out = self.output_limits
        return _clamp(final_output, min_out, max_out)
