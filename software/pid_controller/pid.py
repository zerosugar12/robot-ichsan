"""Simple discrete PID controller implementation."""


class PIDController:
    """Discrete-time Proportional-Integral-Derivative (PID) controller."""

    def __init__(
        self,
        kp: float,
        ki: float = 0.0,
        kd: float = 0.0,
        setpoint: float = 0.0,
    ) -> None:
        """Initialize gains and target setpoint."""
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.setpoint = setpoint
        self._integral = 0.0
        self._prev_error: float | None = None

    def update(self, measurement: float, dt: float) -> float:
        """Compute proportional control output for the current measurement."""
        error = self.setpoint - measurement
        return self.kp * error
