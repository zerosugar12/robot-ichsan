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

    def reset(self) -> None:
        """Reset accumulated integral and previous error history."""
        self._integral = 0.0
        self._prev_error = None

    def set_target(self, setpoint: float) -> None:
        """Update the controller target setpoint."""
        self.setpoint = setpoint

    def update(self, measurement: float, dt: float) -> float:
        """Compute PID control output for the current measurement and time step."""
        if dt <= 0.0:
            raise ValueError("dt must be positive")

        error = self.setpoint - measurement
        self._integral += error * dt

        if self._prev_error is None:
            derivative = 0.0
        else:
            derivative = (error - self._prev_error) / dt
        self._prev_error = error

        return (self.kp * error) + (self.ki * self._integral) + (self.kd * derivative)
