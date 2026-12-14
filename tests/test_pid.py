"""Unit tests for the PIDController implementation."""

import pytest

from pid_controller import PIDController


def test_proportional_only_output() -> None:
    pid = PIDController(kp=2.0, ki=0.0, kd=0.0, setpoint=10.0)
    assert pid.update(measurement=4.0, dt=0.1) == pytest.approx(12.0)


def test_integral_accumulates_over_time() -> None:
    pid = PIDController(kp=0.0, ki=1.5, kd=0.0, setpoint=5.0)
    first = pid.update(measurement=3.0, dt=0.5)   # integral = 2.0 * 0.5 = 1.0 -> 1.5
    second = pid.update(measurement=3.0, dt=0.5)  # integral = 2.0 -> 3.0
    assert first == pytest.approx(1.5)
    assert second == pytest.approx(3.0)


def test_derivative_responds_to_error_change() -> None:
    pid = PIDController(kp=0.0, ki=0.0, kd=0.5, setpoint=10.0)
    first = pid.update(measurement=0.0, dt=0.1)   # no previous error -> 0
    second = pid.update(measurement=2.0, dt=0.1)  # error 10 -> 8, d_err/dt = -20 -> -10
    assert first == pytest.approx(0.0)
    assert second == pytest.approx(-10.0)


def test_reset_clears_integral_and_derivative_state() -> None:
    pid = PIDController(kp=1.0, ki=2.0, kd=1.0, setpoint=5.0)
    pid.update(measurement=0.0, dt=0.5)
    pid.reset()
    assert pid.update(measurement=0.0, dt=0.5) == pytest.approx(5.0 + 2.0 * 2.5)


def test_non_positive_dt_raises_value_error() -> None:
    pid = PIDController(kp=1.0)
    with pytest.raises(ValueError, match="dt must be positive"):
        pid.update(measurement=0.0, dt=0.0)
    with pytest.raises(ValueError, match="dt must be positive"):
        pid.update(measurement=0.0, dt=-0.1)


def test_output_limits_clamp_and_prevent_integral_windup() -> None:
    pid = PIDController(
        kp=1.0,
        ki=1.0,
        kd=0.0,
        setpoint=10.0,
        output_limits=(-5.0, 5.0),
    )
    # Large positive error saturates output at 5.0 across multiple steps;
    # integral must not wind up while saturated.
    for _ in range(10):
        assert pid.update(measurement=0.0, dt=1.0) == pytest.approx(5.0)

    # Once measurement approaches setpoint (error = 2.0), output drops out of
    # saturation immediately instead of staying pinned at 5.0 by wound-up integral.
    recovered = pid.update(measurement=8.0, dt=1.0)
    assert recovered == pytest.approx(4.0)


def test_invalid_output_limits_raise_value_error() -> None:
    with pytest.raises(ValueError, match="output_limits"):
        PIDController(kp=1.0, output_limits=(10.0, 5.0))
