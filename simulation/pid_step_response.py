"""Simple closed-loop step response simulation using PIDController."""

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "software"))

from pid_controller import PIDController


def run_step_simulation(
    setpoint: float = 10.0,
    steps: int = 50,
    dt: float = 0.1,
) -> list[tuple[float, float, float]]:
    """Simulate a first-order plant controlled by PIDController."""
    controller = PIDController(kp=1.5, ki=0.8, kd=0.1, setpoint=setpoint)
    state = 0.0
    history: list[tuple[float, float, float]] = []

    for step in range(steps):
        t = round(step * dt, 3)
        control = controller.update(state, dt)
        # Simple first-order plant: dx/dt = -0.5 * x + u
        state += (-0.5 * state + control) * dt
        history.append((t, state, control))

    return history


if __name__ == "__main__":
    results = run_step_simulation()
    final_t, final_state, final_control = results[-1]
    print(f"t={final_t:.1f}s state={final_state:.4f} control={final_control:.4f}")
