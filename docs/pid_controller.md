# PID Controller

Modul `pid_controller.PIDController` menyediakan kontroler PID diskrit untuk sistem kendali robotika.

## Persamaan Kontrol

$$u(t) = K_p e(t) + K_i \int e(t)\,dt + K_d \frac{de(t)}{dt}$$

dengan $e(t) = \text{setpoint} - \text{measurement}$.

## Contoh Penggunaan

```python
from pid_controller import PIDController

pid = PIDController(
    kp=1.5,
    ki=0.8,
    kd=0.1,
    setpoint=10.0,
    output_limits=(-10.0, 10.0),
)
output = pid.update(measurement=4.0, dt=0.1)
```

## Anti-Windup

Parameter opsional `output_limits=(min_out, max_out)` membatasi keluaran aktuator dan
menerapkan *conditional integration* agar suku integral tidak menumpuk saat keluaran
mengalami saturasi.
