"""Motor de corriente continua en el L298N: sentido por IN_A/IN_B y velocidad por PWM en EN."""
from gpiozero import DigitalOutputDevice, PWMOutputDevice

from wacli.config import MotorConfig


class Motor:
    def __init__(self, cfg: MotorConfig, pwm_freq_hz: int = 1000):
        a, b = cfg.pin_in_a, cfg.pin_in_b
        if cfg.invert:
            a, b = b, a
        self._fwd = DigitalOutputDevice(a)
        self._bwd = DigitalOutputDevice(b)
        self._en = PWMOutputDevice(cfg.pin_en, frequency=pwm_freq_hz)
        self.u = 0.0

    def set(self, u: float) -> None:
        """u en [-1, 1]: + hacia delante, - hacia atrás, 0 rueda libre."""
        u = max(-1.0, min(1.0, u))
        if u > 0:
            self._bwd.off()
            self._fwd.on()
        elif u < 0:
            self._fwd.off()
            self._bwd.on()
        else:
            self._fwd.off()
            self._bwd.off()
        self._en.value = abs(u)
        self.u = u

    def coast(self) -> None:
        """Rueda libre: EN = 0, IN_A = IN_B = 0."""
        self.set(0.0)

    def brake(self) -> None:
        """Freno activo: IN_A = IN_B = 1 con EN a tope cortocircuita el motor."""
        self._fwd.on()
        self._bwd.on()
        self._en.value = 1.0
        self.u = 0.0

    def close(self) -> None:
        self.coast()
        for dev in (self._en, self._fwd, self._bwd):
            dev.close()


def rueda_libre_y_soltar(motores) -> None:
    """Pone los motores en rueda libre (EN, IN_A, IN_B a 0) con lgpio directo y SUELTA los pines.

    No usar Motor (gpiozero) para esto en un proceso que sigue vivo, como el cliente: su close()
    deja los pines reservados y el siguiente programa que mueve el robot falla con 'GPIO busy'
    (2026-12-09: «Girar 360» lanzado desde el cliente tras otro programa).
    Lanza una excepción si algún pin lo tiene otro programa (que entonces es quien manda)."""
    import lgpio
    h = lgpio.gpiochip_open(0)
    try:
        for m in motores:
            for pin in (m.pin_en, m.pin_in_a, m.pin_in_b):
                lgpio.gpio_claim_output(h, pin, 0)
                lgpio.gpio_free(h, pin)
    finally:
        lgpio.gpiochip_close(h)
