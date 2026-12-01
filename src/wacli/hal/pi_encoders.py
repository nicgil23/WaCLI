"""Encoder en cuadratura x4 leído por interrupciones con lgpio.

Se usa lgpio directamente (no gpiozero) porque su callback entrega el NIVEL
del pin en el instante del flanco. Volver a leer el pin dentro del callback
(como hace gpiozero) falla a velocidad alta: el otro canal ya ha cambiado.
"""
import threading

import lgpio

from wacli.config import EncoderConfig

# (estado anterior AB, estado nuevo AB) -> paso. Mismo convenio que test_encoders.py
_STEP = {
    (0b00, 0b01): +1, (0b01, 0b11): +1, (0b11, 0b10): +1, (0b10, 0b00): +1,
    (0b00, 0b10): -1, (0b10, 0b11): -1, (0b11, 0b01): -1, (0b01, 0b00): -1,
}

_chip_lock = threading.Lock()
_chip = {"handle": None, "users": 0}


def _open_chip() -> int:
    with _chip_lock:
        if _chip["handle"] is None:
            _chip["handle"] = lgpio.gpiochip_open(0)
        _chip["users"] += 1
        return _chip["handle"]


def _release_chip() -> None:
    with _chip_lock:
        _chip["users"] -= 1
        if _chip["users"] == 0 and _chip["handle"] is not None:
            lgpio.gpiochip_close(_chip["handle"])
            _chip["handle"] = None


class QuadratureEncoder:
    def __init__(self, cfg: EncoderConfig):
        self._cfg = cfg
        self._sign = -1 if cfg.invert else 1
        self._h = _open_chip()
        self._raw = 0
        self.invalid = 0           # transiciones imposibles (flanco perdido o ruido)
        self._levels = {}
        self._cbs = []
        for pin in (cfg.pin_a, cfg.pin_b):
            lgpio.gpio_claim_alert(self._h, pin, lgpio.BOTH_EDGES)
            self._levels[pin] = lgpio.gpio_read(self._h, pin)
        self._state = self._ab()
        for pin in (cfg.pin_a, cfg.pin_b):
            self._cbs.append(lgpio.callback(self._h, pin, lgpio.BOTH_EDGES, self._on_edge))

    def _ab(self) -> int:
        return (self._levels[self._cfg.pin_a] << 1) | self._levels[self._cfg.pin_b]

    def _on_edge(self, chip, gpio, level, tick):
        if level > 1:          # 2 = aviso de watchdog de lgpio, no es un flanco
            return
        self._levels[gpio] = level
        new = self._ab()
        if new == self._state:
            return
        step = _STEP.get((self._state, new))
        if step is None:
            self.invalid += 1
        else:
            self._raw += step
        self._state = new

    @property
    def count(self) -> int:
        """Cuentas acumuladas, + = la rueda ha avanzado."""
        return self._sign * self._raw

    def close(self) -> None:
        for cb in self._cbs:
            cb.cancel()
        for pin in (self._cfg.pin_a, self._cfg.pin_b):
            try:
                lgpio.gpio_free(self._h, pin)
            except lgpio.error:
                pass
        _release_chip()
