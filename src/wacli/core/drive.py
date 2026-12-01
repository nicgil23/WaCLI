"""Tracción: las dos ruedas con su lazo de velocidad corriendo en un hilo a 50 Hz.

Uso:
    from wacli.core.drive import Drive
    with Drive() as robot:
        robot.set_velocity(150, 0)        # 150 mm/s recto
        ...                               # hay que repetir la orden cada < 0,5 s (watchdog)
        robot.stop()

Si una rueda entra en FALLO (ATASCO o DIRECCION) se paran las dos y el robot
no vuelve a moverse hasta llamar a clear_fault().
"""
import threading
import time

from wacli.config import RobotConfig, default_config
from wacli.core.wheel_speed import FALLO, WheelSpeedController


class Drive:
    def __init__(self, cfg: RobotConfig = None, motors=None, encoders=None):
        """motors / encoders: pares (izq, der) para inyectar hardware simulado."""
        self.cfg = cfg or default_config()
        if motors is None or encoders is None:
            from wacli.hal.pi_encoders import QuadratureEncoder
            from wacli.hal.pi_motors import Motor
            motors = (Motor(self.cfg.left.motor, self.cfg.pwm_freq_hz),
                      Motor(self.cfg.right.motor, self.cfg.pwm_freq_hz))
            encoders = (QuadratureEncoder(self.cfg.left.encoder),
                        QuadratureEncoder(self.cfg.right.encoder))
        self.motors, self.encoders = motors, encoders
        mpc = self.cfg.mm_per_count
        self.wheels = tuple(
            WheelSpeedController(w.forward, w.backward, self.cfg.control, mpc)
            for w in (self.cfg.left, self.cfg.right))
        self._lock = threading.Lock()
        self._target = (0.0, 0.0)
        self._t_cmd = time.monotonic()
        self._running = False
        self._thread = None
        self._brake_until = 0.0
        self.fault = None
        self.on_cycle = None      # callback(status_dict) en cada ciclo (telemetría)

    # ------------------------------------------------------------------ órdenes
    def set_wheel_speeds(self, left_mm_s: float, right_mm_s: float) -> None:
        with self._lock:
            self._target = (float(left_mm_s), float(right_mm_s))
            self._t_cmd = time.monotonic()

    def set_velocity(self, v_mm_s: float, omega_rad_s: float) -> None:
        """Cinemática inversa diferencial: v lineal y omega (+ = giro a la izquierda)."""
        half = omega_rad_s * self.cfg.track_mm / 2
        self.set_wheel_speeds(v_mm_s - half, v_mm_s + half)

    def stop(self) -> None:
        """Parada con rampa de deceleración."""
        self.set_wheel_speeds(0.0, 0.0)

    def brake(self, seconds: float = 0.15) -> None:
        """Freno activo durante `seconds` (cortocircuita los motores) y luego parado.
        Sirve para detenerse en el sitio en vez de seguir por inercia."""
        with self._lock:
            self._target = (0.0, 0.0)
            self._brake_until = time.monotonic() + seconds

    def emergency_stop(self) -> None:
        """Parada inmediata con freno activo, sin rampa."""
        with self._lock:
            self._target = (0.0, 0.0)
            for w in self.wheels:
                w.reset()
            for m in self.motors:
                m.brake()

    def clear_fault(self) -> None:
        with self._lock:
            self._target = (0.0, 0.0)
            for w in self.wheels:
                w.reset()
            self.fault = None

    # ------------------------------------------------------------------ estado
    def status(self) -> dict:
        out = {"fault": self.fault}
        for name, w, e in zip(("izq", "der"), self.wheels, self.encoders):
            out[name] = {"state": w.state, "fault": w.fault, "v_ref": w.v_cmd,
                         "v": w.v_meas, "u": w.u, "count": e.count, "limited": w.limited}
        return out

    # ------------------------------------------------------------------ lazo
    def step(self, now: float) -> None:
        """Un ciclo de control (lo llama el hilo; público para simulación)."""
        with self._lock:
            if now < self._brake_until:
                for w, e in zip(self.wheels, self.encoders):
                    if w.state != FALLO:
                        w.reset()
                        w.update(now, e.count, 0.0)     # mantiene la medida de velocidad al día
                for m in self.motors:
                    m.brake()
                return
            target = self._target
            if now - self._t_cmd > self.cfg.control.cmd_timeout_s:
                target = (0.0, 0.0)                     # watchdog
            if self.fault:
                target = (0.0, 0.0)
            pivot = target[0] * target[1] < 0          # ruedas en sentidos opuestos
            us = [w.update(now, e.count, t, pivot)
                  for w, e, t in zip(self.wheels, self.encoders, target)]
            faults = [w.fault for w in self.wheels if w.state == FALLO]
            if faults and not self.fault:
                self.fault = faults[0]
                for w in self.wheels:
                    if w.state != FALLO:
                        w._trip(self.fault)
                us = [0.0, 0.0]
            for m, u in zip(self.motors, us):
                m.set(u)
        if self.on_cycle:
            self.on_cycle(self.status())

    def _loop(self) -> None:
        period = 1.0 / self.cfg.control.rate_hz
        nxt = time.monotonic()
        try:
            while self._running:
                self.step(time.monotonic())
                nxt += period
                delay = nxt - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                else:
                    nxt = time.monotonic()      # vamos tarde: no acumular retraso
        finally:
            for m in self.motors:
                m.coast()

    def start(self) -> "Drive":
        if not self._running:
            self._running = True
            self._t_cmd = time.monotonic()
            self._thread = threading.Thread(target=self._loop, name="drive", daemon=True)
            self._thread.start()
        return self

    def close(self) -> None:
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)
        for m in self.motors:
            m.close()
        for e in self.encoders:
            e.close()

    def __enter__(self):
        return self.start()

    def __exit__(self, *exc):
        self.close()
