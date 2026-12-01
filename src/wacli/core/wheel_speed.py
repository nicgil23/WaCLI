"""Control de velocidad en lazo cerrado de UNA rueda (sin hardware: probado en simulación).

Estructura (la habitual en robots pequeños con motores DC con reductora):

    u = feedforward(v_ref) + PI(v_ref - v_medida)

1. Rampa de la referencia: la velocidad pedida se alcanza con aceleración
   limitada (sin picos de corriente que reinicien la Pi ni golpes a los engranajes).
2. Feedforward con compensación de rozamiento: en marcha, u = u_kinetic + kv·|v|.
   El PWM que se pierde en rozamiento se manda directamente, y el PI solo
   corrige lo que el modelo no sabe (peso, pendiente, pilas bajando).
3. PI con anti-windup: el integral solo acumula si la salida no está saturada,
   y tiene un tope. Así compensa la carga sin pasarse al soltarla.
4. Rozamiento estático (arranque): una rueda parada necesita más PWM para
   empezar a girar (u_static) que para seguir girando (u_kinetic). Si la rueda
   debe moverse y los encoders dicen que no se mueve, el controlador entra en
   ARRANQUE: aplica u_static y lo va subiendo poco a poco hasta que la rueda
   se despega. En cuanto se mueve vuelve a MARCHA con el PWM normal. Es el
   "empujón" automático, pero con dos diferencias: depende de lo que miden los
   encoders (no de un temporizador) y solo dura lo justo.
5. Velocidad mínima: por debajo de v_min_mm_s el motor no puede girar de forma
   continua (avanza a tirones). Una orden menor, pero no nula, se eleva a
   v_min_mm_s y se avisa con `limited = True`. Una orden 0 siempre para.
6. Protecciones: ATASCO si con PWM suficiente no llega ni una cuenta en
   stall_time_s, y DIRECCION si la rueda gira al revés de lo mandado (motor o
   encoder con la inversión mal puesta: el lazo se volvería inestable).
"""
from collections import deque
from dataclasses import replace
import math

from wacli.config import ControlConfig, FrictionConfig

PARADO = "PARADO"
ARRANQUE = "ARRANQUE"
MARCHA = "MARCHA"
FALLO = "FALLO"


def _clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


class WheelSpeedController:
    def __init__(self, forward: FrictionConfig, backward: FrictionConfig,
                 ctrl: ControlConfig, mm_per_count: float):
        self.fwd, self.bwd, self.c = forward, backward, ctrl
        self.mm_per_count = mm_per_count
        self.reset()

    def reset(self) -> None:
        """Vuelve a PARADO y borra fallos e integral."""
        self.state = PARADO
        self.fault = None          # None | "ATASCO" | "DIRECCION"
        self.v_ref = 0.0           # referencia tras la rampa (mm/s)
        self.v_cmd = 0.0           # referencia aplicada (tras velocidad mínima)
        self.v_meas = 0.0          # velocidad medida (mm/s)
        self.u = 0.0               # PWM aplicado [-1, 1]
        self.limited = False       # la orden se ha subido a v_min_mm_s
        self.integral = 0.0
        self._kick = 0.0
        self._kick_count0 = 0
        self._t_quiet = 0.0
        self._t_no_ticks = 0.0
        self._t_mismatch = 0.0
        self._hist = deque()
        self._t_prev = None
        self._count_prev = None

    # ------------------------------------------------------------------ medida
    def _measure(self, t: float, count: int) -> float:
        h = self._hist
        h.append((t, count))
        while len(h) > 2 and t - h[1][0] >= self.c.speed_window_s:
            h.popleft()
        t0, c0 = h[0]
        return (count - c0) * self.mm_per_count / (t - t0) if t > t0 else 0.0

    # ------------------------------------------------------------------ lazo
    def update(self, t: float, count: int, target_mm_s: float, pivot: bool = False) -> float:
        """Un ciclo del lazo. t en s (monotónico), count = cuentas del encoder
        (+ = hacia delante), target en mm/s. Devuelve el PWM a aplicar [-1, 1].
        pivot=True: el robot gira sobre sí mismo; el rozamiento en marcha es mucho mayor."""
        c = self.c
        dt = 0.0 if self._t_prev is None else t - self._t_prev
        self._t_prev = t
        ticked = self._count_prev is not None and count != self._count_prev
        self._count_prev = count
        self.v_meas = self._measure(t, count)

        if self.state == FALLO:
            self.u = 0.0
            return 0.0

        # 1. Rampa de la referencia
        step = c.accel_mm_s2 * dt
        self.v_ref += _clamp(target_mm_s - self.v_ref, -step, step)
        if target_mm_s == 0 and abs(self.v_ref) < c.v_min_mm_s:
            self.v_ref = 0.0
        if self.v_ref == 0.0:
            return self._idle()

        # 5. Velocidad mínima controlable
        d = 1.0 if self.v_ref > 0 else -1.0
        self.limited = abs(self.v_ref) < c.v_min_mm_s
        self.v_cmd = d * c.v_min_mm_s if self.limited else self.v_ref
        fr = self.fwd if d > 0 else self.bwd
        if pivot and fr.u_kinetic < c.pivot_u_kinetic:
            fr = replace(fr, u_kinetic=c.pivot_u_kinetic)
        moving = d * self.v_meas > c.moving_mm_s

        # 6. Protecciones (con el PWM del ciclo anterior, que es el que ha actuado)
        pushing = d * self.u >= fr.u_kinetic
        backwards = -d * self.v_meas > c.moving_mm_s
        self._t_mismatch = self._t_mismatch + dt if (pushing and backwards) else 0.0
        if self._t_mismatch > c.mismatch_time_s:
            return self._trip("DIRECCION")
        self._t_no_ticks = 0.0 if (ticked or not pushing) else self._t_no_ticks + dt
        if self._t_no_ticks > c.stall_time_s:
            return self._trip("ATASCO")

        # 4. Máquina de estados de arranque
        if self.state == MARCHA:
            self._t_quiet = 0.0 if moving else self._t_quiet + dt
            if self._t_quiet > c.stopped_time_s:
                self.state = PARADO          # se ha quedado clavada: nuevo arranque
        if self.state == ARRANQUE:
            # Despegue detectado por cuentas, no por la velocidad filtrada (que va con
            # retraso): así se baja el PWM de arranque antes de que la rueda se embale.
            moving = d * (count - self._kick_count0) >= c.breakaway_counts
        if self.state in (PARADO, ARRANQUE):
            if moving:
                self.state = MARCHA
                self.integral = 0.0
                self._t_quiet = 0.0
            else:
                if self.state == PARADO:
                    self.state = ARRANQUE
                    self._kick = fr.u_static
                    self._kick_count0 = count
                else:
                    self._kick = min(self._kick + c.kick_rate_per_s * dt, c.u_kick_max)
                self.u = d * self._kick
                return self.u

        # 2 + 3. Feedforward + PI con anti-windup
        ff = d * (fr.u_kinetic + fr.kv * abs(self.v_cmd))
        e = self.v_cmd - self.v_meas
        i_cap = c.i_max / c.ki if c.ki else 0.0
        trial = _clamp(self.integral + e * dt, -i_cap, i_cap)
        u_raw = ff + c.kp * e + c.ki * trial
        if abs(u_raw) <= c.u_max or (u_raw > 0) != (e > 0):
            self.integral = trial
        u = _clamp(ff + c.kp * e + c.ki * self.integral, -c.u_max, c.u_max)
        if d * u < 0:
            u = 0.0          # no invertir el motor para frenar: la rampa ya decelera
        self.u = u
        return u

    def _idle(self) -> float:
        self.state = PARADO
        self.v_cmd = 0.0
        self.limited = False
        self.integral = 0.0
        self._kick = 0.0
        self._t_quiet = self._t_no_ticks = self._t_mismatch = 0.0
        self.u = 0.0
        return 0.0

    def _trip(self, fault: str) -> float:
        self.state = FALLO
        self.fault = fault
        self.v_ref = self.v_cmd = 0.0
        self.u = 0.0
        return 0.0
