"""Odometría diferencial: pose (x, y, θ) del robot en el sistema global de la arena.

La pose es la del CENTRO DEL EJE de las ruedas (origen de docs/robot_parametros.md), en mm y
radianes, con θ = 0 hacia +X y ángulos positivos en sentido antihorario.

Se actualiza con las cuentas acumuladas de los encoders: lo normal es engancharla a
`Drive.on_cycle`, que se llama en cada ciclo del lazo de las ruedas (50 Hz), así que la pose
está al día durante cualquier movimiento (recto, giro, esquiva...), sin depender de quién mande.

    odo = Odometry(cfg, x0_mm, y0_mm, theta0_rad)
    odo.attach(robot)                   # robot = Drive ya arrancado
    x, y, th = odo.pose()

Distancias: los encoders dan "mm de encoder" (CPR provisional). La odometría los multiplica por
`cfg.distance_scale` (medido con cinta) para que la pose esté en mm REALES. El ángulo NO se
escala: la vía efectiva de los giros ya se calibró en mm de encoder.

Vía usada para el ángulo:
- Ruedas en sentidos opuestos (girar sobre sí mismo): la vía EFECTIVA calibrada de ese lado
  (cfg.track_for), la misma que usa motion.turn, así que un turn(90) suma ~90° aquí también.
- Ruedas en el mismo sentido (avance con correcciones): `track_arc_mm` (por defecto cfg.track_mm).
  En recto la diferencia entre ruedas es pequeña y este valor apenas influye.
"""
import math
import threading


def wrap(a):
    """Ángulo en (-π, π]."""
    return math.atan2(math.sin(a), math.cos(a))


class Odometry:
    def __init__(self, cfg, x_mm=0.0, y_mm=0.0, theta_rad=0.0, track_arc_mm=None, scale=None):
        self.cfg = cfg
        self.mpc = cfg.mm_per_count
        self.scale = scale if scale is not None else getattr(cfg, "distance_scale", 1.0)
        self.track_arc = track_arc_mm or cfg.track_mm
        self._lock = threading.Lock()
        self._prev = None
        self.x, self.y, self.th = float(x_mm), float(y_mm), float(theta_rad)
        self.dist_mm = 0.0              # recorrido total del centro del eje (para el registro)

    # ------------------------------------------------------------------ entrada
    def update_counts(self, count_l, count_r):
        """Integra desde la última llamada. Las cuentas son las acumuladas (QuadratureEncoder.count)."""
        with self._lock:
            if self._prev is None:
                self._prev = (count_l, count_r)
                return
            dL = (count_l - self._prev[0]) * self.mpc
            dR = (count_r - self._prev[1]) * self.mpc
            self._prev = (count_l, count_r)
            self._integrate(dL, dR)

    def _integrate(self, dL, dR):
        if dL == 0.0 and dR == 0.0:
            return
        if dL * dR < 0:                                   # pivotando
            track = self.cfg.track_for(1.0 if dR > dL else -1.0)
        else:
            track = self.track_arc
        d = self.scale * (dL + dR) / 2                  # mm reales
        dth = (dR - dL) / track                         # vía efectiva en mm de encoder
        mid = self.th + dth / 2                           # integración por el punto medio
        self.x += d * math.cos(mid)
        self.y += d * math.sin(mid)
        self.th = wrap(self.th + dth)
        self.dist_mm += abs(d)

    def attach(self, drive):
        """Engancha la odometría al lazo de las ruedas (se actualiza en cada ciclo)."""
        enc = drive.encoders
        self.update_counts(enc[0].count, enc[1].count)    # punto de partida
        prev_cb = drive.on_cycle

        def cb(status):
            self.update_counts(status["izq"]["count"], status["der"]["count"])
            if prev_cb:
                prev_cb(status)
        drive.on_cycle = cb
        return self

    # ------------------------------------------------------------------ salida
    def pose(self):
        with self._lock:
            return self.x, self.y, self.th

    def point(self, offset_mm):
        """Posición de un punto `offset_mm` por delante del eje (p. ej. el centro del robot)."""
        x, y, th = self.pose()
        return x + offset_mm * math.cos(th), y + offset_mm * math.sin(th)

    def set_pose(self, x_mm, y_mm, theta_rad):
        with self._lock:
            self.x, self.y, self.th = float(x_mm), float(y_mm), wrap(theta_rad)
