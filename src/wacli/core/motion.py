"""Movimientos con objetivo, encima del control de velocidad de las ruedas (drive.py).

    from wacli.core.drive import Drive
    from wacli.core.motion import move_straight, turn

    with Drive() as robot:
        move_straight(robot, 300, 120)    # 300 mm hacia delante a 120 mm/s, recto
        turn(robot, 90, 90)               # 90° a la izquierda (+) a 90 °/s, sobre sí mismo

Cómo se mantiene la trayectoria (solo con encoders):
- Recto: el rumbo del robot es proporcional a la diferencia entre lo que ha avanzado
  cada rueda (sR − sL). Un PI sobre esa diferencia frena la rueda que va por delante y
  acelera la otra, así que cualquier desvío se corrige en cuanto aparece y no se acumula.
- Giro: el ángulo girado es θ = (sR − sL) / vía. Un perfil de velocidad angular frena
  al acercarse al objetivo; si se pasa, corrige hacia atrás. Otro lazo mantiene
  (sL + sR) / 2 ≈ 0 para que gire sobre su centro sin desplazarse.

Límite: los encoders miden las RUEDAS. Si una rueda patina, el robot gira y los encoders
no lo ven. El ángulo real también depende de la vía (track_mm) y la distancia del CPR.
"""
import math
import time


def _clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


class HeadingHold:
    """Mantiene el rumbo en línea recta: PID sobre e = sR − sL (mm que la rueda derecha lleva de
    ventaja). Devuelve la corrección en mm/s que se resta a la derecha y se suma a la izquierda."""

    def __init__(self, kp=2.0, ki=0.4, kd=0.6, max_corr=60.0):
        self.kp, self.ki, self.kd, self.max_corr = kp, ki, kd, max_corr
        self.i = 0.0
        self._e_prev = None
        self._de = 0.0
        self.e = 0.0

    def correction(self, sL, sR, dt):
        e = sR - sL                     # e > 0 -> la derecha va por delante -> se desvía a la izquierda
        self.e = e
        lim = self.max_corr / max(self.ki, 1e-9)
        self.i = _clamp(self.i + e * dt, -lim, lim)
        # Derivada filtrada: frena la corrección cuando el rumbo ya está volviendo (evita oscilar,
        # porque cada rueda tarda ~0,5 s en cambiar de velocidad)
        if self._e_prev is not None and dt > 0:
            self._de = 0.7 * self._de + 0.3 * (e - self._e_prev) / dt
        self._e_prev = e
        return _clamp(self.kp * e + self.ki * self.i + self.kd * self._de,
                      -self.max_corr, self.max_corr)


class StraightController:
    """Avanza `distance_mm` (negativo = atrás) a `speed_mm_s`, manteniendo el rumbo."""

    def __init__(self, distance_mm, speed_mm_s, v_min=50.0, decel=150.0,
                 kp_h=2.0, ki_h=0.4, kd_h=0.6, max_corr=60.0, tol_mm=3.0):
        self.dist = float(distance_mm)
        self.dir = 1.0 if distance_mm >= 0 else -1.0
        self.speed = abs(float(speed_mm_s))
        self.v_min, self.decel, self.tol = v_min, decel, tol_mm
        self.heading = HeadingHold(kp_h, ki_h, kd_h, max_corr)
        self.traveled = 0.0

    @property
    def heading_err_mm(self):
        return self.heading.e

    def update(self, sL, sR, dt):
        """sL, sR: mm recorridos por cada rueda desde el inicio. Devuelve (vL, vR, terminado)."""
        self.traveled = (sL + sR) / 2
        remaining = self.dir * (self.dist - self.traveled)
        if remaining <= self.tol:
            return 0.0, 0.0, True
        # Perfil: velocidad pedida, frenando al acercarse (v² = 2·a·d), nunca por debajo de v_min
        v = min(self.speed, math.sqrt(2 * self.decel * remaining))
        v = max(v, self.v_min) * self.dir
        corr = self.heading.correction(sL, sR, dt)
        return v + corr, v - corr, False


class ApproachController:
    """Avanza recto hasta que un obstáculo quede a `target_cm` del sensor más cercano.

    Estrategia con dos Sharp (paralelos, separados 56 mm, cada uno con su cono):
    - Se usa la distancia MÍNIMA de los dos, no la media: si el objeto es pequeño y solo lo ve
      un sensor, el otro marca "lejos" y la media diría que hay más sitio del que hay.
    - Frena con un perfil v² = 2·a·d sobre lo que falta y para un poco antes, porque entre la
      lectura del Sharp (~40 ms + mediana) y el freno el robot todavía avanza.
    - Si ya está más cerca que el objetivo, retrocede despacio hasta él.
    - Si recorre `max_mm` sin encontrar nada, se detiene (no hay obstáculo a la vista).
    - El rumbo se mantiene con los encoders (HeadingHold), como en StraightController.
    """

    def __init__(self, target_cm=8.0, speed_mm_s=120.0, v_min=50.0, decel=150.0,
                 max_mm=450.0, tol_mm=4.0, lag_s=0.08, brake_decel=400.0):
        self.target = target_cm
        self.speed, self.v_min, self.decel = abs(speed_mm_s), v_min, decel
        self.max_mm, self.tol, self.lag = max_mm, tol_mm, lag_s
        self.brake_decel = brake_decel
        self.v_meas = 0.0                 # velocidad REAL (encoders), no la pedida
        self._trav_prev = None
        self.heading = HeadingHold()
        self.reason = None             # "OBJETIVO" | "MAX_DISTANCIA"
        self.d_cm = math.inf
        self.traveled = 0.0
        self._v = 0.0

    def update(self, sL, sR, dt, dist_cm):
        """dist_cm: distancia al obstáculo (mínimo de los dos Sharp, inf = nada)."""
        self.traveled = (sL + sR) / 2
        self.d_cm = dist_cm
        if self._trav_prev is not None and dt > 0:
            self.v_meas = 0.7 * self.v_meas + 0.3 * (self.traveled - self._trav_prev) / dt
        self._trav_prev = self.traveled
        if abs(self.traveled) >= self.max_mm:
            self.reason = "MAX_DISTANCIA"
            return 0.0, 0.0, True
        rem = (dist_cm - self.target) * 10.0          # mm que faltan (negativo: demasiado cerca)
        # Parada anticipada con la velocidad REAL (el lazo de velocidad va por detrás de la
        # pedida): lo que avanza durante el retraso del sensor + lo que avanza frenando
        v = abs(self.v_meas)
        if abs(rem) <= self.tol + v * self.lag + v * v / (2 * self.brake_decel):
            self.reason = "OBJETIVO"
            return 0.0, 0.0, True
        if rem > 0:
            v = self.speed if math.isinf(rem) else min(self.speed, math.sqrt(2 * self.decel * rem))
            v = max(v, self.v_min)
        else:
            v = -self.v_min                            # demasiado cerca: atrás despacio
        self._v = v
        corr = self.heading.correction(sL, sR, dt)
        return v + corr, v - corr, False


class TurnController:
    """Gira `angle_deg` (+ = izquierda, antihorario visto desde arriba) sobre sí mismo."""

    def __init__(self, angle_deg, speed_deg_s, track_mm, v_min=50.0, ang_decel_deg_s2=200.0,
                 k_center=2.0, tol_deg=1.5, t_coast=0.15):
        self.target = math.radians(angle_deg)
        self.dir = 1.0 if angle_deg >= 0 else -1.0
        self.w_max = math.radians(abs(speed_deg_s))
        self.half = track_mm / 2
        self.w_min = v_min / self.half                  # una rueda a v_min
        self.alpha = math.radians(ang_decel_deg_s2)
        self.k_center, self.tol = k_center, math.radians(tol_deg)
        self.t_coast = t_coast
        self.angle = 0.0
        self.rate = 0.0                                   # velocidad de giro medida (rad/s)
        self.drift_mm = 0.0

    def update(self, sL, sR, dt):
        prev = self.angle
        self.angle = (sR - sL) / (2 * self.half)
        if dt > 0:
            self.rate = 0.6 * self.rate + 0.4 * (self.angle - prev) / dt
        rem = self.target - self.angle
        if abs(rem) <= self.tol:
            return 0.0, 0.0, True
        # Parada anticipada: con la inercia seguirá girando ~rate·t_coast después del freno
        if self.rate * rem > 0 and abs(rem) <= abs(self.rate) * self.t_coast + self.tol:
            return 0.0, 0.0, True
        d = 1.0 if rem > 0 else -1.0                      # si se pasa, d cambia y corrige hacia atrás
        w = min(self.w_max, math.sqrt(2 * self.alpha * abs(rem)))
        w = d * max(w, self.w_min)
        # Mantener el centro quieto: (sL + sR)/2 debe seguir en 0
        self.drift_mm = (sL + sR) / 2
        c = _clamp(-self.k_center * self.drift_mm, -30.0, 30.0)
        return -w * self.half + c, w * self.half + c, False


def _run(drive, ctrl, timeout_s, brake_s, on_tick=None, sense=None):
    mpc = drive.cfg.mm_per_count
    cL0, cR0 = drive.encoders[0].count, drive.encoders[1].count
    period = 1.0 / drive.cfg.control.rate_hz
    t_start = t_prev = time.monotonic()
    result = "OK"
    while True:
        now = time.monotonic()
        dt = now - t_prev
        t_prev = now
        sL = (drive.encoders[0].count - cL0) * mpc
        sR = (drive.encoders[1].count - cR0) * mpc
        if sense is None:
            vL, vR, done = ctrl.update(sL, sR, dt)
        else:
            vL, vR, done = ctrl.update(sL, sR, dt, sense())
        if done:
            break
        if drive.fault:
            result = drive.fault
            break
        if now - t_start > timeout_s:
            result = "TIMEOUT"
            break
        drive.set_wheel_speeds(vL, vR)
        if on_tick:
            on_tick(now - t_start, sL, sR, vL, vR, ctrl)
        time.sleep(period)
    drive.brake(brake_s)                 # freno activo para no seguir por inercia
    time.sleep(brake_s + 0.1)
    sL = (drive.encoders[0].count - cL0) * mpc
    sR = (drive.encoders[1].count - cR0) * mpc
    return result, sL, sR


def move_straight(drive, distance_mm, speed_mm_s=120.0, timeout_s=None, on_tick=None) -> dict:
    """Avanza en línea recta `distance_mm` (negativo = atrás) corrigiendo el rumbo con los encoders."""
    c = drive.cfg.control
    ctrl = StraightController(distance_mm, speed_mm_s, v_min=c.v_min_mm_s)
    timeout_s = timeout_s or 3.0 + 2.5 * abs(distance_mm) / max(abs(speed_mm_s), 1.0)
    result, sL, sR = _run(drive, ctrl, timeout_s, 0.15, on_tick)
    track = drive.cfg.track_mm
    return {"result": result, "distance_mm": (sL + sR) / 2, "left_mm": sL, "right_mm": sR,
            "heading_deg": math.degrees((sR - sL) / track)}


def turn(drive, angle_deg, speed_deg_s=90.0, timeout_s=None, on_tick=None, max_tries=4) -> dict:
    """Gira `angle_deg` sobre sí mismo (+ = izquierda). Si al parar queda fuera de la
    tolerancia (por la inercia), repite la corrección hasta `max_tries` veces.

    Girar sobre sí mismo necesita casi el 100 % de PWM: si se clava a mitad (ATASCO), se
    limpia el fallo y se reintenta mientras el intento anterior haya avanzado algo. Si un
    reintento no avanza nada, devuelve "OK_APROX" (a menos de 5 grados) o "ATASCO"."""
    c = drive.cfg.control
    track = drive.cfg.track_mm
    done_deg, tries, result = 0.0, 0, "OK"
    steps = []
    while tries < max_tries:
        ctrl = TurnController(angle_deg - done_deg, speed_deg_s, track, v_min=c.v_min_mm_s)
        if abs(ctrl.target) <= ctrl.tol:
            break
        tries += 1
        t_out = timeout_s or 3.0 + 3.0 * abs(angle_deg - done_deg) / max(abs(speed_deg_s), 1.0)
        result, sL, sR = _run(drive, ctrl, t_out, 0.15, on_tick)
        step = math.degrees((sR - sL) / track)
        steps.append(round(step, 1))
        done_deg += step
        if result == "ATASCO":
            # Al límite de fuerza: si se clava a mitad, un nuevo empujón suele despegarlo.
            # Se reintenta mientras el intento haya avanzado algo.
            drive.clear_fault()
            if abs(step) < 0.5 and tries > 1:
                result = "OK_APROX" if abs(angle_deg - done_deg) <= 5.0 else "ATASCO"
                break
            result = "OK"
            time.sleep(0.2)
            continue
        if result != "OK":
            break
    return {"result": result, "angle_deg": done_deg, "error_deg": angle_deg - done_deg,
            "tries": tries, "steps": steps}


def approach(drive, sharps, target_cm=8.0, speed_mm_s=120.0, max_mm=450.0, on_tick=None) -> dict:
    """Avanza recto hasta tener un obstáculo a `target_cm` (del sensor que lo vea más cerca).
    `sharps`: objeto con read_cm() -> (cm_izq, cm_der), p. ej. hal.pi_sharp.SharpPair."""
    c = drive.cfg.control
    ctrl = ApproachController(target_cm, speed_mm_s, v_min=c.v_min_mm_s, max_mm=max_mm)
    last = {"izq": math.inf, "der": math.inf}

    def sense():
        izq, der = sharps.read_cm()
        last["izq"], last["der"] = izq, der
        return min(izq, der)

    timeout_s = 4.0 + 2.5 * max_mm / max(abs(speed_mm_s), 1.0)
    result, sL, sR = _run(drive, ctrl, timeout_s, 0.15, on_tick, sense)
    final = [sharps.read_cm() for _ in range(5)]          # distancia final, ya parado
    izq = sorted(f[0] for f in final)[2]
    der = sorted(f[1] for f in final)[2]
    return {"result": result if result != "OK" else ctrl.reason, "distance_mm": (sL + sR) / 2,
            "heading_deg": math.degrees((sR - sL) / drive.cfg.track_mm),
            "final_cm": min(izq, der), "final_izq_cm": izq, "final_der_cm": der}
