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
                 max_mm=450.0, tol_mm=4.0, lag_s=0.10, brake_decel=340.0, valid_cm=None):
        self.target = target_cm
        self.valid_cm = valid_cm
        self._sensor_hist = ([], [])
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

    CONFIRM_N = 4          # lecturas seguidas que deben ver algo para fiarse
    CONFIRM_SPREAD = 4.0   # cm: y deben coincidir entre sí

    def update(self, sL, sR, dt, dist_cm):
        """dist_cm: distancia al obstáculo (mínimo de los dos Sharp, inf = nada).

        Una lectura suelta sólo hace FRENAR (por seguridad). Para PARARSE hace falta que
        las últimas CONFIRM_N lecturas vean algo y coincidan: una falsa no provoca un giro."""
        self.traveled = (sL + sR) / 2
        hist = self._hist = (getattr(self, "_hist", []) + [dist_cm])[-self.CONFIRM_N:]
        fin = [d for d in hist if not math.isinf(d)]
        confirmed = (len(fin) == self.CONFIRM_N and max(fin) - min(fin) <= self.CONFIRM_SPREAD)
        # Para frenar basta la lectura más cercana reciente; para parar, la confirmada (mediana)
        cand = min(fin) if fin else math.inf
        dist_cm = sorted(fin)[len(fin) // 2] if confirmed else cand
        self.d_cm = dist_cm
        self.confirmed = confirmed
        if self._trav_prev is not None and dt > 0:
            self.v_meas = 0.7 * self.v_meas + 0.3 * (self.traveled - self._trav_prev) / dt
        self._trav_prev = self.traveled
        if abs(self.traveled) >= self.max_mm:
            self.reason = "MAX_DISTANCIA"
            return 0.0, 0.0, True
        if self.valid_cm is not None:
            return self._update_valid(sL, sR, dt, hist, cand)
        rem = (dist_cm - self.target) * 10.0          # mm que faltan (negativo: demasiado cerca)
        # Parada anticipada con la velocidad REAL (el lazo de velocidad va por detrás de la
        # pedida): lo que avanza durante el retraso del sensor + lo que avanza frenando
        v = abs(self.v_meas)
        if confirmed and abs(rem) <= self.tol + v * self.lag + v * v / (2 * self.brake_decel):
            self.reason = "OBJETIVO"
            return 0.0, 0.0, True
        if not confirmed and rem <= 0:
            rem = 10.0                                 # algo muy cerca sin confirmar: despacio
        if not confirmed and not math.isinf(rem):
            # sin confirmar no retrocede ni se fía: frena según la lectura, sigue despacio
            v = max(min(self.speed, math.sqrt(2 * self.decel * max(rem, 0.0))), self.v_min + 30.0)
            self._v = v
            lim = v - self.v_min
            corr = _clamp(self.heading.correction(sL, sR, dt), -lim, lim)
            return v + corr, v - corr, False
        if rem > 0:
            v = self.speed if math.isinf(rem) else min(self.speed, math.sqrt(2 * self.decel * rem))
            v = max(v, self.v_min + 30.0)
        else:
            v = -(self.v_min + 30.0)                   # demasiado cerca: atrás despacio
        self._v = v
        # La corrección de rumbo no puede bajar ninguna rueda de v_min: a poca velocidad una
        # corrección de ±60 dejaba una rueda a ~0 (o hacia atrás), se clavaba y saltaba ATASCO.
        lim = abs(v) - self.v_min
        corr = _clamp(self.heading.correction(sL, sR, dt), -lim, lim)
        return v + corr, v - corr, False

    NEAR_N = 3             # modo valid_cm: lecturas seguidas cerca para dar el obstáculo por válido
    NEAR_SPREAD = 2.0

    def _update_valid(self, sL, sR, dt, hist, cand):
        """Modo `valid_cm` (idea 1): las lecturas lejanas sólo FRENAN; sólo se PARA cuando las
        NEAR_N últimas de un mismo sensor están todas a < valid_cm y coinciden. En el pasillo
        (5 m sin obstáculos) esta regla no dio ningún falso; con obstáculo real a <= 8 cm
        confirma el 100 % de las veces."""
        near = [s for s in self._sensor_hist if len(s) >= self.NEAR_N]
        for s in near:
            w = s[-self.NEAR_N:]
            if all(d < self.valid_cm for d in w) and max(w) - min(w) <= self.NEAR_SPREAD:
                self.reason = "OBJETIVO"
                self.d_cm = sorted(w)[1]
                return 0.0, 0.0, True
        if math.isinf(cand):
            v = self.speed
        else:
            rem = max((cand - self.target) * 10.0, 0.0)
            v = max(min(self.speed, math.sqrt(2 * self.decel * rem)), self.v_min + 30.0)
        self._v = v
        lim = v - self.v_min
        corr = _clamp(self.heading.correction(sL, sR, dt), -lim, lim)
        return v + corr, v - corr, False

    def feed_sensors(self, izq, der):
        """Modo valid_cm: historial por sensor (la regla exige que sea el MISMO sensor)."""
        for s, d in zip(self._sensor_hist, (izq, der)):
            s.append(d)
            del s[:-self.NEAR_N]


class TurnController:
    """Gira `angle_deg` (+ = izquierda, antihorario visto desde arriba) sobre sí mismo."""

    def __init__(self, angle_deg, speed_deg_s, track_mm, v_min=50.0, ang_decel_deg_s2=200.0,
                 k_center=5.0, tol_deg=1.5, t_coast=0.12, center_max=60.0):
        self.target = math.radians(angle_deg)
        self.dir = 1.0 if angle_deg >= 0 else -1.0
        self.w_max = math.radians(abs(speed_deg_s))
        self.half = track_mm / 2
        self.w_min = v_min / self.half                  # una rueda a v_min
        self.alpha = math.radians(ang_decel_deg_s2)
        self.k_center, self.tol = k_center, math.radians(tol_deg)
        # t_coast: cuánto sigue girando tras el freno. 0,15 s era para 90 °/s; a 60 °/s el primer
        # intento se quedaba ~2-3° corto (24 giros, 2026-12-03) y hacía falta corregir 2-3 veces.
        self.t_coast = t_coast
        # Patrulla 2026-12-03 (20 giros de -90°): con k_center=2 y límite ±30 mm/s la rueda
        # izquierda hacía 98 mm y la derecha 68 (teórico 89 cada una): el centro se movía
        # 15 mm de media (hasta 38) y el giro real variaba aunque el de los encoders cuadrase.
        self.center_max = center_max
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
        # Límite según la velocidad de giro: que ninguna rueda quede casi parada (se clavaría)
        lim = min(self.center_max, max(abs(w) * self.half - 30.0, 10.0))
        c = _clamp(-self.k_center * self.drift_mm, -lim, lim)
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


def turn(drive, angle_deg, speed_deg_s=90.0, timeout_s=None, on_tick=None, max_tries=4,
         tol_deg=1.5) -> dict:
    """Gira `angle_deg` sobre sí mismo (+ = izquierda). Si al parar queda fuera de la
    tolerancia `tol_deg` (por la inercia), repite la corrección hasta `max_tries` veces.

    Girar sobre sí mismo necesita casi el 100 % de PWM: si se clava a mitad (ATASCO), se
    limpia el fallo y se reintenta mientras el intento anterior haya avanzado algo. Si un
    reintento no avanza nada, devuelve "OK_APROX" (a menos de 5 grados) o "ATASCO"."""
    c = drive.cfg.control
    track = drive.cfg.track_for(angle_deg)       # vía del lado al que se gira
    done_deg, tries, result = 0.0, 0, "OK"
    steps = []
    while tries < max_tries:
        ctrl = TurnController(angle_deg - done_deg, speed_deg_s, track,
                              v_min=max(c.v_min_mm_s, c.pivot_v_min_mm_s), tol_deg=tol_deg)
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


def approach(drive, sharps, target_cm=8.0, speed_mm_s=120.0, max_mm=450.0, on_tick=None,
             valid_cm=None) -> dict:
    """Avanza recto hasta tener un obstáculo a `target_cm` (del sensor que lo vea más cerca).
    `sharps`: objeto con read_cm() -> (cm_izq, cm_der), p. ej. hal.pi_sharp.SharpPair.
    valid_cm: si se da, sólo para cuando un mismo sensor confirma el obstáculo a < valid_cm
    (ver ApproachController._update_valid); las lecturas lejanas sólo frenan."""
    c = drive.cfg.control
    ctrl = ApproachController(target_cm, speed_mm_s, v_min=c.v_min_mm_s, max_mm=max_mm,
                              valid_cm=valid_cm)
    last = {"izq": math.inf, "der": math.inf}
    if hasattr(sharps, "reset"):
        sharps.reset()                    # que el filtro no arrastre lo visto antes del giro

    def sense():
        izq, der = sharps.read_cm()
        last["izq"], last["der"] = izq, der
        ctrl.feed_sensors(izq, der)
        return min(izq, der)

    timeout_s = 4.0 + 2.5 * max_mm / max(abs(speed_mm_s), 1.0)
    result, sL, sR = _run(drive, ctrl, timeout_s, 0.15, on_tick, sense)
    final = [sharps.read_cm() for _ in range(5)]          # distancia final, ya parado
    izq = sorted(f[0] for f in final)[2]
    der = sorted(f[1] for f in final)[2]
    return {"result": result if result != "OK" else ctrl.reason, "distance_mm": (sL + sR) / 2,
            "heading_deg": math.degrees((sR - sL) / drive.cfg.track_mm),
            "final_cm": min(izq, der), "final_izq_cm": izq, "final_der_cm": der}


def wait_stopped(drive, still_s=0.15, timeout_s=1.5) -> bool:
    """Espera a que las dos ruedas estén quietas de verdad (los encoders no cambian
    durante `still_s`). Hace falta antes de girar: si el robot aún rueda por inercia,
    ese avance se mezcla con el giro y lo descuadra. Devuelve False si no se para a tiempo."""
    drive.stop()
    t0 = time.monotonic()
    last = (drive.encoders[0].count, drive.encoders[1].count)
    t_still = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        time.sleep(0.02)
        drive.stop()                       # mantiene viva la orden (watchdog)
        now = (drive.encoders[0].count, drive.encoders[1].count)
        if now != last:
            last, t_still = now, time.monotonic()
        elif time.monotonic() - t_still >= still_s:
            return True
    return False


def confirm_static(sharps, max_cm, n=10, need=7):
    """Con el robot quieto (el Sharp no falla parado): n lecturas; obstáculo real si al
    menos `need` ven algo y su mediana está a <= max_cm. Devuelve (ok, mediana_cm, vistos)."""
    if hasattr(sharps, "reset"):
        sharps.reset()
    vals = []
    for _ in range(n):
        vals.append(min(sharps.read_cm()))
        time.sleep(0.02)
    fin = sorted(v for v in vals if not math.isinf(v))
    med = fin[len(fin) // 2] if fin else math.inf
    return len(fin) >= need and med <= max_cm, med, len(fin)


TURN_SPEED = 60.0   # °/s. A 90 °/s se pasaba y derrapaba más (patrulla 2026-12-03)


def turn_safe(drive, angle_deg, speed_deg_s=TURN_SPEED, backoff_mm=50.0, max_recoveries=2,
              on_step=None, tol_deg=1.5, max_tries=4) -> dict:
    """Giro con recuperación: si se atasca (las ruedas no avanzan, p. ej. tocando un
    obstáculo), limpia el fallo, RETROCEDE `backoff_mm` y gira lo que falta. Hasta
    `max_recoveries` veces. Si aun así no lo completa devuelve el resultado de fallo: quien
    llama NO debe seguir como si hubiera girado.
    `tol_deg` y `max_tries` se pasan a turn() (precisión y correcciones de cada giro).
    Devuelve el dict de turn() con el ángulo total, más "recuperaciones" y "retrocedido_mm"."""
    total, pasos, intentos, retro = 0.0, [], 0, 0.0
    g = None
    for rec in range(max_recoveries + 1):
        if rec and abs(angle_deg - total) <= tol_deg:
            break
        g = turn(drive, angle_deg - total, speed_deg_s, max_tries=max_tries, tol_deg=tol_deg)
        wait_stopped(drive)
        total += g["angle_deg"]
        pasos += g["steps"]
        intentos += g["tries"]
        if on_step:
            on_step(rec, g)
        if g["result"].startswith("OK") or rec == max_recoveries:
            break
        drive.clear_fault()
        r = move_straight(drive, -backoff_mm, 100.0)
        wait_stopped(drive)
        drive.clear_fault()
        retro += r["distance_mm"]
    tol = max(2.0, tol_deg)
    result = g["result"] if abs(angle_deg - total) > tol else (
        "OK" if g["result"].startswith("OK") else "OK_APROX")
    return {"result": result, "angle_deg": total, "error_deg": angle_deg - total,
            "tries": intentos, "steps": pasos, "recuperaciones": rec, "retrocedido_mm": retro}


def explore(drive, sharps, target_cm=8.0, speed_mm_s=150.0, turn_deg=90.0, turn_speed=TURN_SPEED,
            max_mm=1500.0, max_obstacles=4, backoff_mm=30.0, on_event=None,
            valid_cm=None) -> list:
    """Avanza hasta un obstáculo a `target_cm`, se para del todo, gira `turn_deg`
    (+ = izquierda) y sigue. Termina tras `max_obstacles` obstáculos, si recorre `max_mm`
    sin ver nada o si una rueda falla (ATASCO / DIRECCION: las ruedas no avanzan).
    Devuelve la lista de eventos (dicts)."""
    events = []

    def log(ev):
        events.append(ev)
        if on_event:
            on_event(ev)

    for n in range(1, max_obstacles + 1):
        for _falsas in range(6):
            r = approach(drive, sharps, target_cm, speed_mm_s, max_mm, valid_cm=valid_cm)
            quieto = wait_stopped(drive)
            ok, med, vistos = (confirm_static(sharps, target_cm + 5.0)
                               if r["result"] == "OBJETIVO" else (False, math.inf, 0))
            log({"n": n, "tipo": "avance", "quieto": quieto, "confirmado": ok,
                 "estatico_cm": med, "estatico_vistos": vistos, **r})
            if r["result"] != "OBJETIVO" or ok:
                break                      # obstáculo real, o fin (nada a la vista / fallo)
            # Falsa alarma: parado no ve nada cerca -> seguir avanzando sin girar
        if r["result"] != "OBJETIVO" or not ok:
            break                          # no encontró obstáculo o las ruedas fallaron
        # Retroceder un poco antes de girar: deja la rueda loca orientada a favor y da
        # margen con el obstáculo. Girar justo después de avanzar se clavaba (rueda loca
        # cruzada + giro sobre sí mismo al límite de fuerza del L298N).
        move_straight(drive, -backoff_mm, 100.0)
        wait_stopped(drive)
        g = turn_safe(drive, turn_deg, turn_speed)   # si se atasca: retrocede y sigue girando
        quieto = wait_stopped(drive)
        log({"n": n, "tipo": "giro", "quieto": quieto, "intento": g["recuperaciones"] + 1, **g})
        if not g["result"].startswith("OK"):
            break                          # no ha podido girar: no seguir como si lo hubiera hecho
    return events
