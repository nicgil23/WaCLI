"""Navegación por odometría para "En busca del tesoro" (lógica pura, sin hardware).

Estrategia (la de menos riesgo con este robot):
- Ir de punto a punto como "girar sobre sí mismo + avanzar recto": son los dos movimientos
  calibrados (motion.turn y la corrección de rumbo). Un arco continuo derrapa de forma
  menos predecible y la odometría lo sigue peor.
- Durante la recta, GoToController recalcula en cada ciclo, con la pose de la odometría, el
  rumbo hacia la meta y corrige poco a poco (ω = k·error). Si el error se hace grande (tras una
  esquiva o un empujón) pide REORIENTAR: parar y girar sobre sí mismo hacia la meta.
- La meta la alcanza un PUNTO DE REFERENCIA del robot (`offset_mm` por delante del eje: su
  centro geométrico), que es lo que mide el juez.
- Obstáculos: con los dos Sharp. Frena al acercarse y para a `stop_cm` si un mismo sensor lo
  confirma (ObstacleFilter). Un obstáculo más lejos que la meta se ignora.

Unidades: mm REALES y rad (la pose viene de la odometría ya escalada). Las velocidades de
rueda que devuelve GoToController van en mm/s DE ENCODER (lo que entiende Drive): las reales
se dividen por `scale` (cfg.distance_scale). Distancias de los Sharp en cm desde la lente.
"""
import math

from wacli.core.odometry import wrap

# Geometría (docs/robot_parametros.md)
LENS_X_MM = 161.5            # eje -> lente de los Sharp
LENS_Y_MM = 28.0             # cada Sharp a ±28 mm del centro (izquierdo +, derecho -)
CENTER_X_MM = 62.0           # eje -> centro de la base (x de -40 a +164)
FRONT_X_MM = 164.0           # eje -> frente del robot
HALF_WIDTH_MM = 75.0         # medio ancho por fuera de las ruedas (±74,5 mm)
GIRO_RADIO_MM = 172.0        # radio que barren las esquinas delanteras al girar sobre el eje
ARENA_MM = 3000.0            # arena de la normativa (300 x 300 cm)

# Casas: (x, y) en cm y θ en grados; destino = casa de la diagonal opuesta
CASAS = {1: (30.0, 30.0, 0.0), 2: (270.0, 30.0, 180.0), 3: (270.0, 270.0, 180.0), 4: (30.0, 270.0, 0.0)}
DESTINO = {1: 3, 2: 4, 3: 1, 4: 2}


def _clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def mision(equipo):
    """(salida (x_mm, y_mm, θ_rad) del punto de referencia, destino (x_mm, y_mm))."""
    xs, ys, ts = CASAS[equipo]
    xd, yd, _ = CASAS[DESTINO[equipo]]
    return (xs * 10, ys * 10, math.radians(ts)), (xd * 10, yd * 10)


def axle_from_reference(x_mm, y_mm, theta, offset_mm):
    """Pose del eje si el punto de referencia (offset_mm por delante) está en (x, y)."""
    return x_mm - offset_mm * math.cos(theta), y_mm - offset_mm * math.sin(theta), theta


def heading_to(pose, goal, offset_mm=0.0):
    """Ángulo a girar (rad, + = izquierda) para que el eje apunte a la meta, y distancia eje-meta."""
    x, y, th = pose
    dx, dy = goal[0] - x, goal[1] - y
    return wrap(math.atan2(dy, dx) - th), math.hypot(dx, dy)


class ObstacleFilter:
    """Confirma obstáculos con los dos Sharp.

    Un obstáculo está CONFIRMADO cuando las `n` últimas lecturas de un MISMO sensor están por
    debajo del límite y coinciden entre sí (±spread cm): un pico suelto (el derecho los da en
    marcha) no para el robot. Para frenar basta la mediana reciente del sensor más cercano.

    MUY CERCA (< close_cm) bastan `n_close` lecturas seguidas: a esa distancia la lectura es
    fiable y no hay tiempo para una tercera (prueba 2026-12-08 11:52: el derecho marcó 7,4 cm dos
    veces mientras rozaba un obstáculo y la tercera, ya de lado, 17,7: no se confirmó y chocó)."""

    def __init__(self, n=3, spread_cm=3.0, close_cm=10.0, n_close=2):
        self.n, self.spread = n, spread_cm
        self.close_cm, self.n_close = close_cm, n_close
        self.hist = ([], [])

    def reset(self):
        self.hist = ([], [])

    def feed(self, izq_cm, der_cm):
        for h, d in zip(self.hist, (izq_cm, der_cm)):
            h.append(d)
            del h[:-self.n]

    def confirmed(self, limit_cm):
        """(distancia confirmada más cercana < limit_cm o inf, lado: +1 izq, -1 der, 0 nada)."""
        best, side = math.inf, 0
        for h, s in zip(self.hist, (1, -1)):
            cand = math.inf
            if len(h) >= self.n and all(d < limit_cm for d in h) and max(h) - min(h) <= self.spread:
                cand = sorted(h)[len(h) // 2]
            w = h[-self.n_close:]
            lim = min(self.close_cm, limit_cm)
            if (len(w) == self.n_close and all(d < lim for d in w)
                    and max(w) - min(w) <= self.spread):
                cand = min(cand, max(w))
            if cand < best:
                best, side = cand, s
        return best, side

    def nearest(self):
        """Mediana reciente del sensor más cercano (para frenar), inf si nada."""
        meds = [sorted(h)[len(h) // 2] for h in self.hist if h]
        return min(meds) if meds else math.inf

    def per_sensor(self):
        return tuple(sorted(h)[len(h) // 2] if h else math.inf for h in self.hist)


def _to_world(pose, fx, fy):
    """Punto (fx delante, fy a la izquierda) en el sistema del robot -> mundo."""
    x, y, th = pose
    c, sn = math.cos(th), math.sin(th)
    return x + fx * c - fy * sn, y + fx * sn + fy * c


class ObstacleMap:
    """Memoria de obstáculos en coordenadas globales (mm reales).

    Los Sharp sólo ven al frente y en un haz estrecho (±28 mm), pero el robot mide ±75 mm: un
    objeto que pasa por el lateral se ve un momento y desaparece. Aquí cada lectura fiable se
    convierte en un PUNTO del mapa (pose + distancia en la dirección del sensor) y se recuerda,
    para comprobar antes y durante cada tramo si el "pasillo" que barre el robot está libre.

    - Un punto se añade si el mismo sensor da `n_ok` lecturas seguidas parecidas (±spread) dentro
      de su rango (`max_cm`). Los dos sensores son equivalentes desde el cambio de cable del
      derecho (2026-12-09); antes al derecho se le pedían 3 lecturas y 28 cm. En la prueba real
      del 2026-12-08 vio un obstáculo lateral a 21-28 cm durante ~0,4 s: ese rango cuenta.
    - Espacio libre: lo que un sensor ve libre a lo largo de su haz BORRA los puntos de ese haz
      (un robot rival que se ha ido no deja un obstáculo fantasma).
    - Los puntos caducan a los `ttl_s` segundos sin volver a verse (robots en movimiento).
    - Un ATASCO añade puntos de contacto en el lado probable (add_contact).
    """

    def __init__(self, max_cm=(30.0, 30.0), n_ok=(2, 2), spread_cm=3.0, merge_mm=30.0, ttl_s=30.0,
                 max_points=300):
        self.max_cm, self.n_ok, self.spread = max_cm, n_ok, spread_cm
        self.merge, self.ttl, self.max_points = merge_mm, ttl_s, max_points
        self.points = []              # [x, y, t_ultima, origen]
        self._hist = ([], [])
        self.last_seen = (None, -1e9)  # (lado +1 izq / -1 der, t) de la última vez que vio algo cerca

    def clear(self):
        self.points = []
        self._hist = ([], [])

    # ------------------------------------------------------------------ entrada
    def _add(self, x, y, t, origen):
        for p in self.points:
            if math.hypot(p[0] - x, p[1] - y) <= self.merge:
                p[0], p[1] = (p[0] + x) / 2, (p[1] + y) / 2
                p[2] = max(p[2], t)
                return
        self.points.append([x, y, t, origen])
        if len(self.points) > self.max_points:
            self.points.sort(key=lambda q: q[2])
            del self.points[0]

    def observe(self, pose, izq_cm, der_cm, t):
        """Una lectura de los dos Sharp (cm, inf = nada; None = sensor sin respuesta, se ignora)
        con el robot en `pose` (eje)."""
        self.points = [p for p in self.points if t - p[2] <= self.ttl]
        for i, (d, side) in enumerate(((izq_cm, 1), (der_cm, -1))):
            if d is None:
                continue
            h = self._hist[i]
            n = self.n_ok[i]
            h.append(d)
            del h[:-n]
            # libre a lo largo del haz hasta lo que se ve (o hasta el rango fiable)
            libre = min(d, self.max_cm[i]) * 10.0 - self.merge
            if libre > 0:
                self._carve(pose, side, libre)
            if (len(h) == n and all(v < self.max_cm[i] for v in h)
                    and max(h) - min(h) <= self.spread):
                dist = sorted(h)[len(h) // 2] * 10.0
                self._add(*_to_world(pose, LENS_X_MM + dist, side * LENS_Y_MM), t, "sharp")
                if dist < 250.0:
                    self.last_seen = (side, t)

    def _carve(self, pose, side, length_mm, half_beam=20.0):
        lx, ly = _to_world(pose, LENS_X_MM, side * LENS_Y_MM)
        th = pose[2]
        c, s = math.cos(th), math.sin(th)
        keep = []
        for p in self.points:
            if p[3] != "sharp":           # los contactos de un atasco no los borra la vista
                keep.append(p)
                continue
            dx, dy = p[0] - lx, p[1] - ly
            a, lat = dx * c + dy * s, -dx * s + dy * c
            if not (0 <= a <= length_mm and abs(lat) <= half_beam):
                keep.append(p)
        self.points = keep

    def add_contact(self, pose, side, t):
        """Atasco con el robot en `pose`: lo que lo frena está en el frente o en el lateral
        `side` (+1 izq, -1 der, 0 desconocido). Añade puntos donde estaría el contacto."""
        if side:
            pts = ((FRONT_X_MM + 10, side * 45), (FRONT_X_MM - 40, side * (HALF_WIDTH_MM - 5)),
                   (FRONT_X_MM - 100, side * (HALF_WIDTH_MM + 5)))
        else:
            pts = ((FRONT_X_MM + 10, 0.0), (FRONT_X_MM + 10, 45.0), (FRONT_X_MM + 10, -45.0))
        for fx, fy in pts:
            self._add(*_to_world(pose, fx, fy), t, "atasco")

    def near(self, pos, radius_mm):
        """¿Hay algún punto a menos de `radius_mm` de `pos`? (lo que barrería un giro)."""
        return any(math.hypot(p[0] - pos[0], p[1] - pos[1]) < radius_mm for p in self.points)

    def contact_side(self, t, window_s=3.0):
        """Lado del último obstáculo visto cerca (si fue hace menos de window_s), o 0."""
        side, ts = self.last_seen
        return side if side and t - ts <= window_s else 0

    # ------------------------------------------------------------------ consultas
    def blocking(self, start, goal, extra_mm=FRONT_X_MM, half=HALF_WIDTH_MM + 40.0, min_lat=0.0,
                 max_along=None, skip_near_mm=0.0):
        """Punto del mapa más cercano (a lo largo del camino) dentro del pasillo que barre el
        robot yendo en línea recta de `start` a `goal` (posiciones del EJE; el frente va
        `extra_mm` por delante). Devuelve (punto (x, y), along_mm, lateral_mm) o None.
        min_lat: ignora los puntos más centrados que eso (los que ya vigilan los Sharp).
        skip_near_mm: ignora los puntos a menos de eso del EJE en `start`: los que el robot
        tiene al lado (p. ej. el contacto de un atasco) no los alcanza yendo en recta; sólo
        molestan al girar, y eso se resuelve retrocediendo antes (simulación 2026-12-08: el
        robot se bloqueaba a sí mismo con sus propios puntos de contacto)."""
        sx, sy = start[0], start[1]
        dx, dy = goal[0] - sx, goal[1] - sy
        L = math.hypot(dx, dy)
        if L < 1e-6:
            return None
        ux, uy = dx / L, dy / L
        lim = L + extra_mm if max_along is None else min(L + extra_mm, max_along)
        best = None
        for p in self.points:
            px, py = p[0] - sx, p[1] - sy
            if skip_near_mm and math.hypot(px, py) < skip_near_mm:
                continue
            a, lat = px * ux + py * uy, -px * uy + py * ux
            if -40.0 <= a <= lim and min_lat <= abs(lat) <= half:
                if best is None or a < best[1]:
                    best = ((p[0], p[1]), a, lat)
        return best

    def detour(self, start, goal, arena=(ARENA_MM, ARENA_MM), margin_mm=200.0,
               half=HALF_WIDTH_MM + 40.0, clearance=100.0, depth=200.0, prefer=None, skip_near_mm=0.0):
        """Punto de paso (posición del EJE) para rodear lo que bloquea el camino start -> goal.

        Toma el grupo de puntos alrededor del primero que bloquea. Los Sharp sólo ven la CARA
        cercana del obstáculo, no su tamaño: se supone que tiene `depth` mm de fondo. El rodeo
        son DOS puntos al costado, a `half + clearance` del borde visto: uno ANTES de la cara
        (el robot se aparta antes de llegar: ir en diagonal al segundo cortaría la esquina) y
        otro pasado el final del obstáculo (al girar hacia la meta no se le engancha).
        Lado: `prefer` (+1 izq, -1 der) si cabe en la arena: mantener el mismo lado durante un
        tramo evita ir y venir alrededor del obstáculo. Si no, el que cabe, deja libres los
        dos tramos y desvía menos. Devuelve ([(x, y), ...], lado) o None si no hay ninguno posible.
        El primer punto se omite si el robot ya está a la altura de la cara (entonces el primer
        tramo es casi lateral)."""
        blk = self.blocking(start, goal, half=half, skip_near_mm=skip_near_mm)
        if blk is None:
            return None
        (bx, by), along, _ = blk
        sx, sy = start[0], start[1]
        dx, dy = goal[0] - sx, goal[1] - sy
        L = math.hypot(dx, dy)
        ux, uy = dx / L, dy / L
        nx, ny = -uy, ux                                     # perpendicular a la izquierda
        grupo = [p for p in self.points if math.hypot(p[0] - bx, p[1] - by) <= 250.0]
        lats = [-(p[0] - sx) * uy + (p[1] - sy) * ux for p in grupo]
        alongs = [(p[0] - sx) * ux + (p[1] - sy) * uy for p in grupo]
        # 2º punto: el eje a la altura del final supuesto del obstáculo
        a_w = max(max(alongs) + depth - FRONT_X_MM / 2, 60.0)
        # 1er punto: el frente del robot 5 cm antes de la cara vista
        a_1 = min(alongs) - FRONT_X_MM - 50.0
        aw, ah = arena
        candidatos = []
        for side in (1, -1):
            edge = max(side * l for l in lats)               # borde del grupo hacia ese lado
            shift = side * (max(edge, -half) + half + clearance)
            wx, wy = sx + ux * a_w + nx * shift, sy + uy * a_w + ny * shift
            if not (margin_mm <= wx <= aw - margin_mm and margin_mm <= wy <= ah - margin_mm):
                continue
            puntos = [(wx, wy)]
            if a_1 > 100.0:                                  # si no, ya está a la altura de la cara
                puntos.insert(0, (sx + ux * a_1 + nx * shift, sy + uy * a_1 + ny * shift))
            tramos = [start] + puntos + [goal]
            libre = all(self.blocking(p, q, half=half, skip_near_mm=skip_near_mm if p is start else 0.0) is None
                        for p, q in zip(tramos, tramos[1:]))
            otro_lado = prefer is not None and side != prefer
            candidatos.append(((otro_lado, not libre, abs(shift)), puntos, side))
        if not candidatos:
            return None
        _, puntos, side = min(candidatos, key=lambda c: c[0])
        return puntos, side


class GoToController:
    """Lleva el punto de referencia (offset_mm por delante del eje) hasta `goal`.

    update(pose, dt, obstacle_cm, confirmed_cm) -> (vL, vR, estado)
      estado None = seguir; "LLEGADO"; "REORIENTAR" (error de rumbo grande: girar sobre sí
      mismo hacia la meta y volver a empezar); "OBSTACULO" (confirmado a <= stop_cm delante y
      antes de la meta).
    """

    def __init__(self, goal, offset_mm=CENTER_X_MM, v_max=200.0, v_min=50.0, decel=200.0,
                 k_heading=2.0, max_corr=50.0, tol_mm=10.0, realign_deg=25.0,
                 stop_cm=14.0, slow_cm=35.0, obst_decel=250.0, hold_mm=150.0, scale=1.0):
        """v_max y decel en unidades REALES; v_min (mínimo controlable de una rueda) y
        max_corr en mm/s de encoder."""
        self.scale = scale
        self.goal = goal
        self.offset = offset_mm
        self.v_max, self.v_min, self.decel = v_max, v_min, decel
        self.k, self.max_corr, self.tol = k_heading, max_corr, tol_mm
        self.realign = math.radians(realign_deg)
        self.stop_cm, self.slow_cm, self.obst_decel = stop_cm, slow_cm, obst_decel
        self.hold_mm = hold_mm          # cerca de la meta no se corrige el rumbo (atan2 inestable)
        self.near_goal_mm = 120.0       # a menos de esto, un obstáculo delante = llegado
        self.alpha = 0.0
        self.remaining = math.inf

    def _relevant(self, obstacle_cm, dist_mm):
        """¿Lo alcanzará el FRENTE del robot antes de terminar? Al llegar, el frente queda
        FRONT_X_MM - offset por delante de la meta: lo que esté más allá no molesta."""
        if math.isinf(obstacle_cm):
            return False
        alcance = dist_mm - self.offset + FRONT_X_MM + 30.0
        return obstacle_cm * 10.0 + LENS_X_MM < alcance

    def update(self, pose, dt, obstacle_cm=math.inf, confirmed_cm=math.inf, track_mm=106.0):
        alpha, dist = heading_to(pose, self.goal)
        self.alpha = alpha
        # mm que le faltan al punto de referencia, medidos a lo largo del rumbo actual
        rem = dist * math.cos(alpha) - self.offset
        self.remaining = rem
        if rem <= self.tol:
            return 0.0, 0.0, "LLEGADO"
        if abs(alpha) > self.realign and dist > self.offset + self.hold_mm:
            return 0.0, 0.0, "REORIENTAR"
        if self._relevant(confirmed_cm, dist) and confirmed_cm <= self.stop_cm:
            # Casi en la meta con algo delante (la pared de la casa): llegar aquí, sin empujar
            return 0.0, 0.0, ("LLEGADO" if rem <= self.near_goal_mm else "OBSTACULO")
        v = min(math.sqrt(2 * self.decel * rem), self.v_max)          # real
        if self._relevant(obstacle_cm, dist) and obstacle_cm < self.slow_cm:
            free = max(obstacle_cm - self.stop_cm, 0.0) * 10.0
            v = min(v, math.sqrt(2 * self.obst_decel * free))
        v = max(v / self.scale, self.v_min + 30.0)                     # mm/s de encoder
        if dist > self.offset + self.hold_mm:
            w = self.k * alpha                                   # rad/s
            corr = _clamp(w * track_mm / 2, -self.max_corr, self.max_corr)
            corr = _clamp(corr, -(v - self.v_min), v - self.v_min)   # ninguna rueda bajo v_min
        else:
            corr = 0.0
        return v - corr, v + corr, None


def choose_side(pose, izq_cm, der_cm, lateral_mm, margin_mm=250.0, prefer=None,
                arena=(ARENA_MM, ARENA_MM)):
    """Lado hacia el que esquivar: +1 izquierda, -1 derecha.

    1. El sensor que ve el obstáculo más LEJOS indica por dónde hay hueco (diferencia > 3 cm).
    2. Si no, hacia el centro de la arena (lejos de las paredes y casas).
    3. Si el desplazamiento lateral sacaría al robot de la arena (margen), el otro lado.
    `prefer` fuerza un lado de partida (p. ej. el contrario al de un intento fallido).
    `arena`: (ancho, alto) en mm, con el origen en la esquina inferior izquierda."""
    x, y, th = pose
    aw, ah = arena
    if prefer is not None:
        side = prefer
    elif not (math.isinf(izq_cm) and math.isinf(der_cm)) and abs(izq_cm - der_cm) > 3.0:
        side = 1 if izq_cm > der_cm else -1
    else:
        cx, cy = aw / 2 - x, ah / 2 - y
        cross = math.cos(th) * cy - math.sin(th) * cx            # > 0: el centro queda a la izquierda
        side = 1 if cross >= 0 else -1

    def inside(s):
        px = x + s * lateral_mm * -math.sin(th)
        py = y + s * lateral_mm * math.cos(th)
        return margin_mm <= px <= aw - margin_mm and margin_mm <= py <= ah - margin_mm

    if not inside(side) and inside(-side):
        side = -side
    return side


def elegir_hueco(muestras, rumbo_meta, libre_cm=35.0, ancho_deg=35.0, salto_deg=10.0):
    """Elige hacia dónde avanzar tras barrer girando con los Sharp (plan B de la caja).

    muestras: [(rumbo_rad, distancia_cm), ...] tomadas mientras el robot gira sobre sí mismo
    (distancia = la menor de los dos Sharp; inf = nada a la vista). rumbo_meta: rumbo global
    (rad) hacia la meta.
    El robot no es un rayo: por cada rumbo candidato se mira la FRANJA de ±ancho_deg/2 que
    ocuparía su cuerpo (15 cm de ancho + margen: ~33° a 35 cm) y su HOLGURA es la distancia
    mínima dentro de la franja (si en la franja faltan lecturas, más de salto_deg seguidos, no
    cuenta). Prueba del 2026-12-08 20:21: elegir "la lectura más lejana" metía al robot por
    huecos por los que cabía el haz del Sharp pero no las ruedas.
    En los BORDES del barrido la franja puede salirse de lo medido: cuenta igual si al menos
    la mitad de la franja está medida (lo no medido se da por libre si lo medido junto al borde
    lo está). Ronda del 2026-12-08 21:22, 53 s: libre de 32° a 59° (fin del barrido) con la
    meta a 40°; se descartó por no ver la franja entera y fue hacia -28°.
    - Si hay rumbos con holgura >= libre_cm: el más cercano a la meta -> "hueco".
    - Si no: el de más holgura (empate: el más cercano a la meta) -> "más despejado".
    Devuelve (rumbo_rad, tipo) o (None, "sin muestras")."""
    if not muestras:
        return None, "sin muestras"
    ref = muestras[0][0]
    pts = sorted((math.degrees(wrap(th - ref)), d) for th, d in muestras)
    meta = math.degrees(wrap(rumbo_meta - ref))
    half = ancho_deg / 2
    angs = [a for a, _ in pts]
    candidatos = []                                   # (rumbo relativo, holgura)
    for a, _ in pts:
        cubierto = min(a + half, angs[-1]) - max(a - half, angs[0])
        if cubierto < half:
            continue                                  # menos de media franja medida
        dentro = [(b, d) for b, d in pts if abs(b - a) <= half]
        bs = [b for b, _ in dentro]
        if any(b2 - b1 > salto_deg for b1, b2 in zip(bs, bs[1:])):
            continue                                  # franja con huecos sin medir
        candidatos.append((a, min(d for _, d in dentro)))
    if not candidatos:                                # barrido demasiado corto: sin franjas
        candidatos = [(a, d) for a, d in pts]
    libres = [(a, h) for a, h in candidatos if h >= libre_cm]
    if libres:
        a = min(libres, key=lambda c: abs(c[0] - meta))[0]
        return wrap(ref + math.radians(a)), "hueco"
    hmax = max(h for _, h in candidatos)
    a = min((a for a, h in candidatos if h >= hmax - 1.0), key=lambda a: abs(a - meta))
    return wrap(ref + math.radians(a)), "más despejado"


def medir_obstaculo(muestras, eje, rumbo_ref, libre_cm=40.0):
    """Mide un obstáculo a partir de un barrido corto con los Sharp, para rodearlo sin rozarlo.

    muestras: [(rumbo_rad, distancia_cm), ...] tomadas girando sobre sí mismo con el eje en
    `eje` (x, y) mm; distancia = la menor de los dos Sharp (inf = nada). rumbo_ref: rumbo con el
    que se encontró el obstáculo (el "delante" de la caja).
    Cada lectura < libre_cm es un punto del obstáculo (eje + (lente + distancia) en ese rumbo).
    Devuelve None si no ve nada, o un dict con, respecto al eje y al rumbo de referencia:
      lat_izq / lat_der: hasta dónde llega el obstáculo hacia cada lado (mm; positivo = hacia ese
        lado de la línea central). Lo que hay que apartarse para pasar por ese lado es
        lat + medio ancho del robot + margen.
      cara: distancia (mm, a lo largo del rumbo de referencia) de su cara más cercana al eje.
      borde_izq / borde_der: True si el barrido vio espacio libre más allá del obstáculo por ese
        lado (si no, el obstáculo puede seguir más allá de lo barrido)."""
    ux, uy = math.cos(rumbo_ref), math.sin(rumbo_ref)
    obst, libres_rel = [], []
    for h, d in muestras:
        rel = wrap(h - rumbo_ref)
        if d < libre_cm:
            r = LENS_X_MM + d * 10.0
            px, py = r * math.cos(h), r * math.sin(h)
            obst.append((rel, px * ux + py * uy, -px * uy + py * ux))
        else:
            libres_rel.append(rel)
    if not obst:
        return None
    rels = [o[0] for o in obst]
    lats = [o[2] for o in obst]
    return {"lat_izq": max(lats), "lat_der": -min(lats), "cara": min(o[1] for o in obst),
            "borde_izq": any(r > max(rels) for r in libres_rel),
            "borde_der": any(r < min(rels) for r in libres_rel)}


class ContactDetector:
    """Detecta que el robot está tocando algo, comparando lo que el control MANDA a cada rueda
    con lo que la rueda HACE (velocidades de Drive.status(), mm/s de encoder).

    Los Sharp sólo ven ±28 mm al frente y el robot mide ±90 mm con cables: lo que roza el
    lateral no se ve, y antes sólo se notaba al saltar el ATASCO (1,5 s sin cuentas), tras
    empujar el obstáculo un buen rato. Prueba del 2026-12-08 21:42: se mandaba girar a la
    derecha (167 / 99 mm/s) y el robot giraba a la izquierda (55° -> 68°) porque el obstáculo
    le empujaba el lado derecho; el ATASCO llegó 3,5 s después.

    Roce si, pasada la `gracia_s` del arranque:
    - una rueda a la que se piden >= v_min mm/s no llega a `frac` de lo pedido durante t_s, o
    - el robot gira al revés de lo mandado (o gira sin que se le mande) más de w_min rad/s
      durante t_s.
    update() devuelve None o el motivo (texto)."""

    def __init__(self, track_mm, gracia_s=0.6, t_s=0.4, frac=0.4, v_min=60.0, w_min=0.35):
        self.track, self.gracia, self.t_s, self.frac = track_mm, gracia_s, t_s, frac
        self.v_min, self.w_min = v_min, w_min
        self.reset(0.0)

    def reset(self, t):
        self.t0 = t
        self.t_prev = None
        self.acc = [0.0, 0.0, 0.0]          # rueda izq, rueda der, giro

    def update(self, t, ref_izq, ref_der, v_izq, v_der):
        dt = 0.0 if self.t_prev is None else t - self.t_prev
        self.t_prev = t
        if t - self.t0 < self.gracia:
            return None
        malos = []
        for i, (ref, v) in enumerate(((ref_izq, v_izq), (ref_der, v_der))):
            atascada = abs(ref) >= self.v_min and v * (1 if ref > 0 else -1) < self.frac * abs(ref)
            self.acc[i] = self.acc[i] + dt if atascada else 0.0
            if self.acc[i] >= self.t_s:
                malos.append(f"la rueda {'izquierda' if i == 0 else 'derecha'} no avanza "
                             f"({v:.0f} de {ref:.0f} mm/s)")
        w_ref = (ref_der - ref_izq) / self.track
        w = (v_der - v_izq) / self.track
        al_reves = (w * w_ref < 0 and abs(w) > self.w_min) or (abs(w_ref) < 0.2 and abs(w) > 2 * self.w_min)
        self.acc[2] = self.acc[2] + dt if al_reves else 0.0
        if self.acc[2] >= self.t_s:
            malos.append(f"gira al revés de lo mandado ({w:+.2f} rad/s, mandado {w_ref:+.2f})")
        return "; ".join(malos) if malos else None
