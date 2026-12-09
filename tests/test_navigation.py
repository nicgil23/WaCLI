"""Tests de odometría y navegación del tesoro con un robot cinemático simulado (sin hardware).

Ejecutar (en el PC):  python -m unittest discover -s tests -v
"""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

from wacli.config import default_config  # noqa: E402
from wacli.core.navigation import (CENTER_X_MM, ContactDetector, GoToController, ObstacleFilter,  # noqa: E402
                                   ObstacleMap, axle_from_reference, choose_side, elegir_hueco,
                                   heading_to, medir_obstaculo, mision)
from wacli.core.odometry import Odometry  # noqa: E402

CFG = default_config()
MPC = CFG.mm_per_count
K = CFG.distance_scale          # mm reales por mm de encoder
RATE = 50.0


class Kinematic:
    """Robot ideal con el error de distancia MEDIDO: las ruedas hacen la velocidad pedida en mm de
    encoder, pero el robot avanza K veces más (como el real). El ángulo sigue a la vía efectiva
    (calibrada en mm de encoder). Pose en mm reales; cuentas de encoder enteras."""

    def __init__(self, x, y, th, track):
        self.x, self.y, self.th, self.track = x, y, th, track
        self.sL = self.sR = 0.0         # mm de encoder

    def counts(self):
        return round(self.sL / MPC), round(self.sR / MPC)

    def step(self, vL, vR, dt):
        dL, dR = vL * dt, vR * dt
        self.sL += dL
        self.sR += dR
        d, dth = K * (dL + dR) / 2, (dR - dL) / self.track
        self.x += d * math.cos(self.th + dth / 2)
        self.y += d * math.sin(self.th + dth / 2)
        self.th += dth


def pivot(sim, odo, angle_rad, w=1.0):
    """Gira sobre sí mismo (como motion.turn) actualizando la odometría."""
    track_recta = sim.track
    sim.track = CFG.track_for(math.degrees(angle_rad))   # el derrape real de ese lado (calibrado)
    half = sim.track / 2
    n = int(abs(angle_rad) / w * RATE)
    s = 1 if angle_rad > 0 else -1
    for _ in range(n):
        sim.step(-s * w * half, s * w * half, 1 / RATE)
        odo.update_counts(*sim.counts())
    sim.track = track_recta


def go(goal, sim, odo, offset=CENTER_X_MM, obst=lambda: (math.inf, math.inf), max_s=30.0):
    ctrl = GoToController(goal, offset, scale=K)
    for _ in range(int(max_s * RATE)):
        o, c = obst()
        vL, vR, est = ctrl.update(odo.pose(), 1 / RATE, o, c, CFG.track_mm)
        if est:
            return est
        sim.step(vL, vR, 1 / RATE)
        odo.update_counts(*sim.counts())
    return "TIMEOUT"


class TestOdometria(unittest.TestCase):
    def test_recto(self):
        sim = Kinematic(0, 0, 0, CFG.track_mm)
        odo = Odometry(CFG)
        odo.update_counts(0, 0)
        for _ in range(100):
            sim.step(200, 200, 1 / RATE)
            odo.update_counts(*sim.counts())
        x, y, th = odo.pose()
        self.assertAlmostEqual(x, 400 * K, delta=1)         # 400 mm de encoder = 400·K reales
        self.assertAlmostEqual(y, 0, delta=0.5)

    def test_giro_usa_via_del_lado(self):
        for ang in (90, -90):
            track = CFG.track_for(ang)
            sim = Kinematic(0, 0, 0, track)
            odo = Odometry(CFG)
            odo.update_counts(0, 0)
            pivot(sim, odo, math.radians(ang))
            self.assertAlmostEqual(math.degrees(odo.pose()[2]), math.degrees(sim.th), delta=0.5)

    def test_pose_inicial_y_punto(self):
        ref, _ = mision(2)                       # casa 2: (270, 30), mirando a 180°
        odo = Odometry(CFG, *axle_from_reference(*ref, CENTER_X_MM))
        cx, cy = odo.point(CENTER_X_MM)
        self.assertAlmostEqual(cx, 2700, delta=0.01)
        self.assertAlmostEqual(cy, 300, delta=0.01)


class TestEscala(unittest.TestCase):
    def test_un_metro_medido(self):
        # la prueba con cinta: 1003 mm según encoders fueron 1460 mm reales
        odo = Odometry(CFG, scale=1460 / 1003)
        odo.update_counts(0, 0)
        n = round(1003 / MPC)
        odo.update_counts(n, n)
        self.assertAlmostEqual(odo.pose()[0], 1460, delta=1)

    def test_escala_no_cambia_los_giros(self):
        for k in (1.0, 1.456):
            odo = Odometry(CFG, scale=k)
            odo.update_counts(0, 0)
            n = round(math.pi / 2 * CFG.track_for(90) / 2 / MPC)
            odo.update_counts(-n, n)
            self.assertAlmostEqual(math.degrees(odo.pose()[2]), 90, delta=0.5)

    def test_velocidad_en_mm_de_encoder(self):
        # lejos de la meta pide v_max REAL: a las ruedas les llega v_max / K
        ctrl = GoToController((3000, 0), offset_mm=0, v_max=200, scale=1.456)
        vL, vR, _ = ctrl.update((0, 0, 0), 0.02)
        self.assertAlmostEqual((vL + vR) / 2, 200 / 1.456, delta=0.5)


class TestMision(unittest.TestCase):
    def test_destinos_diagonal(self):
        self.assertEqual(mision(1)[1], (2700, 2700))
        self.assertEqual(mision(2)[1], (300, 2700))
        self.assertEqual(mision(3)[1], (300, 300))
        self.assertEqual(mision(4)[1], (2700, 300))


class TestGoTo(unittest.TestCase):
    def _mision(self, eq, tesoro):
        ref, destino = mision(eq)
        pose0 = axle_from_reference(*ref, CENTER_X_MM)
        sim = Kinematic(*pose0, CFG.track_mm)
        odo = Odometry(CFG, *pose0)
        odo.update_counts(*sim.counts())
        for goal in (tesoro, destino):
            for _ in range(4):
                alpha, _ = heading_to(odo.pose(), goal)
                pivot(sim, odo, alpha)
                est = go(goal, sim, odo)
                if est == "LLEGADO":
                    break
            self.assertEqual(est, "LLEGADO")
            cx = sim.x + CENTER_X_MM * math.cos(sim.th)
            cy = sim.y + CENTER_X_MM * math.sin(sim.th)
            self.assertLess(math.hypot(goal[0] - cx, goal[1] - cy), 40.0, f"equipo {eq}, meta {goal}")

    def test_los_cuatro_equipos(self):
        # tesoros con simetría rotacional de 90° alrededor de (150, 150)
        t1 = (1500.0 + 300, 1500.0 - 500)
        for eq in (1, 2, 3, 4):
            k = {1: 0, 2: 1, 3: 2, 4: 3}[eq]
            dx, dy = t1[0] - 1500, t1[1] - 1500
            for _ in range(k):
                dx, dy = -dy, dx
            self._mision(eq, (1500 + dx, 1500 + dy))

    def test_corrige_rumbo_en_marcha(self):
        sim = Kinematic(0, 0, math.radians(10), CFG.track_mm)   # sale torcido 10°
        odo = Odometry(CFG, 0, 0, math.radians(10))
        odo.update_counts(*sim.counts())
        self.assertEqual(go((1500, 0), sim, odo), "LLEGADO")
        self.assertLess(abs(sim.y), 30)

    def test_curva_en_marcha_sin_pivotar(self):
        # 37° de error al salir (como el giro de salida real) con --realinear 60: no pide
        # REORIENTAR; avanza con la rueda derecha más rápida (curva a la izquierda) y ninguna
        # rueda va hacia atrás
        sim = Kinematic(0, 0, 0, CFG.track_mm)
        odo = Odometry(CFG, 0, 0, 0)
        odo.update_counts(*sim.counts())
        goal = (1200 * math.cos(math.radians(37)), 1200 * math.sin(math.radians(37)))
        ctrl = GoToController(goal, realign_deg=60, scale=K)
        vL, vR, est = ctrl.update(odo.pose(), 0.02)
        self.assertIsNone(est)
        self.assertGreater(vR, vL)
        self.assertGreater(vL, 0)
        for _ in range(int(20 * RATE)):
            vL, vR, est = ctrl.update(odo.pose(), 1 / RATE)
            if est:
                break
            sim.step(vL, vR, 1 / RATE)
            odo.update_counts(*sim.counts())
        self.assertEqual(est, "LLEGADO")
        cx = sim.x + CENTER_X_MM * math.cos(sim.th)
        cy = sim.y + CENTER_X_MM * math.sin(sim.th)
        self.assertLess(math.hypot(goal[0] - cx, goal[1] - cy), 40.0)

    def test_reorienta_si_el_error_es_grande(self):
        ctrl = GoToController((1500, 0))
        _, _, est = ctrl.update((0, 0, math.radians(60)), 0.02)
        self.assertEqual(est, "REORIENTAR")

    def test_obstaculo_antes_de_la_meta_para(self):
        ctrl = GoToController((1500, 0), stop_cm=14)
        _, _, est = ctrl.update((0, 0, 0), 0.02, 12.0, 12.0)
        self.assertEqual(est, "OBSTACULO")

    def test_obstaculo_detras_de_la_meta_se_ignora(self):
        # meta a 10 cm del eje; algo a 13 cm de la lente (~29 cm del eje) queda más allá
        ctrl = GoToController((100, 0), offset_mm=0, stop_cm=14, slow_cm=35)
        vL, vR, est = ctrl.update((0, 0, 0), 0.02, 13.0, 13.0)
        self.assertNotEqual(est, "OBSTACULO")

    def test_pared_detras_de_la_meta_que_el_frente_alcanzaria(self):
        # meta a 30 cm del eje (centro a 62 mm): el frente acabaría 10 cm más allá; una pared a
        # 18 cm de la lente (~34 cm del eje) la tocaría: cuenta y frena
        ctrl = GoToController((300, 0), stop_cm=14, slow_cm=35)
        v_libre = ctrl.update((0, 0, 0), 0.02)[0]
        v_pared = ctrl.update((0, 0, 0), 0.02, 18.0, math.inf)[0]
        self.assertLess(v_pared, v_libre)

    def test_casi_en_la_meta_con_la_pared_delante_llega(self):
        ctrl = GoToController((300, 0), stop_cm=14)
        _, _, est = ctrl.update((150, 0, 0), 0.02, 12.0, 12.0)    # faltan ~9 cm
        self.assertEqual(est, "LLEGADO")
        _, _, est = ctrl.update((0, 0, 0), 0.02, 12.0, 12.0)      # faltan ~24 cm
        self.assertEqual(est, "OBSTACULO")

    def test_frena_al_acercarse_a_un_obstaculo(self):
        ctrl = GoToController((2500, 0), stop_cm=14, slow_cm=35)
        v_libre = ctrl.update((0, 0, 0), 0.02)[0]
        v_cerca = ctrl.update((0, 0, 0), 0.02, 18.0, math.inf)[0]
        self.assertLess(v_cerca, v_libre)


class TestObstaculos(unittest.TestCase):
    def test_pico_suelto_no_confirma(self):
        f = ObstacleFilter()
        for d in (math.inf, 5.0, math.inf):
            f.feed(math.inf, d)
        self.assertTrue(math.isinf(f.confirmed(14)[0]))

    def test_tres_seguidas_confirman_y_dan_el_lado(self):
        f = ObstacleFilter()
        for d in (12.0, 11.5, 11.0):
            f.feed(d, math.inf)
        d, lado = f.confirmed(14)
        self.assertAlmostEqual(d, 11.5)
        self.assertEqual(lado, 1)

    def test_lado_libre(self):
        # el izquierdo lo ve más cerca -> hueco a la derecha
        self.assertEqual(choose_side((1500, 1500, 0), 10.0, 20.0, 300), -1)
        self.assertEqual(choose_side((1500, 1500, 0), 25.0, 10.0, 300), 1)

    def test_no_esquiva_hacia_fuera(self):
        # pegado al borde inferior (y = 300) mirando a +X: a la derecha se saldría
        self.assertEqual(choose_side((1500, 300, 0), 20.0, 10.0, 300), 1)

    def test_empate_hacia_el_centro(self):
        # en (500, 500) mirando a +X, el centro (1500, 1500) queda a la izquierda
        self.assertEqual(choose_side((500, 500, 0), math.inf, math.inf, 300), 1)


class TestMuyCerca(unittest.TestCase):
    def test_dos_lecturas_muy_cerca_confirman(self):
        # caso real 2026-12-08 11:52: 7,4 - 7,4 - 17,7 en el derecho
        f = ObstacleFilter()
        f.feed(math.inf, 7.4)
        f.feed(math.inf, 7.4)
        d, lado = f.confirmed(14)
        self.assertAlmostEqual(d, 7.4)
        self.assertEqual(lado, -1)

    def test_dos_lecturas_a_12_no_bastan(self):
        f = ObstacleFilter()
        f.feed(12.0, math.inf)
        f.feed(12.0, math.inf)
        self.assertTrue(math.isinf(f.confirmed(14)[0]))

    def test_dos_muy_cerca_pero_distintas_no(self):
        f = ObstacleFilter()
        f.feed(math.inf, 4.0)
        f.feed(math.inf, 9.5)
        self.assertTrue(math.isinf(f.confirmed(14)[0]))


class TestMapa(unittest.TestCase):
    POSE = (1000.0, 1000.0, 0.0)          # eje en (100, 100) cm mirando a +X

    def test_lectura_estable_crea_un_punto(self):
        m = ObstacleMap()
        m.observe(self.POSE, math.inf, 20.0, 0.0)
        self.assertEqual(m.points, [])                   # una sola lectura no basta
        m.observe(self.POSE, math.inf, 20.0, 0.05)
        self.assertEqual(len(m.points), 1)               # dos, igual que el izquierdo
        x, y = m.points[0][:2]
        self.assertAlmostEqual(x, 1000 + 161.5 + 200, delta=1)   # lente + 20 cm
        self.assertAlmostEqual(y, 1000 - 28, delta=1)            # haz del derecho

    def test_lejos_del_rango_fiable_no_cuenta(self):
        m = ObstacleMap()
        for t in (0.0, 0.05, 0.1):
            m.observe(self.POSE, math.inf, 31.0, t)              # más allá del rango (30 cm)
        self.assertEqual(m.points, [])

    def test_lo_que_se_ve_libre_se_borra(self):
        m = ObstacleMap()
        for t in (0.0, 0.05):
            m.observe(self.POSE, 20.0, math.inf, t)
        self.assertEqual(len(m.points), 1)
        m.observe(self.POSE, math.inf, math.inf, 1.0)            # ahora el haz izquierdo, libre
        self.assertEqual(m.points, [])

    def test_caduca(self):
        m = ObstacleMap(ttl_s=5)
        for t in (0.0, 0.05):
            m.observe(self.POSE, 20.0, math.inf, t)
        m.observe((0, 0, math.pi), math.inf, math.inf, 10.0)     # mirando a otro sitio
        self.assertEqual(m.points, [])

    def test_lateral_visto_y_perdido_bloquea_el_pasillo(self):
        # Como en la prueba real: el derecho lo ve a ~21 cm, recién girado hacia otro lado
        m = ObstacleMap()
        pose_giro = (1000.0, 1000.0, math.radians(-10))   # punto a ~93 mm a la derecha
        for t, d in ((0.0, 22.5), (0.05, 21.0), (0.1, 21.7)):  # lecturas reales
            m.observe(pose_giro, math.inf, d, t)
        # camino recto hacia +X: el punto queda a la derecha, dentro del ancho del robot
        blk = m.blocking((1000.0, 1000.0), (2000.0, 1000.0))
        self.assertIsNotNone(blk)
        self.assertLess(blk[2], 0)                               # a la derecha
        self.assertGreater(abs(blk[2]), 45)                      # fuera del haz centrado

    def test_lo_de_mas_alla_de_la_meta_no_bloquea(self):
        m = ObstacleMap()
        m._add(1600.0, 1000.0, 0.0, "sharp")
        self.assertIsNone(m.blocking((1000.0, 1000.0), (1200.0, 1000.0)))

    def test_rodeo_por_el_lado_libre(self):
        m = ObstacleMap()
        for dy in (-60.0, -30.0, 0.0):                           # grupo algo a la derecha
            m._add(1500.0, 1000.0 + dy, 0.0, "sharp")
        puntos, lado = m.detour((1000.0, 1000.0), (2200.0, 1000.0))
        self.assertEqual(lado, 1)
        self.assertEqual(len(puntos), 2)
        w1, w2 = puntos
        self.assertLess(w1[0] + 164, 1500.0)                     # 1º: el frente antes de la cara
        self.assertGreater(w2[0], 1500.0)                        # 2º: más allá del obstáculo
        for w in puntos:
            self.assertGreater(w[1], 1000.0 + 115)               # por la izquierda, con margen
        tramos = [(1000.0, 1000.0), w1, w2, (2200.0, 1000.0)]
        for p, q in zip(tramos, tramos[1:]):
            self.assertIsNone(m.blocking(p, q))

    def test_rodeo_respeta_la_arena(self):
        m = ObstacleMap()
        m._add(1500.0, 2700.0, 0.0, "sharp")                     # pegado al borde de arriba
        puntos, lado = m.detour((1000.0, 2700.0), (2200.0, 2700.0), margin_mm=200)
        self.assertEqual(lado, -1)
        self.assertTrue(all(w[1] < 2700.0 for w in puntos))     # por abajo: arriba no cabe

    def test_mantiene_el_lado_preferido(self):
        m = ObstacleMap()
        for dy in (-60.0, -30.0, 0.0):
            m._add(1500.0, 1000.0 + dy, 0.0, "sharp")
        _, lado = m.detour((1000.0, 1000.0), (2200.0, 1000.0), prefer=-1)
        self.assertEqual(lado, -1)                               # aunque desvíe más

    def test_atasco_apunta_el_contacto_en_su_lado(self):
        m = ObstacleMap()
        m.add_contact(self.POSE, -1, 0.0)
        self.assertTrue(all(p[1] < 1000.0 for p in m.points))   # a la derecha
        puntos, lado = m.detour((850.0, 1000.0), (2000.0, 1000.0))  # tras retroceder 15 cm
        self.assertEqual(lado, 1)                                # rodea por la izquierda
        self.assertEqual(len(puntos), 1)                         # ya está a la altura: sólo el 2º
        m.observe(self.POSE, math.inf, math.inf, 1.0)
        self.assertEqual(len(m.points), 3)                       # la vista no borra contactos

    def test_sensor_sin_respuesta_no_borra(self):
        m = ObstacleMap()
        for t in (0.0, 0.05, 0.1):
            m.observe(self.POSE, math.inf, 15.0, t)
        self.assertEqual(len(m.points), 1)
        m.observe(self.POSE, math.inf, None, 1.0)               # derecho muerto: no dice "libre"
        self.assertEqual(len(m.points), 1)

    def test_ultimo_lado_visto(self):
        m = ObstacleMap()
        for t in (0.0, 0.05, 0.1):
            m.observe(self.POSE, math.inf, 15.0, t)
        self.assertEqual(m.contact_side(1.0), -1)
        self.assertEqual(m.contact_side(10.0), 0)               # hace demasiado


class TestHueco(unittest.TestCase):
    @staticmethod
    def barrido(libres, paso=2, lejos=math.inf, cerca=20.0):
        """Muestras de -90° a +90° (en grados), libres dentro de los intervalos dados."""
        out = []
        for a in range(-90, 91, paso):
            d = lejos if any(lo <= a <= hi for lo, hi in libres) else cerca
            out.append((math.radians(a), d))
        return out

    def test_hueco_mas_cercano_a_la_meta(self):
        # huecos a -80..-30 y a +20..+70 (50°); la meta está a +10: el de la izquierda, con la
        # franja del robot (±17,5°) entera dentro: 20 + 17,5
        th, como = elegir_hueco(self.barrido([(-80, -30), (20, 70)]), math.radians(10))
        self.assertEqual(como, "hueco")
        self.assertAlmostEqual(math.degrees(th), 37.5, delta=2)

    def test_meta_dentro_del_hueco(self):
        th, _ = elegir_hueco(self.barrido([(-30, 60)]), math.radians(15))
        self.assertAlmostEqual(math.degrees(th), 15, delta=1)

    def test_hueco_estrecho_no_cuenta(self):
        # 20° libres no caben (el robot necesita ~35°); el de 50° sí, aunque esté más lejos
        th, como = elegir_hueco(self.barrido([(-10, 10), (40, 90)]), 0.0)
        self.assertEqual(como, "hueco")
        self.assertGreater(math.degrees(th), 55)

    def test_rayo_suelto_no_es_el_mas_despejado(self):
        # (caso real 20:21) todo a ~20 cm salvo un rayo lejano a +30° y una zona más amplia a
        # 30 cm hacia -40°: el rayo no cabe; elige la zona amplia
        muestras = []
        for a in range(-90, 91, 2):
            d = 20.0
            if a == 30:
                d = math.inf
            if -60 <= a <= -20:
                d = 30.0
            muestras.append((math.radians(a), d))
        th, como = elegir_hueco(muestras, 0.0)
        self.assertEqual(como, "más despejado")
        self.assertAlmostEqual(math.degrees(th), -40, delta=4)

    def test_franja_sin_lecturas_no_cuenta(self):
        # libre por todas partes pero sin lecturas entre -10 y +10 (un salto de 20°)
        muestras = [(math.radians(a), math.inf) for a in range(-90, 91, 2) if abs(a) > 10]
        th, como = elegir_hueco(muestras, 0.0)
        self.assertEqual(como, "hueco")
        self.assertGreater(abs(math.degrees(th)), 10)

    def test_hueco_en_el_borde_del_barrido(self):
        # caso real 21:22 (53 s): barrido de -50° a 59°, libre de -50 a -12 y de 32 a 59 (hasta
        # el borde); meta a 40°: debe ir hacia el lado de la meta, no a -28°
        muestras = [(math.radians(a), math.inf if (-50 <= a <= -12 or 32 <= a <= 59) else 20.0)
                    for a in range(-50, 60, 1)]
        th, como = elegir_hueco(muestras, math.radians(40))
        self.assertEqual(como, "hueco")
        self.assertGreater(math.degrees(th), 40)
        self.assertLess(math.degrees(th), 60)

    def test_borde_con_poca_franja_medida_no_cuenta(self):
        # sólo 8° libres medidos junto al borde: no basta (hace falta media franja, 17,5°)
        muestras = [(math.radians(a), math.inf if a >= 52 else 20.0) for a in range(-60, 61, 1)]
        th, como = elegir_hueco(muestras, math.radians(60))
        self.assertEqual(como, "más despejado")

    def test_rumbos_globales(self):
        # el robot mira a 170°: el barrido cruza el ±180° sin romper el hueco
        muestras = [(wrap_rad(math.radians(170 + a)), math.inf if -10 <= a <= 50 else 20.0)
                    for a in range(-90, 91, 2)]
        th, como = elegir_hueco(muestras, math.radians(190))
        self.assertEqual(como, "hueco")
        self.assertAlmostEqual(math.degrees(wrap_rad(th - math.radians(190))), 0, delta=1)


class TestMedirObstaculo(unittest.TestCase):
    @staticmethod
    def barrido_caja(cx, cy, ancho, prof=200.0, eje=(0.0, 0.0), rango=35, paso=1):
        """Lecturas simuladas (rayo desde la lente) de una caja centrada en (cx, cy) mm."""
        out = []
        for a in range(-rango, rango + 1, paso):
            h = math.radians(a)
            d = math.inf
            for k in range(0, 600, 2):                      # mm desde la lente
                r = LENS + k
                x, y = eje[0] + r * math.cos(h), eje[1] + r * math.sin(h)
                if abs(x - cx) <= prof / 2 and abs(y - cy) <= ancho / 2:
                    d = k / 10.0
                    break
            out.append((h, d))
        return out

    def test_obstaculo_centrado(self):
        # caja de 15 cm de ancho, cara a 30 cm del eje, centrada
        m = medir_obstaculo(self.barrido_caja(300 + 100, 0, 150), (0, 0), 0.0)
        self.assertAlmostEqual(m["lat_izq"], 75, delta=15)
        self.assertAlmostEqual(m["lat_der"], 75, delta=15)
        self.assertAlmostEqual(m["cara"], 300, delta=15)
        self.assertTrue(m["borde_izq"] and m["borde_der"])

    def test_obstaculo_descentrado_a_la_derecha(self):
        # centro 8 cm a la derecha: por la izquierda sólo hay que apartarse ~0,5 cm de su borde
        m = medir_obstaculo(self.barrido_caja(400, -80, 150), (0, 0), 0.0)
        self.assertLess(m["lat_izq"], 20)
        self.assertAlmostEqual(m["lat_der"], 155, delta=20)

    def test_obstaculo_ancho_sin_borde(self):
        # 1 m de ancho: no se ven sus bordes en ±35°
        m = medir_obstaculo(self.barrido_caja(400, 0, 1000), (0, 0), 0.0)
        self.assertFalse(m["borde_izq"] or m["borde_der"])

    def test_nada_a_la_vista(self):
        self.assertIsNone(medir_obstaculo([(0.0, math.inf), (0.1, 50.0)], (0, 0), 0.0))


class TestRoce(unittest.TestCase):
    def correr(self, serie, dt=0.02):
        d = ContactDetector(106.0)
        d.reset(0.0)
        t, res = 0.0, None
        for ref_i, ref_d, v_i, v_d, dur in serie:
            for _ in range(int(dur / dt)):
                t += dt
                res = d.update(t, ref_i, ref_d, v_i, v_d) or res
        return res, t

    def test_marcha_normal_sin_roce(self):
        res, _ = self.correr([(0, 0, 0, 0, 0.1), (133, 133, 60, 60, 0.5),      # arranque lento
                              (133, 133, 130, 135, 3.0), (150, 110, 145, 115, 2.0)])
        self.assertIsNone(res)

    def test_rueda_clavada(self):
        res, _ = self.correr([(133, 133, 130, 130, 1.0), (133, 133, 130, 10, 0.6)])
        self.assertIn("derecha no avanza", res)

    def test_caso_real_empujado_por_la_derecha(self):
        # 21:42: mandaba 167 / 99 (girar a la derecha) y giraba a la izquierda
        res, _ = self.correr([(140, 128, 140, 128, 1.0), (167, 99, 120, 170, 0.6)])
        self.assertIn("al revés", res)

    def test_arranque_no_cuenta(self):
        # en la gracia del arranque las ruedas aún no se mueven: no es roce
        res, _ = self.correr([(133, 133, 0, 0, 0.55)])
        self.assertIsNone(res)

    def test_ordenes_pequenas_no_cuentan(self):
        # rueda interior de una curva a 50 mm/s que va algo lenta: no es roce
        res, _ = self.correr([(50, 150, 15, 150, 2.0)])
        self.assertIsNone(res)


LENS = 161.5


def wrap_rad(a):
    return math.atan2(math.sin(a), math.cos(a))


if __name__ == "__main__":
    unittest.main()
