"""Tests de avanzar recto y girar con un robot simulado de ruedas desiguales.

Ejecutar (en el PC, sin robot):  python -m unittest discover -s tests -v
"""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
sys.path.insert(0, os.path.dirname(__file__))

from test_wheel_speed import CFG, MPC, SimWheel  # noqa: E402
from wacli.core.drive import Drive  # noqa: E402
from wacli.core.motion import StraightController, TurnController  # noqa: E402

RATE = 50.0


def planta(u0, K, tau=0.75, Fs=0.66):
    """Modelo ajustado en el suelo: rozamiento en marcha u0, K mm/s por PWM, inercia tau."""
    return dict(Fs=Fs, Fc=u0, v_max=(1 - u0) * K, tau=tau)


class SimRobot:
    def __init__(self, left_kw, right_kw):
        self.wl, self.wr = SimWheel(**left_kw), SimWheel(**right_kw)
        self.drive = Drive(CFG, motors=(self.wl, self.wr), encoders=(self.wl, self.wr))
        self.t = 1000.0

    def run(self, ctrl, max_s=20.0, disturb=None):
        """Bucle equivalente a motion._run, con reloj simulado. Devuelve (sL, sR) finales."""
        d = self.drive
        cL0, cR0 = self.wl.count, self.wr.count
        done = False
        for k in range(int(max_s * RATE)):
            sL = (self.wl.count - cL0) * MPC
            sR = (self.wr.count - cR0) * MPC
            vL, vR, done = ctrl.update(sL, sR, 1 / RATE)
            if done:
                break
            if disturb:
                disturb(k / RATE, self)
            d._target, d._t_cmd = (vL, vR), self.t
            d.step(self.t)
            for _ in range(20):
                self.wl.advance(1 / RATE / 20)
                self.wr.advance(1 / RATE / 20)
            self.t += 1 / RATE
        self.assert_done = done
        self.at_done = ((self.wl.count - cL0) * MPC, (self.wr.count - cR0) * MPC)
        d._target = (0.0, 0.0)
        frenar(self)
        return (self.wl.count - cL0) * MPC, (self.wr.count - cR0) * MPC


def frenar(robot, decel=400.0):
    """Freno activo simulado: deceleración constante `decel` mm/s² hasta pararse (el valor que
    supone ApproachController; el real hay que medirlo en el robot)."""
    for w in (robot.wl, robot.wr):
        w.set(0.0)
    for _ in range(2000):
        for w in (robot.wl, robot.wr):
            if w.v != 0.0:
                nv = w.v - math.copysign(decel * 0.001, w.v)
                w.v = 0.0 if (nv > 0) != (w.v > 0) else nv
                w.pos += w.v * 0.001


def heading_deg(sL, sR):
    return math.degrees((sR - sL) / CFG.track_mm)


# Ruedas desiguales a propósito: la derecha tiene ~30 % menos fuerza
IZQ = planta(0.36, 600)
DER_DEBIL = planta(0.40, 420)


class TestRecto(unittest.TestCase):
    def test_sin_correccion_se_desvia(self):
        """Referencia: con las mismas ruedas desiguales, sin lazo de rumbo se tuerce."""
        r = SimRobot(IZQ, DER_DEBIL)
        ctrl = StraightController(500, 150, kp_h=0.0, ki_h=0.0)
        sL, sR = r.run(ctrl)
        self.assertGreater(abs(heading_deg(sL, sR)), 4.0)

    def test_recto_con_ruedas_desiguales(self):
        r = SimRobot(IZQ, DER_DEBIL)
        sL, sR = r.run(StraightController(500, 150))
        self.assertTrue(r.assert_done)
        self.assertLess(abs(heading_deg(sL, sR)), 2.5)
        self.assertAlmostEqual((sL + sR) / 2, 500, delta=20)

    def test_marcha_atras_recta(self):
        r = SimRobot(IZQ, DER_DEBIL)
        sL, sR = r.run(StraightController(-300, 100))
        self.assertLess(abs(heading_deg(sL, sR)), 2.5)
        self.assertAlmostEqual((sL + sR) / 2, -300, delta=20)

    def test_corrige_un_tiron_en_una_rueda(self):
        """A mitad de camino la rueda izquierda pisa algo que la frena (más rozamiento)."""
        def tiron(t, robot):
            if 1.0 < t < 1.6:
                robot.wl.Fc = 0.60
            else:
                robot.wl.Fc = IZQ["Fc"]
        r = SimRobot(IZQ, DER_DEBIL)
        sL, sR = r.run(StraightController(600, 150), disturb=tiron)
        self.assertLess(abs(heading_deg(sL, sR)), 2.5)


class TestGiro(unittest.TestCase):
    def _gira(self, ang, vel):
        r = SimRobot(IZQ, DER_DEBIL)
        total = 0.0
        for _ in range(3):                      # igual que motion.turn: hasta 3 intentos
            ctrl = TurnController(ang - total, vel, CFG.track_mm, v_min=CFG.control.v_min_mm_s)
            if abs(ctrl.target) <= ctrl.tol:
                break
            sL, sR = r.run(ctrl)
            total += heading_deg(sL, sR)
        return total, r

    def test_giro_90_izquierda(self):
        ang, _ = self._gira(90, 90)
        self.assertAlmostEqual(ang, 90, delta=3)

    def test_giro_90_derecha(self):
        ang, _ = self._gira(-90, 90)
        self.assertAlmostEqual(ang, -90, delta=3)

    def test_giro_pequeno(self):
        ang, _ = self._gira(15, 60)
        self.assertAlmostEqual(ang, 15, delta=3)

    def test_giro_no_desplaza_el_centro(self):
        ctrl = TurnController(180, 90, CFG.track_mm, v_min=CFG.control.v_min_mm_s)
        r = SimRobot(IZQ, DER_DEBIL)
        sL, sR = r.run(ctrl)
        self.assertLess(abs((sL + sR) / 2), 15)


if __name__ == "__main__":
    unittest.main()


class SimSharps:
    """Sharp simulados: distancia = inicial − lo avanzado, con ruido y ~40 ms de retraso.
    ve_izq / ve_der: si cada sensor ve el objeto (False = marca inf, objeto fuera de su cono)."""

    def __init__(self, robot, d0_cm, ve_izq=True, ve_der=True, ruido_cm=0.3, retraso=2):
        import random
        self.r, self.d0, self.ve = robot, d0_cm, (ve_izq, ve_der)
        self.ruido, self.hist = ruido_cm, []
        self.rand = random.Random(1)
        self.retraso = retraso
        self.c0 = (robot.wl.count, robot.wr.count)

    def avance_mm(self):
        return ((self.r.wl.count - self.c0[0]) + (self.r.wr.count - self.c0[1])) / 2 * MPC

    def read_cm(self):
        d = self.d0 - self.avance_mm() / 10
        self.hist.append(d)
        d = self.hist[max(0, len(self.hist) - 1 - self.retraso)]
        if d > 25:
            return (math.inf, math.inf)
        return tuple(max(4.0, d + self.rand.uniform(-self.ruido, self.ruido)) if ve else math.inf
                     for ve in self.ve)


def acercar(robot, sharps, target=8.0, max_mm=450.0):
    from wacli.core.motion import ApproachController
    ctrl = ApproachController(target, 120, v_min=CFG.control.v_min_mm_s, max_mm=max_mm)
    d = robot.drive
    cL0, cR0 = robot.wl.count, robot.wr.count
    for _ in range(int(20 * RATE)):
        sL, sR = (robot.wl.count - cL0) * MPC, (robot.wr.count - cR0) * MPC
        vL, vR, done = ctrl.update(sL, sR, 1 / RATE, min(sharps.read_cm()))
        if done:
            break
        d._target, d._t_cmd = (vL, vR), robot.t
        d.step(robot.t)
        for _ in range(20):
            robot.wl.advance(1 / RATE / 20)
            robot.wr.advance(1 / RATE / 20)
        robot.t += 1 / RATE
    frenar(robot)
    final = sharps.d0 - sharps.avance_mm() / 10
    return ctrl.reason, final, heading_deg((robot.wl.count - cL0) * MPC, (robot.wr.count - cR0) * MPC)


class TestAcercarse(unittest.TestCase):
    def test_pared_a_40cm(self):
        r = SimRobot(IZQ, DER_DEBIL)
        razon, final, rumbo = acercar(r, SimSharps(r, 40))
        self.assertEqual(razon, "OBJETIVO")
        self.assertTrue(7.0 <= final <= 9.5, f"queda a {final:.1f} cm")   # mejor corto que chocar
        self.assertLess(abs(rumbo), 2.5)

    def test_objeto_pequeno_solo_lo_ve_un_sensor(self):
        r = SimRobot(IZQ, DER_DEBIL)
        razon, final, _ = acercar(r, SimSharps(r, 30, ve_der=False))
        self.assertEqual(razon, "OBJETIVO")
        self.assertTrue(7.0 <= final <= 9.5, f"queda a {final:.1f} cm")   # mejor corto que chocar

    def test_sin_objeto_para_a_la_distancia_maxima(self):
        r = SimRobot(IZQ, DER_DEBIL)
        razon, final, _ = acercar(r, SimSharps(r, 200), max_mm=300)
        self.assertEqual(razon, "MAX_DISTANCIA")
        self.assertLess(200 - final, 35)            # unos 30 cm recorridos, no más

    def test_demasiado_cerca_retrocede(self):
        r = SimRobot(IZQ, DER_DEBIL)
        razon, final, _ = acercar(r, SimSharps(r, 5.5))
        self.assertEqual(razon, "OBJETIVO")
        self.assertTrue(7.0 <= final <= 9.5, f"queda a {final:.1f} cm")   # mejor corto que chocar


class TestDeteccionFiable(unittest.TestCase):
    def test_lectura_falsa_suelta_no_para(self):
        from wacli.core.motion import ApproachController
        c = ApproachController(8.0, 250.0, v_min=50.0, max_mm=5000)
        s = 0.0
        for i in range(40):
            d = 8.5 if i == 20 else math.inf          # un pico falso a 8,5 cm
            s += 5.0
            vL, vR, done = c.update(s, s, 0.02, d)
            self.assertFalse(done, f"paró por una lectura suelta (i={i})")
            self.assertGreater(min(vL, vR), 0)

    def test_obstaculo_confirmado_para(self):
        from wacli.core.motion import ApproachController
        c = ApproachController(8.0, 120.0, v_min=50.0, max_mm=5000)
        done = False
        for i in range(10):
            _, _, done = c.update(i * 1.0, i * 1.0, 0.02, 8.2)
            if done:
                break
        self.assertTrue(done)
        self.assertEqual(c.reason, "OBJETIVO")
        self.assertGreaterEqual(i, ApproachController.CONFIRM_N - 1)


class TestModoValido(unittest.TestCase):
    """valid_cm (idea 1): lecturas lejanas sólo frenan; para sólo con 3 seguidas < valid_cm."""

    def _ctrl(self):
        from wacli.core.motion import ApproachController
        return ApproachController(8.0, 200.0, v_min=50.0, max_mm=5000, valid_cm=8.0)

    def test_lejos_frena_pero_no_para(self):
        c = self._ctrl()
        for i in range(30):
            c.feed_sensors(15.0, math.inf)
            vL, vR, done = c.update(i * 4.0, i * 4.0, 0.02, 15.0)
            self.assertFalse(done)
        self.assertLess((vL + vR) / 2, 200.0)        # ha frenado al verlo a 15 cm
        self.assertGreater(min(vL, vR), 0)

    def test_una_lectura_cerca_no_para(self):
        c = self._ctrl()
        for i, d in enumerate([math.inf, 6.0, math.inf, math.inf]):
            c.feed_sensors(d, math.inf)
            _, _, done = c.update(i * 4.0, i * 4.0, 0.02, d)
            self.assertFalse(done)

    def test_tres_cerca_mismo_sensor_para(self):
        c = self._ctrl()
        done = False
        for i, d in enumerate([7.5, 7.4, 7.3]):
            c.feed_sensors(d, math.inf)
            _, _, done = c.update(i * 1.0, i * 1.0, 0.02, d)
        self.assertTrue(done)
        self.assertEqual(c.reason, "OBJETIVO")
