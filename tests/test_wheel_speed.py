"""Tests del lazo de velocidad contra un motor simulado con rozamiento.

Ejecutar (en el PC, sin robot):  python -m unittest discover -s tests -v
"""
import math
import os
import sys
import time
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

from wacli.config import default_config  # noqa: E402
from wacli.core.drive import Drive  # noqa: E402
from wacli.core.wheel_speed import ARRANQUE, FALLO, MARCHA, PARADO, WheelSpeedController  # noqa: E402

CFG = default_config()
MPC = CFG.mm_per_count


class SimWheel:
    """Motor DC + reductora con rozamiento estático (Fs) y dinámico (Fc), en unidades de PWM.
    Velocidad final con PWM u: (u - Fc) / b. Constante de tiempo tau."""

    def __init__(self, Fs=0.60, Fc=0.45, v_max=450.0, tau=0.08, invert_encoder=False):
        self.Fs, self.Fc, self.tau = Fs, Fc, tau
        self.b = (1.0 - Fc) / v_max
        self.v = 0.0
        self.pos = 0.0
        self.u = 0.0
        self.inv = invert_encoder

    # interfaz de Motor
    def set(self, u):
        self.u = u

    def coast(self):
        self.u = 0.0

    def brake(self):
        self.u = 0.0

    def close(self):
        pass

    # interfaz de encoder
    @property
    def count(self):
        c = math.floor(self.pos / MPC)
        return -c if self.inv else c

    def advance(self, dt):
        u, v = self.u, self.v
        if v == 0.0:
            if abs(u) <= self.Fs:
                return
            a = (u - math.copysign(self.Fc, u)) / (self.b * self.tau)
        else:
            a = (u - math.copysign(self.Fc, v) - self.b * v) / (self.b * self.tau)
        nv = v + a * dt
        if v != 0.0 and (nv > 0) != (v > 0):
            nv = 0.0                      # el rozamiento la detiene, no la invierte
        self.v = nv
        self.pos += nv * dt


def run(ctrl, wheel, target, seconds, t0=0.0, rate=50.0, sub=20):
    """Simula `seconds` a `rate` Hz; devuelve el tiempo final y la traza (t, v, u, estado)."""
    trace = []
    t = t0
    for _ in range(int(seconds * rate)):
        wheel.set(ctrl.update(t, wheel.count, target))
        for _ in range(sub):
            wheel.advance(1.0 / rate / sub)
        t += 1.0 / rate
        trace.append((t, ctrl.v_meas, ctrl.u, ctrl.state))
    return t, trace


def new_ctrl():
    w = CFG.left
    return WheelSpeedController(w.forward, w.backward, CFG.control, MPC)


def mean_v(trace, last_s, rate=50.0):
    n = int(last_s * rate)
    return sum(v for _, v, _, _ in trace[-n:]) / n


class TestWheelSpeed(unittest.TestCase):
    def test_sigue_la_velocidad(self):
        c, w = new_ctrl(), SimWheel()
        _, tr = run(c, w, 200.0, 4.0)
        self.assertEqual(c.state, MARCHA)
        self.assertAlmostEqual(mean_v(tr, 1.0), 200.0, delta=6.0)

    def test_marcha_atras(self):
        c, w = new_ctrl(), SimWheel()
        _, tr = run(c, w, -150.0, 4.0)
        self.assertAlmostEqual(mean_v(tr, 1.0), -150.0, delta=6.0)

    def test_arranca_aunque_el_rozamiento_estatico_supere_la_calibracion(self):
        # La rueda necesita 0.80 para despegarse; la calibración dice 0.65.
        c, w = new_ctrl(), SimWheel(Fs=0.80)
        _, tr = run(c, w, 150.0, 1.0)
        self.assertTrue(any(s == ARRANQUE for *_, s in tr))
        self.assertTrue(any(s == MARCHA for *_, s in tr), "no llegó a arrancar")
        _, tr = run(c, w, 150.0, 3.0, t0=1.0)
        self.assertAlmostEqual(mean_v(tr, 1.0), 150.0, delta=6.0)

    def test_compensa_mas_carga(self):
        # Más peso / rozamiento que el modelo: el integral lo compensa.
        c, w = new_ctrl(), SimWheel(Fc=0.60, Fs=0.70)
        _, tr = run(c, w, 150.0, 5.0)
        self.assertAlmostEqual(mean_v(tr, 1.0), 150.0, delta=6.0)

    def test_menos_carga_no_se_dispara(self):
        # Ruedas en el aire: mucho menos rozamiento que en el suelo.
        c, w = new_ctrl(), SimWheel(Fs=0.30, Fc=0.20)
        _, tr = run(c, w, 150.0, 5.0)
        self.assertAlmostEqual(mean_v(tr, 1.0), 150.0, delta=6.0)

    def test_orden_por_debajo_del_minimo_se_eleva_y_avisa(self):
        c, w = new_ctrl(), SimWheel()
        _, tr = run(c, w, 20.0, 4.0)
        self.assertTrue(c.limited)
        self.assertAlmostEqual(mean_v(tr, 1.0), CFG.control.v_min_mm_s, delta=6.0)

    def test_parar(self):
        c, w = new_ctrl(), SimWheel()
        t, _ = run(c, w, 200.0, 2.0)
        _, tr = run(c, w, 0.0, 1.5, t0=t)
        self.assertEqual(c.state, PARADO)
        self.assertEqual(c.u, 0.0)
        self.assertEqual(w.v, 0.0)

    def test_atasco(self):
        c, w = new_ctrl(), SimWheel(Fs=10.0)      # rueda bloqueada
        _, tr = run(c, w, 150.0, 2.0)
        self.assertEqual(c.state, FALLO)
        self.assertEqual(c.fault, "ATASCO")
        self.assertEqual(c.u, 0.0)
        t_fallo = next(t for t, *_, s in tr if s == FALLO)
        self.assertLess(t_fallo, CFG.control.stall_time_s + 0.3)

    def test_encoder_al_reves(self):
        c, w = new_ctrl(), SimWheel(invert_encoder=True)
        run(c, w, 150.0, 2.0)
        self.assertEqual(c.state, FALLO)
        self.assertEqual(c.fault, "DIRECCION")

    def test_tras_fallo_no_se_mueve_hasta_reset(self):
        c, w = new_ctrl(), SimWheel(Fs=10.0)
        t, _ = run(c, w, 150.0, 2.0)
        run(c, w, 150.0, 1.0, t0=t)
        self.assertEqual(c.u, 0.0)
        c.reset()
        self.assertEqual(c.state, PARADO)


class TestDrive(unittest.TestCase):
    def _drive(self, **kw):
        wl, wr = SimWheel(**kw), SimWheel(**kw)
        return Drive(CFG, motors=(wl, wr), encoders=(wl, wr)), wl, wr

    def _sim(self, d, wl, wr, seconds, t0, refresh=None):
        t = t0
        for _ in range(int(seconds * 50)):
            if refresh:
                refresh()
            d.step(t)
            for _ in range(20):
                wl.advance(0.001)
                wr.advance(0.001)
            t += 0.02
        return t

    def test_giro_diferencial(self):
        d, wl, wr = self._drive()
        t0 = time.monotonic()
        d._t_cmd = t0
        # se refresca la orden en cada ciclo con el reloj simulado
        state = {"t": t0}

        def refresh():
            d._target = (100.0, 200.0)
            d._t_cmd = state["t"]
        t = t0
        for _ in range(200):
            refresh()
            d.step(t)
            for _ in range(20):
                wl.advance(0.001)
                wr.advance(0.001)
            t += 0.02
            state["t"] = t
        self.assertAlmostEqual(wl.v, 100.0, delta=10.0)
        self.assertAlmostEqual(wr.v, 200.0, delta=10.0)

    def test_watchdog_para_sin_ordenes(self):
        d, wl, wr = self._drive()
        t0 = time.monotonic()
        d._target, d._t_cmd = (150.0, 150.0), t0
        self._sim(d, wl, wr, 3.0, t0)          # nadie refresca la orden
        self.assertEqual(wl.v, 0.0)
        self.assertEqual(wr.v, 0.0)

    def test_fallo_en_una_rueda_para_las_dos(self):
        wl, wr = SimWheel(), SimWheel(Fs=10.0)
        d = Drive(CFG, motors=(wl, wr), encoders=(wl, wr))
        t0 = time.monotonic()
        state = {"t": t0}

        def refresh():
            d._target, d._t_cmd = (150.0, 150.0), state["t"]
        t = t0
        for _ in range(150):
            refresh()
            d.step(t)
            for _ in range(20):
                wl.advance(0.001)
                wr.advance(0.001)
            t += 0.02
            state["t"] = t
        self.assertEqual(d.fault, "ATASCO")
        self.assertEqual(wl.u, 0.0)
        self.assertEqual(wr.u, 0.0)


if __name__ == "__main__":
    unittest.main()
