"""Tests del mando del control libre (scripts/control_libre.py), sin hardware."""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))

from control_libre import NIVELES, Mando, trocear  # noqa: E402


class TestTeclas(unittest.TestCase):
    def test_flechas_y_letras(self):
        self.assertEqual(trocear("\x1b[A\x1b[Dw3 X"), ["\x1b[A", "\x1b[D", "w", "3", " ", "x"])


class TestMando(unittest.TestCase):
    def test_adelante_mientras_se_mantiene_y_para_al_soltar(self):
        m = Mando(nivel=2)
        v = NIVELES[2][0]
        m.tecla("\x1b[A", 0.0)
        self.assertEqual(m.ruedas(0.4)[0], (v, v))            # aún sin repetición: sigue
        for k in range(10):                                   # la terminal repite cada 33 ms
            m.tecla("\x1b[A", 0.5 + k * 0.033)
        t_suelta = 0.5 + 9 * 0.033
        self.assertEqual(m.ruedas(t_suelta + 0.1)[0], (v, v))
        self.assertEqual(m.ruedas(t_suelta + 0.25)[0], (0.0, 0.0))   # soltada: para en 0,2 s

    def test_una_pulsacion_sola_para_tras_la_espera(self):
        m = Mando()
        m.tecla("d", 0.0)
        vi, vd = m.ruedas(0.3)[0]
        self.assertGreater(vi, 0)
        self.assertLess(vd, 0)                                # gira a la derecha sobre sí mismo
        self.assertEqual(m.ruedas(0.7)[0], (0.0, 0.0))

    def test_obstaculo_frena_delante_pero_no_atras_ni_girar(self):
        m = Mando()
        m.tecla("w", 0.0)
        self.assertEqual(m.ruedas(0.1, obstaculo=True)[0], (0.0, 0.0))
        m.tecla("s", 0.2)
        self.assertLess(m.ruedas(0.3, obstaculo=True)[0][0], 0)
        m.tecla("g", 0.4)                                     # freno desactivado
        m.tecla("w", 0.5)
        self.assertGreater(m.ruedas(0.6, obstaculo=True)[0][0], 0)

    def test_espacio_para_niveles_y_salir(self):
        m = Mando(nivel=1)
        m.tecla("e", 0.0)
        izq, der = m.ruedas(0.1)[0]
        self.assertGreater(izq, der)                          # curva a la derecha
        m.tecla(" ", 0.2)
        self.assertEqual(m.ruedas(0.25)[0], (0.0, 0.0))
        m.tecla("5", 0.3)
        m.tecla("w", 0.3)
        self.assertEqual(m.ruedas(0.35)[0][0], NIVELES[5][0])
        m.tecla("x", 0.4)
        self.assertTrue(m.salir)
        self.assertEqual(m.ruedas(0.45)[0], (0.0, 0.0))


if __name__ == "__main__":
    unittest.main()
