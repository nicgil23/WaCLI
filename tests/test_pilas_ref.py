"""Tests de la referencia de pilas nuevas por suelo (scripts/test_pilas.py)."""
import os
import sys
import unittest

RAIZ = os.path.join(os.path.dirname(__file__), "..")
sys.path.insert(0, os.path.join(RAIZ, "src"))
sys.path.insert(0, os.path.join(RAIZ, "scripts"))

import test_pilas as tp  # noqa: E402


def pasada(arr, factor=1.0):
    base = {0.70: (160, 170), 0.80: (270, 290), 0.85: (290, 310), 1.00: (380, 400)}
    return arr, {u: ([v[0] * factor, v[1] * factor], [v[0], v[1]]) for u, v in base.items()}


class TestReferencia(unittest.TestCase):
    def test_media_de_dos_pasadas(self):
        ref = tp.referencia_de([pasada(0.60), pasada(0.70, factor=1.1)])
        self.assertAlmostEqual(ref["arranque_pwm"], 0.65)
        self.assertEqual(ref["pasadas"], 2)
        self.assertEqual(ref["vel_izq_der_mm_s"]["1.00"], [399.0, 420.0])     # (380 + 418) / 2 ...
        self.assertEqual(ref["vel_mm_s"]["0.70"], round((168 + 178.5) / 2, 1))

    def test_veredicto_contra_su_referencia(self):
        ref = tp.referencia_de([pasada(0.60)])
        lineas, media = tp.veredicto(*pasada(0.60), ref)
        self.assertAlmostEqual(media, 100.0)
        self.assertIn("BIEN", lineas[-1])
        self.assertIn("PWM 1,00 (máx.)", "\n".join(lineas))
        lineas, media = tp.veredicto(*pasada(0.80, factor=0.6), ref)
        self.assertIn("BAJANDO", lineas[-1])
        self.assertIn("alto: pilas bajas", lineas[0])                        # 0,80 > 0,60 + 0,10
        lineas, media = tp.veredicto(None, pasada(0.6, factor=0.3)[1], ref)
        self.assertIn("AGOTADAS", lineas[-1])

    def test_reserva_sin_potencia_maxima(self):
        lineas, media = tp.veredicto(*pasada(0.65), tp.REF_DEFECTO)
        self.assertIsNotNone(media)
        self.assertNotIn("1,00", "\n".join(lineas))                           # la reserva no la tiene


if __name__ == "__main__":
    unittest.main()
