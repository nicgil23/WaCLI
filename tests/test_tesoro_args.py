"""Tests de los dos modos de scripts/tesoro.py (sólo argumentos, sin hardware).

Ejecutar (en el PC):  python -m unittest discover -s tests -v
"""
import contextlib
import io
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))

import tesoro  # noqa: E402
from wacli.config import cargar_suelos  # noqa: E402

SUELO = sorted(cargar_suelos()["suelos"])[0]


def falla(argv):
    with contextlib.redirect_stderr(io.StringIO()), contextlib.suppress(SystemExit):
        tesoro.argumentos(argv)
        return False
    return True


class TestNormativa(unittest.TestCase):
    def test_casa_2(self):
        a, plan = tesoro.argumentos(["normativa", "2", SUELO, "150", "165"])
        self.assertEqual(plan.arena, (3000.0, 3000.0))
        self.assertEqual(plan.salida[:2], (2700.0, 300.0))
        self.assertAlmostEqual(math.degrees(plan.salida[2]), 180.0)
        self.assertEqual(plan.tesoro, (1500.0, 1650.0))
        self.assertEqual(plan.destino, (300.0, 2700.0))     # casa 4, diagonal opuesta
        self.assertIsNone(plan.destino_th)
        self.assertEqual(plan.suelo, SUELO)

    def test_sin_limite_y_arranque_directo(self):
        for argv in (["normativa", "1", SUELO, "150", "165"],
                     ["libre", "--salida", "30,30,0", "--tesoro", "150,150", "--destino", "270,270"]):
            a, _ = tesoro.argumentos(argv)
            self.assertTrue(math.isinf(a.t_tesoro_max) and math.isinf(a.t_max))
            self.assertEqual(a.arranque, "ya")
        a, _ = tesoro.argumentos(["libre", "--salida", "30,30,0", "--tesoro", "150,150", "--destino", "270,270",
                                  "--t-max", "400"])
        self.assertEqual(a.t_max, 400.0)

    def test_opciones_comunes(self):
        a, _ = tesoro.argumentos(["normativa", "1", SUELO, "150", "165", "--vel", "150",
                                  "--via", "100,60", "--arranque", "ya"])
        self.assertEqual(a.vel, 150.0)
        self.assertEqual(a.via, [(1000.0, 600.0)])
        self.assertEqual(a.arranque, "ya")

    def test_errores(self):
        self.assertTrue(falla(["normativa", "5", SUELO, "150", "165"]))          # casa inexistente
        self.assertTrue(falla(["normativa", "1", "moqueta", "150", "165"]))      # suelo inexistente
        self.assertTrue(falla(["normativa", "1", SUELO, "350", "165"]))          # tesoro fuera
        self.assertTrue(falla(["normativa", "1", SUELO, "150", "165", "--fijo-tesoro", "1.5"]))
        self.assertTrue(falla(["normativa", "1", SUELO, "150", "165", "--arranque", "boton"]))


class TestLibre(unittest.TestCase):
    def test_todo_a_medida(self):
        _, plan = tesoro.argumentos(["libre", "--arena", "200,150", "--salida", "20,20,90",
                                     "--tesoro", "120,90", "--destino", "180,130,-90"])
        self.assertEqual(plan.arena, (2000.0, 1500.0))
        self.assertEqual(plan.salida[:2], (200.0, 200.0))
        self.assertAlmostEqual(math.degrees(plan.salida[2]), 90.0)
        self.assertEqual(plan.tesoro, (1200.0, 900.0))
        self.assertEqual(plan.destino, (1800.0, 1300.0))
        self.assertAlmostEqual(math.degrees(plan.destino_th), -90.0)
        self.assertIsNone(plan.suelo)

    def test_destino_sin_orientacion(self):
        _, plan = tesoro.argumentos(["libre", "--salida", "30,30,0", "--tesoro", "150,150",
                                     "--destino", "270,270", "--suelo", SUELO])
        self.assertEqual(plan.arena, (3000.0, 3000.0))      # por defecto, la de la normativa
        self.assertIsNone(plan.destino_th)
        self.assertEqual(plan.suelo, SUELO)

    def test_errores(self):
        base = ["libre", "--arena", "200,150", "--salida", "20,20,0", "--tesoro", "120,90"]
        self.assertTrue(falla(base))                                                  # falta destino
        self.assertTrue(falla(base + ["--destino", "180,160"]))                       # fuera (alto 150)
        self.assertTrue(falla(base + ["--destino", "180,130", "--via", "250,50"]))    # via fuera
        self.assertTrue(falla(["libre", "--salida", "20,20", "--tesoro", "1,1", "--destino", "2,2"]))  # sin θ
        self.assertTrue(falla(["libre", "--arena", "0,100", "--salida", "0,0,0", "--tesoro", "0,0",
                               "--destino", "0,0"]))


if __name__ == "__main__":
    unittest.main()
