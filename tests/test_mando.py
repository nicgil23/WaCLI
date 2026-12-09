"""Tests del mando de PS5 (src/wacli/mando.py): del estado del mando a la orden."""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

from wacli.mando import (ATRAS, GIRO_MAX, GIRO_MIN, NIVELES, V_MIN, Entrada, ordenar)  # noqa: E402


class TestMando(unittest.TestCase):
    def test_suelto_parado(self):
        self.assertEqual(ordenar(Entrada(lx=0.05)).modo, "parado")

    def test_la_presion_del_r2_es_la_velocidad(self):
        poco = ordenar(Entrada(r2=0.06))
        medio = ordenar(Entrada(r2=0.52))
        fondo = ordenar(Entrada(r2=1.0))
        self.assertEqual(fondo.modo, "recto")
        self.assertAlmostEqual(poco.izq, V_MIN, delta=3)              # un poco = lo más lento útil
        self.assertAlmostEqual(fondo.izq, NIVELES[2])                 # a fondo = el máximo del nivel
        self.assertAlmostEqual(medio.izq, (V_MIN + NIVELES[2]) / 2, delta=3)
        self.assertEqual(fondo.izq, fondo.der)
        self.assertAlmostEqual(ordenar(Entrada(r2=1.0, nivel=5)).izq, NIVELES[5])

    def test_l2_marcha_atras_limitada(self):
        o = ordenar(Entrada(l2=1.0))
        self.assertAlmostEqual(o.izq, -NIVELES[2] * ATRAS)

    def test_curva_proporcional_y_sin_pasar_el_tope(self):
        suave = ordenar(Entrada(r2=1.0, lx=0.4))
        cerrada = ordenar(Entrada(r2=1.0, lx=1.0))
        self.assertEqual(cerrada.modo, "curva")
        self.assertGreater(cerrada.izq, cerrada.der)                  # stick a la derecha
        self.assertLessEqual(max(cerrada.izq, cerrada.der), NIVELES[2] + 1e-6)
        self.assertAlmostEqual(cerrada.der / cerrada.izq, 0.25)
        self.assertGreater(suave.der / suave.izq, cerrada.der / cerrada.izq)
        izq = ordenar(Entrada(r2=1.0, lx=-1.0))
        self.assertGreater(izq.der, izq.izq)

    def test_stick_sin_acelerar_no_hace_nada(self):
        self.assertEqual(ordenar(Entrada(lx=1.0)).modo, "parado")

    def test_cuadrado_giro_en_el_sitio_proporcional(self):
        self.assertEqual(ordenar(Entrada(cuadrado=True, r2=1.0)).modo, "parado")   # sin stick, quieto
        lento = ordenar(Entrada(cuadrado=True, lx=0.12, r2=1.0))                  # los gatillos no cuentan
        rapido = ordenar(Entrada(cuadrado=True, lx=1.0))
        self.assertEqual(rapido.modo, "giro")
        self.assertAlmostEqual(rapido.izq, GIRO_MAX)
        self.assertAlmostEqual(rapido.der, -GIRO_MAX)                 # derecha: izq adelante, der atrás
        self.assertAlmostEqual(lento.izq, GIRO_MIN, delta=5)
        izq = ordenar(Entrada(cuadrado=True, lx=-1.0))
        self.assertLess(izq.izq, 0)
        self.assertGreater(izq.der, 0)

    def test_circulo_manda_sobre_todo(self):
        self.assertEqual(ordenar(Entrada(circulo=True, r2=1.0, cuadrado=True, lx=1)).modo, "PARADA")

    def test_ida_y_vuelta_por_la_red_y_valores_fuera_de_rango(self):
        e = Entrada(r2=0.5, lx=-0.3, cuadrado=True, nivel=4, freno=False)
        self.assertEqual(Entrada.de_dict(e.a_dict()), e)
        raro = Entrada.de_dict({"r2": 7, "lx": -3, "n": 99})
        self.assertEqual((raro.r2, raro.lx, raro.nivel), (1.0, -1.0, 5))


if __name__ == "__main__":
    unittest.main()
