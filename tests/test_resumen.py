"""Tests del resumen del recorrido (src/wacli/resumen.py) y del cálculo de la escala."""
import csv
import os
import sys
import tempfile
import unittest

RAIZ = os.path.join(os.path.dirname(__file__), "..")
sys.path.insert(0, os.path.join(RAIZ, "src"))
sys.path.insert(0, os.path.join(RAIZ, "scripts"))

from wacli.resumen import resumir, ultimo_csv  # noqa: E402

CAMPOS = "t_s,fase,x_mm,y_mm,th_deg,cx_mm,cy_mm,sharp_izq_cm,sharp_der_cm,v_izq,v_der,evento".split(",")


def fila(t, cx, cy, ev="", th=0.0, fase="ida"):
    return dict(t_s=t, fase=fase, x_mm=cx - 62, y_mm=cy, th_deg=th, cx_mm=cx, cy_mm=cy,
                sharp_izq_cm="inf", sharp_der_cm="inf", v_izq=0, v_der=0, evento=ev)


class TestResumen(unittest.TestCase):
    def escribir(self, filas):
        d = tempfile.mkdtemp()
        ruta = os.path.join(d, "tesoro_20261209_120000.csv")
        with open(ruta, "w", encoding="utf-8", newline="") as f:
            w = csv.DictWriter(f, CAMPOS)
            w.writeheader()
            w.writerows(filas)
        return d, ruta

    def test_metricas(self):
        filas = [fila(0.0, 300, 300),
                 fila(2.0, 500, 300, "obstáculo (izq 20.0 cm, der inf cm)"),
                 fila(4.0, 500, 300, "sigue ahí: rodeo"),
                 fila(5.0, 520, 300, "obstáculo (izq 18.0 cm, der 19.0 cm)"),   # el mismo obstáculo
                 fila(6.0, 600, 900, "roce: lateral"),
                 fila(10.0, 1000, 300, "en TESORO: error según odometría 1.5 cm"),
                 fila(10.0, 1000, 300, "¡TESORO! L1 fijo", fase="tesoro"),
                 fila(14.0, 1000, 300, "voy a CASA DESTINO", fase="vuelta"),
                 fila(24.0, 1000, 1300, "en CASA DESTINO: error según odometría 2.0 cm", fase="vuelta"),
                 fila(24.0, 1000, 1300, "FIN (LLEGADO): parado", fase="fin")]
        d, ruta = self.escribir(filas)
        self.assertEqual(ultimo_csv(d), ruta)
        r = resumir(ruta)
        self.assertIn("FIN (LLEGADO)", r)
        self.assertIn("Obstáculos distintos: 1", r)
        self.assertIn("rodeos: 1", r)
        self.assertIn("roces: 1", r)
        self.assertIn("tesoro 1.5 cm, casa 2.0 cm", r)
        self.assertRegex(r, r"parada en el tesoro\s+4\.0 s")
        self.assertRegex(r, r"tesoro -> casa\s+10\.0 s\s+100 cm\s+media\s+10\.0 cm/s")

    def test_sin_csv(self):
        self.assertIn("No hay", resumir(ultimo_csv(tempfile.mkdtemp())))


class TestEscala(unittest.TestCase):
    def test_escala_nueva(self):
        from calibrar_distancia import escala_nueva
        self.assertAlmostEqual(escala_nueva(1030, 687), 1.4993, places=3)   # caso real del 2026-12-08
        with self.assertRaises(ValueError):
            escala_nueva(1000, 0)


if __name__ == "__main__":
    unittest.main()
