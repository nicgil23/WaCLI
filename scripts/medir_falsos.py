#!/usr/bin/env python3
"""Detecciones falsas de los Sharp: con NADA delante (un pasillo libre), cuánto "ve" cada
sensor, a qué distancia y en rachas de cuántas lecturas.

Por defecto el robot AVANZA recto con move_straight (lazo de velocidad + corrección de
rumbo con los encoders) mientras un hilo lee los dos sensores en bruto (~1500 lecturas/s).
Fases: 1 s quieto con pilas -> avance -> 1 s quieto. El análisis va por fases, para separar
lo que hace el sensor solo de lo que provocan los motores y la vibración.

También simula lo que ve el control: una lectura cada 20 ms (50 Hz) convertida con las
tablas calibradas. Guarda todo en logs/falsos_<fecha>.csv.

Uso (en la Raspberry, pasillo libre por delante: mm + 40 cm como mínimo):
    python3 ~/WaCLI/scripts/medir_falsos.py                    # avanza 1000 mm a 200 mm/s
    python3 ~/WaCLI/scripts/medir_falsos.py --mm 1500 --vel 250
    python3 ~/WaCLI/scripts/medir_falsos.py --quieto --segundos 10   # sin moverse
"""
import argparse
import csv
import math
import os
import statistics
import sys
import threading
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
import spidev  # noqa: E402

from wacli.hal.pi_sharp import TABLE_DER, TABLE_IZQ, adc_to_cm  # noqa: E402

SENSORES = (("izq", TABLE_IZQ), ("der", TABLE_DER))
CICLO = 0.02           # s entre lecturas del control (50 Hz)
CAIDA = 25


class Muestreador(threading.Thread):
    """Lee CH0 y CH3 sin parar (con una pausa mínima para no ahogar el hilo de los motores)."""

    def __init__(self, avance=lambda: 0.0, pausa=0.0005):
        super().__init__(daemon=True)
        self.avance, self.pausa = avance, pausa
        self.fase = "quieto_antes"
        self.filas = []
        self._seguir = True
        self.spi = spidev.SpiDev()
        self.spi.open(0, 0)
        self.spi.max_speed_hz = 1_000_000
        self.t0 = time.monotonic()

    def _leer(self, ch):
        r = self.spi.xfer2([1, (8 + ch) << 4, 0])
        return ((r[1] & 3) << 8) | r[2]

    def run(self):
        while self._seguir:
            x, y = self._leer(0), self._leer(3)
            cl, cr = self._leer(1), self._leer(2)          # CNY70 izq / der (suelo)
            self.filas.append((time.monotonic() - self.t0, x, y, cl, cr, self.avance(), self.fase))
            time.sleep(self.pausa)

    def parar(self):
        self._seguir = False
        self.join(timeout=1.0)
        self.spi.close()


def rachas(flags):
    out, n = [], 0
    for f in flags:
        if f:
            n += 1
        elif n:
            out.append(n)
            n = 0
    if n:
        out.append(n)
    return out


def pct(xs, p):
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(p / 100 * len(xs)))]


def analizar(titulo, filas):
    if len(filas) < 10:
        return
    dur = filas[-1][0] - filas[0][0]
    ctrl, t_sig = [], filas[0][0]
    for r in filas:                              # lo que vería el bucle de control
        if r[0] >= t_sig:
            ctrl.append(r)
            t_sig += CICLO
    print(f"\n##### {titulo}: {dur:.1f} s, {len(filas)} lecturas, avance "
          f"{filas[0][5]:.0f} -> {filas[-1][5]:.0f} mm #####")
    for k, (nombre, tabla) in enumerate(SENSORES):
        adc = [r[k + 1] for r in filas]
        validas = [v for v in adc if v >= CAIDA] or adc
        cms = [adc_to_cm(v, tabla) for v in validas]
        vistas = [c for c in cms if not math.isinf(c)]
        print(f"  {nombre}: ADC mediana {statistics.median(validas):.0f} | p5 {pct(validas, 5)} "
              f"p95 {pct(validas, 95)} p99 {pct(validas, 99)} max {max(validas)} | "
              f"caídas {100 * (len(adc) - len(validas)) / len(adc):.2f} % | umbral 'nada' ADC {tabla[-1][0]}")
        linea = f"     ven algo (bruto) {100 * len(vistas) / len(adc):.2f} %"
        if vistas:
            linea += (f" | mediana {statistics.median(vistas):.1f} cm, más cerca {min(vistas):.1f} cm"
                      f" | < 20 cm {100 * sum(c < 20 for c in vistas) / len(adc):.2f} %"
                      f" | < 12 cm {100 * sum(c < 12 for c in vistas) / len(adc):.2f} %")
        print(linea)
        flags = []
        for r in ctrl:
            v = r[k + 1]
            flags.append(v >= CAIDA and not math.isinf(adc_to_cm(v, tabla)))
        rs = rachas(flags)
        linea = f"     a ritmo de control: ven algo {100 * sum(flags) / max(len(flags), 1):.1f} % de {len(flags)} ciclos"
        if rs:
            linea += (f" | rachas {len(rs)}, la más larga {max(rs)} ({max(rs) * CICLO * 1000:.0f} ms)"
                      f" | rachas >= 4 seguidas (pararían el robot): {sum(r >= 4 for r in rs)}")
        print(linea)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--quieto", action="store_true", help="no mover el robot")
    ap.add_argument("--segundos", type=float, default=10.0, help="sólo con --quieto")
    ap.add_argument("--mm", type=float, default=1000.0, help="distancia a avanzar")
    ap.add_argument("--vel", type=float, default=200.0, help="mm/s")
    a = ap.parse_args()

    if a.quieto:
        m = Muestreador()
        m.start()
        print(f"Midiendo {a.segundos:g} s quieto con NADA delante...")
        time.sleep(a.segundos)
        m.parar()
    else:
        from wacli.config import default_config
        from wacli.core.drive import Drive
        from wacli.core.motion import move_straight, wait_stopped
        cfg = default_config()
        print(f"Robot EN EL SUELO en un pasillo libre: avanza {a.mm:.0f} mm a {a.vel:.0f} mm/s midiendo.")
        with Drive(cfg) as robot:
            mpc = cfg.mm_per_count
            c0 = (robot.encoders[0].count, robot.encoders[1].count)

            def avance():
                return ((robot.encoders[0].count - c0[0]) + (robot.encoders[1].count - c0[1])) / 2 * mpc

            m = Muestreador(avance)
            m.start()
            try:
                time.sleep(1.0)
                m.fase = "avanzando"
                r = move_straight(robot, a.mm, a.vel)
                wait_stopped(robot)
                m.fase = "quieto_despues"
                time.sleep(1.0)
            except KeyboardInterrupt:
                robot.emergency_stop()
                print("\nParado.")
                r = None
            finally:
                m.parar()
        if r:
            print(f"Avance: {r['result']} | {r['distance_mm']:.0f} mm | rumbo {r['heading_deg']:+.1f}°")

    filas = m.filas
    logs = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "logs"))
    os.makedirs(logs, exist_ok=True)
    ruta = os.path.join(logs, time.strftime("falsos_%Y%m%d_%H%M%S.csv"))
    with open(ruta, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "fase", "avance_mm", "adc_izq", "adc_der", "cm_izq", "cm_der",
                    "cny_izq", "cny_der"])
        for t, x, y, cl, cr, av, fase in filas:
            w.writerow([f"{t:.6f}", fase, f"{av:.1f}", x, y,
                        f"{adc_to_cm(x, TABLE_IZQ):.1f}", f"{adc_to_cm(y, TABLE_DER):.1f}", cl, cr])

    for fase in ("quieto_antes", "avanzando", "quieto_despues"):
        analizar(fase, [r for r in filas if r[6] == fase])
    print(f"\nCSV: {ruta}")


if __name__ == "__main__":
    main()
