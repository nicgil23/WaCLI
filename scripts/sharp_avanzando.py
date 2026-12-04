#!/usr/bin/env python3
"""Diagnóstico de los dos Sharp con el robot AVANZANDO en línea recta.

Fases: 2 s quieto (motores encendidos pero parados) -> avance recto de --mm con
move_straight -> 2 s quieto. Lee los dos Sharp en bruto todo el rato, enseña en directo lo que
mide cada uno (5 veces por segundo) y lo guarda en logs/sharp_avanzando_<fecha>.csv con la
fase y los mm avanzados. El resumen va por fases: si el derecho sólo falla al avanzar, son
las vibraciones moviendo un cable suelto o el ruido de los motores.

El robot NO frena ante obstáculos: necesita --mm + 40 cm libres por delante. Para comparar
los dos sensores, lo ideal es avanzar hacia una pared lejana (empezando a > --mm + 10 cm).

Uso (en la Raspberry, robot en el suelo y pilas de motor puestas):
    python3 ~/WaCLI/scripts/sharp_avanzando.py                 # 800 mm a 150 mm/s
    python3 ~/WaCLI/scripts/sharp_avanzando.py --mm 1200 --vel 200
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
from diag_sharp_comun import Directo, Muestreador, resumen  # noqa: E402
from wacli.config import default_config  # noqa: E402
from wacli.core.drive import Drive  # noqa: E402
from wacli.core.motion import move_straight, wait_stopped  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mm", type=float, default=800.0, help="distancia a avanzar")
    ap.add_argument("--vel", type=float, default=150.0, help="mm/s")
    a = ap.parse_args()

    cfg = default_config()
    with Drive(cfg) as robot:
        c0 = [e.count for e in robot.encoders]

        def avance():
            return sum((e.count - c) for e, c in zip(robot.encoders, c0)) / 2 * cfg.mm_per_count

        m = Muestreador("sharp_avanzando", avance)
        d = Directo(m)
        print(f"Quieto 2 s -> avanzar {a.mm:.0f} mm a {a.vel:.0f} mm/s -> quieto 2 s (Ctrl+C para parar)")
        m.start()
        d.start()
        try:
            m.fase = "quieto_antes"
            time.sleep(2.0)
            m.fase = "avanzando"
            r = move_straight(robot, a.mm, a.vel)
            robot.stop()
            wait_stopped(robot)
            m.fase = "quieto_despues"
            time.sleep(2.0)
            print(f"Avance: {r['result']}, {r['distance_mm']:.0f} mm")
        except KeyboardInterrupt:
            robot.brake(0.2)
            time.sleep(0.3)
            print("\nInterrumpido.")
        finally:
            d.parar()
            ruta = m.parar()
    resumen(m, ruta)


if __name__ == "__main__":
    main()
