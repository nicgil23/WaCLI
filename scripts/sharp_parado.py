#!/usr/bin/env python3
"""Diagnóstico de los dos Sharp con el robot PARADO (motores sin usar).

Lee los dos en bruto durante --segundos, enseña en directo lo que mide cada uno (5 veces por
segundo) y lo guarda todo en logs/sharp_parado_<fecha>.csv. Con el robot quieto, un sensor
bien conectado no da NI caídas, NI saturaciones, NI saltos: si el derecho los da, es la
conexión o la alimentación, no el movimiento.

Mientras corre puedes tocar o mover los cables del Sharp derecho, uno a uno, y ver en directo
en cuál aparecen los avisos ("<-- !"). Pon delante de los dos sensores el mismo obstáculo a
la misma distancia (por ejemplo una pared a 15 cm) para poder compararlos.

Uso (en la Raspberry; no hace falta encender las pilas de los motores, pero si se quiere ver
el efecto de la alimentación de los motores, mejor con pilas puestas):
    python3 ~/WaCLI/scripts/sharp_parado.py
    python3 ~/WaCLI/scripts/sharp_parado.py --segundos 60
"""
import argparse
import time

from diag_sharp_comun import Directo, Muestreador, resumen


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--segundos", type=float, default=20.0)
    a = ap.parse_args()

    m = Muestreador("sharp_parado")
    m.fase = "parado"
    d = Directo(m)
    print(f"Midiendo los dos Sharp {a.segundos:g} s con el robot parado (Ctrl+C para acabar antes)...")
    m.start()
    d.start()
    try:
        time.sleep(a.segundos)
    except KeyboardInterrupt:
        pass
    d.parar()
    ruta = m.parar()
    resumen(m, ruta)


if __name__ == "__main__":
    main()
