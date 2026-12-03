#!/usr/bin/env python3
"""Muestra en directo los dos CNY70 (A1 = derecho, A2 = izquierdo) y si ven BLANCO o NEGRO.

Pensado para tenerlo abierto mientras se revisan los cables: se actualiza 10 veces por
segundo en la misma línea. Ctrl+C para salir.

Umbrales OFICIALES (calibración del 2026-12-03 con calibrar_cny.py, robot apoyado,
2 s por superficie; ver docs/conexiones_robot.md):
    A1 (derecho):   blanco 692, negro 69 -> umbral 380
    A2 (izquierdo): blanco 710, negro 76 -> umbral 393
Si se recalibra, calibrar_cny.py guarda los nuevos en ~/WaCLI/cny_umbrales.json y este
script los usa en su lugar.
Por debajo del umbral = NEGRO. Una lectura casi a 0 (< 10) suele ser "SIN SEÑAL": el
fototransistor no conduce nada (LED apagado, cable suelto o resistencia sin conectar).

Uso (en la Raspberry; no necesita pilas de motor):
    python3 ~/WaCLI/scripts/ver_cny.py
    python3 ~/WaCLI/scripts/ver_cny.py --umbral-a1 600 --umbral-a2 500
"""
import argparse
import json
import os
import time

import spidev

UMBRAL_A1 = 380.5   # CNY derecho
UMBRAL_A2 = 393.0   # CNY izquierdo
SIN_SENAL = 10
VREF = 3.3


def leer(spi, ch, n=8):
    total = 0
    for _ in range(n):
        r = spi.xfer2([1, (8 + ch) << 4, 0])
        total += ((r[1] & 3) << 8) | r[2]
    return total / n


def barra(v, ancho=20):
    llenos = int(round(v / 1023 * ancho))
    return "#" * llenos + "." * (ancho - llenos)


def estado(v, umbral):
    if v < SIN_SENAL:
        return "SIN SEÑAL"
    return "BLANCO   " if v >= umbral else "NEGRO    "


def main():
    # Si existe, usa la última calibración de calibrar_cny.py
    u1, u2, origen = UMBRAL_A1, UMBRAL_A2, "calibración oficial del 2026-12-03"
    ruta = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "cny_umbrales.json")
    if os.path.exists(ruta):
        with open(ruta) as f:
            cal = json.load(f)
        u1, u2 = cal["umbral"]["A1"], cal["umbral"]["A2"]
        origen = f"calibración del {cal['fecha']}"
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--umbral-a1", type=float, default=u1, help="CNY derecho (A1)")
    ap.add_argument("--umbral-a2", type=float, default=u2, help="CNY izquierdo (A2)")
    a = ap.parse_args()
    print(f"Umbrales: {origen}")

    spi = spidev.SpiDev()
    spi.open(0, 0)
    spi.max_speed_hz = 1_000_000
    sensores = (("DER A1", 1, a.umbral_a1), ("IZQ A2", 2, a.umbral_a2))
    print("CNY70 en directo (Ctrl+C para salir). Umbral: por debajo = NEGRO; < 10 = SIN SEÑAL")
    print(" | ".join(f"{n}: umbral {u:.0f}" for n, _, u in sensores))
    try:
        while True:
            partes = []
            for nombre, ch, umbral in sensores:
                v = leer(spi, ch)
                partes.append(f"{nombre} {v:6.1f} {v * VREF / 1023:4.2f} V [{barra(v)}] {estado(v, umbral)}")
            print("\r" + "  |  ".join(partes), end="", flush=True)
            time.sleep(0.1)
    except KeyboardInterrupt:
        print()
    finally:
        spi.close()


if __name__ == "__main__":
    main()
