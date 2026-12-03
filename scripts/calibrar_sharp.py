#!/usr/bin/env python3
"""Calibración de los dos Sharp GP2Y0A41SK0F (izquierdo CH0, derecho CH3 del MCP3008).

Para cada distancia de la lista, coloca el obstáculo y pulsa Enter: se leen los dos
sensores en bruto (sin tabla ni filtros) durante unos segundos y se guarda:
  - logs/calib_sharp_<fecha>_crudo.csv    todas las lecturas (distancia, t, adc, voltios)
  - logs/calib_sharp_<fecha>_resumen.csv  una fila por distancia y sensor
Al final imprime el resumen completo para copiarlo y pasarlo.

Uso (en la Raspberry, sin pilas de motor hace falta):
    python3 ~/WaCLI/scripts/calibrar_sharp.py
    python3 ~/WaCLI/scripts/calibrar_sharp.py --segundos 3
    python3 ~/WaCLI/scripts/calibrar_sharp.py --distancias 8 15 20

En cada punto: Enter = medir | r = repetir el anterior | s = saltar este | q = terminar
"""
import argparse
import csv
import os
import statistics
import time

import spidev

DISTANCIAS = [4, 5, 8, 10, 12, 15, 20, 24, 28, 32, 36, 40]
CANALES = (("izq", 0), ("der", 3))
VREF = 3.3
CAIDA = 25          # ADC < 25 (casi 0 V): caída de contacto, no una medida


def leer(spi, ch):
    r = spi.xfer2([1, (8 + ch) << 4, 0])
    return ((r[1] & 3) << 8) | r[2]


def percentil(xs, p):
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(p / 100 * len(xs)))]


def medir(spi, segundos):
    datos = []
    t0 = time.monotonic()
    while True:
        t = time.monotonic() - t0
        if t >= segundos:
            break
        datos.append((t, leer(spi, 0), leer(spi, 3)))
    return datos


def resumen(dist, nombre, xs):
    validas = [x for x in xs if x >= CAIDA]
    base = validas or xs
    med = statistics.median(base)
    return {
        "distancia_cm": dist, "sensor": nombre, "n": len(xs),
        "mediana_adc": med, "media_adc": round(statistics.fmean(base), 1),
        "desv_adc": round(statistics.pstdev(base), 1),
        "p5_adc": percentil(base, 5), "p95_adc": percentil(base, 95),
        "min_adc": min(base), "max_adc": max(base),
        "mediana_v": round(med * VREF / 1023, 4),
        "caidas_pct": round(100 * (len(xs) - len(validas)) / len(xs), 2),
    }


def imprimir(filas):
    print(f"{'cm':>4} {'sensor':>6} | {'mediana':>7} {'V':>6} | {'desv':>5} {'p5':>4} {'p95':>4} "
          f"{'min':>4} {'max':>4} | caídas")
    for f in filas:
        print(f"{f['distancia_cm']:>4} {f['sensor']:>6} | {f['mediana_adc']:>7} {f['mediana_v']:>6.3f} | "
              f"{f['desv_adc']:>5} {f['p5_adc']:>4} {f['p95_adc']:>4} {f['min_adc']:>4} {f['max_adc']:>4} | "
              f"{f['caidas_pct']} %")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--distancias", type=float, nargs="+", default=DISTANCIAS)
    ap.add_argument("--segundos", type=float, default=2.0, help="segundos de medida por punto")
    a = ap.parse_args()

    logs = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "logs"))
    os.makedirs(logs, exist_ok=True)
    base = os.path.join(logs, time.strftime("calib_sharp_%Y%m%d_%H%M%S"))
    f_crudo = open(base + "_crudo.csv", "w", newline="")
    w_crudo = csv.writer(f_crudo)
    w_crudo.writerow(["distancia_cm", "t_s", "adc_izq", "adc_der", "v_izq", "v_der"])

    spi = spidev.SpiDev()
    spi.open(0, 0)
    spi.max_speed_hz = 1_000_000

    print("Calibración de los Sharp. Mide la distancia desde la LENTE de los sensores.")
    print("Usa el mismo obstáculo plano para todos los puntos y no lo muevas mientras mide.")
    print(f"Distancias: {', '.join(f'{d:g}' for d in a.distancias)} cm | {a.segundos:g} s por punto\n")

    filas = []
    i = 0
    try:
        while i < len(a.distancias):
            d = a.distancias[i]
            op = input(f"[{i + 1}/{len(a.distancias)}] Obstáculo a {d:g} cm y pulsa Enter "
                       f"(r = repetir anterior, s = saltar, q = terminar): ").strip().lower()
            if op == "q":
                break
            if op == "s":
                i += 1
                continue
            if op == "r":
                if i == 0:
                    continue
                i -= 1
                d = a.distancias[i]
                filas = [f for f in filas if f["distancia_cm"] != d]
                print(f"   Repetimos {d:g} cm: colócalo y pulsa Enter.")
                input()
            datos = medir(spi, a.segundos)
            for t, x, y in datos:
                w_crudo.writerow([d, f"{t:.6f}", x, y, f"{x * VREF / 1023:.4f}", f"{y * VREF / 1023:.4f}"])
            f_crudo.flush()
            nuevas = [resumen(d, n, [r[k + 1] for r in datos]) for k, (n, _) in enumerate(CANALES)]
            filas.extend(nuevas)
            imprimir(nuevas)
            print()
            i += 1
    except KeyboardInterrupt:
        print("\nInterrumpido: se guarda lo medido hasta ahora.")
    finally:
        spi.close()
        f_crudo.close()

    filas.sort(key=lambda f: (f["distancia_cm"], f["sensor"]))
    if filas:
        with open(base + "_resumen.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(filas[0].keys()))
            w.writeheader()
            w.writerows(filas)
    print("\n================ RESUMEN (copia desde aquí) ================")
    imprimir(filas)
    print("============================================================")
    print(f"Crudo:   {base}_crudo.csv")
    print(f"Resumen: {base}_resumen.csv")


if __name__ == "__main__":
    main()
