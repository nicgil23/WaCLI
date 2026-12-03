#!/usr/bin/env python3
"""Calibración de los dos CNY70 (A1 = derecho, A2 = izquierdo): blanco, negro y umbral.

Pasos (cada uno mide ~2 s y pulsa Enter para empezar):
  1. Los DOS sensores sobre BLANCO.
  2. Los DOS sensores sobre NEGRO (la línea).
  3. (Opcional) sobre el SUELO normal, para saber cómo lo clasifica.
Umbral de cada sensor = punto medio entre su blanco y su negro. Comprueba además que haya
margen: el blanco más bajo debe quedar por encima del umbral y el negro más alto por debajo.

Guarda los umbrales en ~/WaCLI/cny_umbrales.json (los usa ver_cny.py automáticamente) y
el detalle en logs/calib_cny_<fecha>.csv.

IMPORTANTE: calibra con el robot APOYADO en sus ruedas (el sensor a su altura real, ~2-3 mm
del suelo) y con la MISMA luz con la que se va a usar. No calibres a oscuras.

Uso (en la Raspberry, no necesita pilas de motor):
    python3 ~/WaCLI/scripts/calibrar_cny.py
"""
import csv
import json
import os
import statistics
import time

import spidev

SENSORES = (("der", "A1", 1), ("izq", "A2", 2))
VREF = 3.3
BASE = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
RUTA_UMBRALES = os.path.join(BASE, "cny_umbrales.json")


def leer(spi, ch):
    r = spi.xfer2([1, (8 + ch) << 4, 0])
    return ((r[1] & 3) << 8) | r[2]


def medir(spi, segundos=2.0):
    datos = {n: [] for n, _, _ in SENSORES}
    t0 = time.monotonic()
    while time.monotonic() - t0 < segundos:
        for n, _, ch in SENSORES:
            datos[n].append(leer(spi, ch))
        time.sleep(0.002)
    return datos


def stats(xs):
    s = sorted(xs)
    return {"mediana": statistics.median(s), "p5": s[len(s) // 20], "p95": s[19 * len(s) // 20],
            "min": s[0], "max": s[-1], "n": len(s)}


def main():
    spi = spidev.SpiDev()
    spi.open(0, 0)
    spi.max_speed_hz = 1_000_000
    print(__doc__.split("Uso")[0])
    res = {}
    try:
        for clave, texto, opcional in (("blanco", "los DOS sensores sobre BLANCO", False),
                                       ("negro", "los DOS sensores sobre NEGRO", False),
                                       ("suelo", "los DOS sensores sobre el SUELO normal", True)):
            extra = " (s = saltar)" if opcional else ""
            op = input(f"Pon {texto} y pulsa Enter{extra}: ").strip().lower()
            if opcional and op == "s":
                continue
            d = medir(spi)
            res[clave] = {n: stats(x) for n, x in d.items()}
            for n, pin, _ in SENSORES:
                s = res[clave][n]
                print(f"   {n} ({pin}): mediana {s['mediana']:.0f} ({s['mediana'] * VREF / 1023:.2f} V) "
                      f"| p5 {s['p5']} p95 {s['p95']} | min {s['min']} max {s['max']}")
    except KeyboardInterrupt:
        print("\nCancelado: no se guarda nada.")
        return
    finally:
        spi.close()

    print("\n================ RESULTADO ================")
    umbrales = {}
    for n, pin, _ in SENSORES:
        b, k = res["blanco"][n], res["negro"][n]
        u = (b["mediana"] + k["mediana"]) / 2
        umbrales[pin] = round(u, 1)
        contraste = b["mediana"] - k["mediana"]
        margen_b = b["p5"] - u          # cuánto sobra por arriba (blanco)
        margen_n = u - k["p95"]         # cuánto sobra por abajo (negro)
        print(f"{n} ({pin}): blanco {b['mediana']:.0f} | negro {k['mediana']:.0f} | contraste {contraste:.0f} "
              f"-> UMBRAL {u:.0f} | margen blanco {margen_b:+.0f}, negro {margen_n:+.0f}")
        if contraste < 100:
            print(f"   ¡OJO! Contraste muy bajo: acerca el sensor al suelo (2-3 mm) o revisa el LED.")
        elif min(margen_b, margen_n) < 20:
            print(f"   ¡OJO! Poco margen: algún blanco o negro queda cerca del umbral.")
        if "suelo" in res:
            s = res["suelo"][n]["mediana"]
            print(f"   suelo: {s:.0f} -> se clasifica como {'BLANCO' if s >= u else 'NEGRO'}")

    with open(RUTA_UMBRALES, "w") as f:
        json.dump({"fecha": time.strftime("%Y-%m-%d %H:%M"), "umbral": umbrales,
                   "medidas": res}, f, indent=2)
    os.makedirs(os.path.join(BASE, "logs"), exist_ok=True)
    ruta_csv = os.path.join(BASE, "logs", time.strftime("calib_cny_%Y%m%d_%H%M%S.csv"))
    with open(ruta_csv, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["superficie", "sensor", "pin", "mediana", "p5", "p95", "min", "max", "n"])
        for clave, porsensor in res.items():
            for n, pin, _ in SENSORES:
                s = porsensor[n]
                w.writerow([clave, n, pin, s["mediana"], s["p5"], s["p95"], s["min"], s["max"], s["n"]])
    print(f"\nUmbrales guardados en {RUTA_UMBRALES} (ver_cny.py los usa automáticamente)")
    print(f"Detalle: {ruta_csv}")


if __name__ == "__main__":
    main()
