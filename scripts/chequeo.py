#!/usr/bin/env python3
"""Chequeo rápido antes de salir (unos 2 s, NO mueve el robot): ¿se ha caído algo?

  - Sharp (CH0 izquierdo, CH3 derecho): distancia, caídas a 0 V (contacto flojo) y
    saturaciones (lecturas falsas); con nada delante leen "lejos", y es normal.
  - CNY70 (A1 derecho, A2 izquierdo): lectura, BLANCO/NEGRO según cny_umbrales.json y si les
    llega señal (casi 0 = cable suelto o LED apagado).
  - Raspberry: si ha tenido baja tensión (vcgencmd get_throttled).
  - Suelo por defecto de suelos.json ("actual") y versión desplegada.

Termina con código 0 si todo está bien y 1 si hay avisos.

Uso (en la Raspberry):  python3 ~/WaCLI/scripts/chequeo.py
"""
import json
import os
import statistics as st
import subprocess
import sys
import time

RAIZ = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.join(RAIZ, "src"))
from wacli.config import cargar_suelos, default_config  # noqa: E402
from wacli.hal.pi_sharp import TABLE_DER, TABLE_IZQ, adc_to_cm  # noqa: E402

CAIDA, SATURADO = 25, 900
UMBRAL_CNY = {"A1": 380.0, "A2": 393.0}           # oficiales del 2026-12-03 si no hay json


def leer_canales(segundos=1.5):
    import spidev
    spi = spidev.SpiDev()
    spi.open(0, 0)
    spi.max_speed_hz = 1_000_000

    def adc(ch):
        r = spi.xfer2([1, (8 + ch) << 4, 0])
        return ((r[1] & 3) << 8) | r[2]

    datos = {ch: [] for ch in (0, 1, 2, 3)}
    t0 = time.monotonic()
    while time.monotonic() - t0 < segundos:
        for ch in datos:
            datos[ch].append(adc(ch))
        time.sleep(0.002)
    spi.close()
    return datos


def main():
    avisos = []
    print("Chequeo rápido (el robot no se mueve)...")
    datos = leer_canales()

    print("\nSharp:")
    for nombre, ch, tabla in (("izquierdo (CH0)", 0, TABLE_IZQ), ("derecho   (CH3)", 3, TABLE_DER)):
        v = datos[ch]
        caidas = 100 * sum(x < CAIDA for x in v) / len(v)
        sat = sum(x >= SATURADO for x in v)
        m = st.median(v)
        cm = adc_to_cm(m, tabla)
        dist = "nada delante (lejos)" if m < CAIDA or cm == float("inf") else f"{cm:.1f} cm"
        ok = caidas < 2.0 or m < CAIDA                # con nada delante casi todo son "caídas": normal
        ok = ok and sat == 0
        print(f"  {nombre}: {dist:22s} caídas {caidas:4.1f} %   saturaciones {sat:3d}   "
              f"{'OK' if ok else 'AVISO'}")
        if not ok:
            avisos.append(f"Sharp {nombre.split()[0]}: {'saturaciones' if sat else 'caídas'} (¿cable o conector?)")

    print("\nCNY70:")
    umbrales = dict(UMBRAL_CNY)
    origen = "umbrales oficiales del 2026-12-03"
    ruta = os.path.join(RAIZ, "cny_umbrales.json")
    if os.path.exists(ruta):
        with open(ruta, encoding="utf-8") as f:
            cal = json.load(f)
        umbrales = {k: float(cal["umbral"][k]) for k in ("A1", "A2")}
        origen = f"cny_umbrales.json ({cal.get('fecha', '?')})"
    for nombre, ch, clave in (("derecho   (A1)", 1, "A1"), ("izquierdo (A2)", 2, "A2")):
        m = st.median(datos[ch])
        if m < 10:
            estado, ok = "SIN SEÑAL", False
        else:
            estado, ok = ("BLANCO" if m >= umbrales[clave] else "NEGRO"), True
        print(f"  {nombre}: {m:5.0f}  (umbral {umbrales[clave]:.0f}) -> {estado:9s} {'OK' if ok else 'AVISO'}")
        if not ok:
            avisos.append(f"CNY {nombre.split()[0]} sin señal")
    print(f"  calibración: {origen}")

    print("\nRaspberry:")
    try:
        out = subprocess.run(["vcgencmd", "get_throttled"], capture_output=True, text=True, timeout=3).stdout.strip()
        valor = int(out.split("=")[1], 16)
    except (OSError, IndexError, ValueError, subprocess.SubprocessError):
        out, valor = "(no disponible)", 0
    if valor & 0x1:
        avisos.append("Raspberry con BAJA TENSIÓN ahora mismo (power bank)")
    elif valor & 0x10000:
        avisos.append("la Raspberry ha tenido baja tensión desde que se encendió (power bank)")
    print(f"  {out}  {'OK' if valor == 0 else 'AVISO'}")

    datos_suelos = cargar_suelos()
    actual = datos_suelos.get("actual")
    perfil = datos_suelos.get("suelos", {}).get(actual, {})
    cfg = default_config()
    print(f"\nSuelo por defecto: '{actual}' (vía izq. {perfil.get('track_izq_mm', perfil.get('track_mm', '?'))} mm, "
          f"dcha. {perfil.get('track_der_mm', perfil.get('track_mm', '?'))} mm, escala de distancia "
          f"{cfg.distance_scale:.3f}, calibrado {perfil.get('fecha', '?')})")
    ruta_v = os.path.join(RAIZ, "VERSION")
    print(f"Versión: {open(ruta_v, encoding='utf-8').read().strip() if os.path.exists(ruta_v) else 'sin desplegar'}")

    if avisos:
        print(f"\n{len(avisos)} AVISO(S):")
        for a in avisos:
            print(f"  - {a}")
        sys.exit(1)
    print("\nTODO OK.")


if __name__ == "__main__":
    main()
