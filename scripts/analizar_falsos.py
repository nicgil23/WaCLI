#!/usr/bin/env python3
"""Evalúa, sobre registros reales, dos ideas para eliminar las detecciones falsas de los Sharp.

IDEA 1 — sólo es obstáculo válido si un mismo sensor lo ve a < VALIDO_CM en N lecturas
seguidas (a ritmo de control, 50 Hz, con el mismo filtro que SharpPair). Se cuentan los
disparos falsos en el pasillo (falsos_*.csv) y, con la calibración (calib_sharp_*_crudo.csv),
si sigue detectando obstáculos reales y a qué distancias.

IDEA 2 — el fondo del Sharp (lo que lee sin obstáculo) depende del suelo / la luz; los CNY70
miran el suelo. Se ajusta  sharp_fondo ≈ a + b·cny  con la primera mitad del recorrido y se
prueba en la segunda. Se prueba también con desfase: el Sharp mira ~20 cm por delante y el CNY
pasa por ese suelo después (eso no se puede usar en tiempo real: sería mirar al futuro).

Uso (en el PC, necesita numpy):
    python scripts/analizar_falsos.py logs/falsos_X.csv [más.csv] [--calib logs/calib_..._crudo.csv]
"""
import argparse
import csv
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
# Tablas copiadas de wacli/hal/pi_sharp.py (ese módulo importa spidev, que no hay en el PC)
TABLE_IZQ = [(726, 4.0), (665, 5.0), (444, 8.0), (352, 10.0), (289, 12.0), (228, 15.0),
             (167, 20.0), (138, 24.0), (120, 28.0), (96, 32.0), (83, 36.0), (71, 40.0)]
TABLE_DER = [(729, 4.0), (677, 5.0), (451, 8.0), (365, 10.0), (305, 12.0), (240, 15.0),
             (187, 20.0), (158, 24.0), (139, 28.0), (121, 32.0), (109, 36.0), (103, 40.0)]
TABLAS = {"izq": TABLE_IZQ, "der": TABLE_DER}
CICLO = 0.02
CAIDA = 25
VALIDO_CM = 10.0


def adc_to_cm(adc, table):
    if adc >= table[0][0]:
        return table[0][1]
    if adc <= table[-1][0]:
        return math.inf
    for (a1, d1), (a2, d2) in zip(table, table[1:]):
        if a2 <= adc <= a1:
            return d1 + (adc - a1) * (d2 - d1) / (a2 - a1)


def cm_to_adc(cm, table):
    for (a1, d1), (a2, d2) in zip(table, table[1:]):
        if d1 <= cm <= d2:
            return a1 + (cm - d1) * (a2 - a1) / (d2 - d1)
    return table[-1][0]


def cargar(ruta):
    with open(ruta) as f:
        return list(csv.DictReader(f))


def a_ritmo_control(filas, tkey="t_s"):
    out, t_sig = [], None
    for r in filas:
        t = float(r[tkey])
        if t_sig is None or t >= t_sig:
            out.append(r)
            t_sig = (t if t_sig is None else t_sig) + CICLO
    return out


def filtrar(adcs, ts, ventana=3, hold=0.3):
    """El mismo filtro que SharpPair: descarta caídas (mantiene el último bueno 0,3 s) y
    mediana de las 3 últimas."""
    out, hist, ultimo = [], [], (None, None)
    for a, t in zip(adcs, ts):
        if a < CAIDA:
            a = ultimo[1] if ultimo[1] is not None and t - ultimo[0] <= hold else 0
        else:
            ultimo = (t, a)
        hist = (hist + [a])[-ventana:]
        out.append(sorted(hist)[len(hist) // 2])
    return out


def disparos(cms, n, max_cm, spread):
    """Número de veces que se confirma un obstáculo (flancos de subida) con la regla:
    las n últimas lecturas < max_cm y que difieran <= spread cm."""
    ev, prev = 0, False
    for i in range(len(cms)):
        w = cms[max(0, i - n + 1):i + 1]
        conf = len(w) == n and all(c < max_cm for c in w) and max(w) - min(w) <= spread
        if conf and not prev:
            ev += 1
        prev = conf
    return ev


REGLAS = [  # (nombre, n, max_cm, spread)
    ("actual: 4 seguidas < 40 cm", 4, 40.0, 4.0),
    ("4 seguidas < 25 cm", 4, 25.0, 4.0),
    ("IDEA 1: 2 seguidas < 10 cm", 2, VALIDO_CM, 2.0),
    ("IDEA 1: 3 seguidas < 10 cm", 3, VALIDO_CM, 2.0),
    ("IDEA 1: 4 seguidas < 10 cm", 4, VALIDO_CM, 2.0),
]


def idea1_pasillo(rutas):
    print("\n================ IDEA 1: disparos FALSOS en el pasillo (nada delante) ================")
    for ruta in rutas:
        filas = [r for r in cargar(ruta) if r.get("fase", "avanzando") == "avanzando"]
        ctrl = a_ritmo_control(filas)
        ts = [float(r["t_s"]) for r in ctrl]
        metros = (float(filas[-1]["avance_mm"]) - float(filas[0]["avance_mm"])) / 1000 if "avance_mm" in filas[0] else 0
        print(f"\n{os.path.basename(ruta)}: {len(ctrl)} ciclos de control, {metros:.2f} m recorridos")
        cms = {}
        for k in ("izq", "der"):
            f = filtrar([int(r["adc_" + k]) for r in ctrl], ts)
            cms[k] = [adc_to_cm(a, TABLAS[k]) for a in f]
            finitos = [c for c in cms[k] if not math.isinf(c)]
            print(f"   {k}: lectura filtrada más cercana {min(finitos) if finitos else math.inf:.1f} cm | "
                  f"ciclos < 10 cm: {sum(c < 10 for c in cms[k])} | < 12 cm: {sum(c < 12 for c in cms[k])}")
        print(f"   {'regla':32s} | {'izq':>4} {'der':>4} {'cualquiera':>10}")
        for nombre, n, mx, sp in REGLAS:
            di, dd = disparos(cms["izq"], n, mx, sp), disparos(cms["der"], n, mx, sp)
            print(f"   {nombre:32s} | {di:4d} {dd:4d} {di + dd:10d}")


def idea1_calibracion(ruta):
    print("\n================ IDEA 1: ¿detecta obstáculos REALES? (calibración) ================")
    print("% del tiempo que la regla da el obstáculo por confirmado, a cada distancia real")
    filas = cargar(ruta)
    dists = sorted({float(r["distancia_cm"]) for r in filas})
    reglas = [r for r in REGLAS if "IDEA" in r[0]]
    cab = " | ".join(f"{n.split(': ')[1]:>22s}" for n, *_ in reglas)
    print(f"   {'dist':>5} {'sensor':>6} | {cab}")
    for d in dists:
        sub = [r for r in filas if float(r["distancia_cm"]) == d]
        ctrl = a_ritmo_control(sub)
        ts = [float(r["t_s"]) for r in ctrl]
        for k in ("izq", "der"):
            cms = [adc_to_cm(a, TABLAS[k]) for a in filtrar([int(r["adc_" + k]) for r in ctrl], ts)]
            celdas = []
            for _, n, mx, sp in reglas:
                ok = 0
                for i in range(n - 1, len(cms)):
                    w = cms[i - n + 1:i + 1]
                    ok += all(c < mx for c in w) and max(w) - min(w) <= sp
                celdas.append(f"{100 * ok / max(len(cms) - n + 1, 1):21.0f}%")
            print(f"   {d:5.0f} {k:>6} | " + " | ".join(celdas))


def idea2(rutas):
    print("\n================ IDEA 2: fondo del Sharp en función del CNY70 ================")
    for ruta in rutas:
        filas = [r for r in cargar(ruta) if r.get("fase") == "avanzando"]
        if not filas or "cny_izq" not in filas[0]:
            print(f"\n{os.path.basename(ruta)}: sin columnas CNY, se salta")
            continue
        av = np.array([float(r["avance_mm"]) for r in filas])
        paso = 20.0                                       # bins de 20 mm de avance
        bins = np.arange(av.min(), av.max(), paso)
        def por_bin(col):
            x = np.array([int(r[col]) for r in filas], float)
            ok = x >= CAIDA if col.startswith("adc") else np.ones_like(x, bool)
            return np.array([np.median(x[(av >= b) & (av < b + paso) & ok]) if np.any((av >= b) & (av < b + paso) & ok)
                             else np.nan for b in bins])
        sh = {k: por_bin("adc_" + k) for k in ("izq", "der")}
        cny = {k: por_bin("cny_" + k) for k in ("izq", "der")}
        print(f"\n{os.path.basename(ruta)}: {len(bins)} tramos de {paso:.0f} mm")
        for k in ("izq", "der"):
            print(f"   CNY {k}: min {np.nanmin(cny[k]):.0f} max {np.nanmax(cny[k]):.0f} "
                  f"(rango {np.nanmax(cny[k]) - np.nanmin(cny[k]):.0f}) | Sharp {k}: min {np.nanmin(sh[k]):.0f} "
                  f"max {np.nanmax(sh[k]):.0f}")
        print("   correlación Sharp(x) con CNY(x + desfase), mismo lado y media de los dos CNY:")
        cny_m = (cny["izq"] + cny["der"]) / 2
        for k in ("izq", "der"):
            fila = []
            for d_mm in (0, 100, 200, 300):
                s = int(d_mm / paso)
                a, b = sh[k][:len(bins) - s], (cny_m if True else cny[k])[s:]
                m = ~np.isnan(a) & ~np.isnan(b)
                r = np.corrcoef(a[m], b[m])[0, 1] if m.sum() > 5 else float("nan")
                fila.append(f"{d_mm:3d} mm: r={r:+.2f}")
            print(f"     Sharp {k}: " + " | ".join(fila))
        # Ajuste causal (desfase 0) con la 1ª mitad, prueba en la 2ª
        print("   Modelo causal (CNY de ahora) sharp_fondo = a + b·cny, ajustado en la 1ª mitad:")
        mitad = len(bins) // 2
        for k in ("izq", "der"):
            x, y = cny_m, sh[k]
            m = ~np.isnan(x) & ~np.isnan(y)
            tr = m.copy(); tr[mitad:] = False
            te = m.copy(); te[:mitad] = False
            if tr.sum() < 5 or te.sum() < 5:
                continue
            b_, a_ = np.polyfit(x[tr], y[tr], 1)
            res_tr = y[tr] - (a_ + b_ * x[tr])
            res_te = y[te] - (a_ + b_ * x[te])
            umbral_fijo = np.max(y[tr])                    # el fondo más alto visto al entrenar
            margen = np.max(res_tr)
            fp_fijo = np.mean(y[te] > umbral_fijo) * 100
            fp_adap = np.mean(res_te > margen) * 100
            alc_fijo = adc_to_cm(umbral_fijo, TABLAS[k])
            alc_adap = np.median([adc_to_cm(a_ + b_ * xx + margen, TABLAS[k]) for xx in x[te]])
            print(f"     Sharp {k}: a={a_:.0f} b={b_:+.3f} | dispersión del fondo {np.std(y[te]):.0f} -> "
                  f"tras el modelo {np.std(res_te):.0f} cuentas (2ª mitad)")
            print(f"        umbral fijo  ADC {umbral_fijo:.0f} (alcance {alc_fijo:.1f} cm): tramos falsos en 2ª mitad {fp_fijo:.0f} %")
            print(f"        umbral CNY   fondo+{margen:.0f} (alcance típico {alc_adap:.1f} cm): tramos falsos en 2ª mitad {fp_adap:.0f} %")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", nargs="+")
    ap.add_argument("--calib")
    a = ap.parse_args()
    idea1_pasillo(a.csv)
    if a.calib:
        idea1_calibracion(a.calib)
    idea2(a.csv)


if __name__ == "__main__":
    main()
