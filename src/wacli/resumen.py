"""Resumen de un recorrido del tesoro a partir de su CSV (logs/tesoro_*.csv).

    from wacli.resumen import resumir, ultimo_csv
    print(resumir(ultimo_csv("~/WaCLI/logs")))

Métricas: tiempo y velocidad media de cada etapa (salida -> tesoro, parada en el tesoro,
tesoro -> casa), obstáculos DISTINTOS detectados (las detecciones a menos de 25 cm se cuentan
como el mismo obstáculo), rodeos (cajas + búsquedas de hueco), atascos, roces y error final
en el tesoro y en la casa SEGÚN LA ODOMETRÍA (el real hay que medirlo).
"""
import csv
import glob
import math
import os
import re

LENTE_DESDE_CENTRO_MM = 161.5 - 62.0      # el CSV guarda el centro del robot; la lente va 10 cm delante
MISMO_OBSTACULO_MM = 250.0


def ultimo_csv(carpeta, patron="tesoro_*.csv"):
    rutas = sorted(glob.glob(os.path.join(os.path.expanduser(carpeta), patron)))
    return rutas[-1] if rutas else None


def _num(txt, patron):
    m = re.search(patron, txt)
    return float(m.group(1)) if m else None


def _tramo(filas, t0, t1):
    """Distancia (mm reales, centro del robot) y duración entre t0 y t1."""
    pts = [(float(r["cx_mm"]), float(r["cy_mm"])) for r in filas if t0 <= float(r["t_s"]) <= t1]
    dist = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))
    return dist, max(t1 - t0, 0.0)


def resumir(ruta):
    if not ruta or not os.path.exists(ruta):
        return "No hay ningún recorrido del tesoro guardado."
    with open(ruta, encoding="utf-8") as f:
        filas = list(csv.DictReader(f))
    if not filas:
        return f"{os.path.basename(ruta)}: vacío (el programa no llegó a arrancar)."
    ev = [(float(r["t_s"]), r) for r in filas if r["evento"]]
    t_fin_csv = float(filas[-1]["t_s"])

    def primero(texto):
        return next((t for t, r in ev if texto in r["evento"]), None)

    t_tesoro = primero("¡TESORO!")
    t_vuelta = primero("voy a CASA DESTINO")
    t_fin = primero("FIN (")
    err_tesoro = next((_num(r["evento"], r"en TESORO: error según odometría ([\d.]+) cm") for t, r in ev
                       if "en TESORO: error" in r["evento"]), None)
    err_casa = None
    for t, r in ev:
        if "en CASA DESTINO" in r["evento"] and "error según odometría" in r["evento"]:
            err_casa = _num(r["evento"], r"error según odometría ([\d.]+) cm")
    fin_txt = next((r["evento"] for t, r in ev if r["evento"].startswith("FIN (")), None)

    # Obstáculos distintos: punto estimado = centro + (distancia leída + lente) en el rumbo
    puntos = []
    for t, r in ev:
        if not r["evento"].startswith("obstáculo ("):
            continue
        izq = _num(r["evento"], r"izq ([\d.]+|inf) cm") if "izq inf" not in r["evento"] else math.inf
        der = _num(r["evento"], r"der ([\d.]+|inf) cm") if "der inf" not in r["evento"] else math.inf
        d = min(x for x in (izq, der) if x is not None) if (izq is not None or der is not None) else math.inf
        if math.isinf(d):
            d = 15.0
        th = math.radians(float(r["th_deg"]))
        alcance = d * 10.0 + LENTE_DESDE_CENTRO_MM
        p = (float(r["cx_mm"]) + alcance * math.cos(th), float(r["cy_mm"]) + alcance * math.sin(th))
        if not any(math.hypot(p[0] - q[0], p[1] - q[1]) < MISMO_OBSTACULO_MM for q in puntos):
            puntos.append(p)
    cajas = sum("sigue ahí" in r["evento"] for _, r in ev)
    huecos = sum(("hueco: voy" in r["evento"] or "despejado: voy" in r["evento"]) for _, r in ev)
    atascos = sum("ATASCO" in r["evento"] for _, r in ev)
    roces = sum(r["evento"].startswith("roce:") for _, r in ev)

    lineas = [f"===== Resumen de {os.path.basename(ruta)} =====",
              f"Resultado: {fin_txt or 'sin terminar (parado o cortado a los %.1f s)' % t_fin_csv}"]

    def etapa(nombre, t0, t1):
        if t0 is None or t1 is None:
            return f"  {nombre:24s} -"
        dist, dur = _tramo(filas, t0, t1)
        v = dist / dur / 10 if dur > 0 else 0.0
        return f"  {nombre:24s} {dur:6.1f} s  {dist / 10:6.0f} cm  media {v:5.1f} cm/s"

    lineas.append("Etapas:")
    lineas.append(etapa("salida -> tesoro", 0.0, t_tesoro))
    lineas.append(etapa("parada en el tesoro", t_tesoro, t_vuelta))
    lineas.append(etapa("tesoro -> casa", t_vuelta, t_fin))
    if t_fin is not None:
        lineas.append(f"  {'total':24s} {t_fin:6.1f} s")
    lineas.append(f"Obstáculos distintos: {len(puntos)}   rodeos: {cajas + huecos} "
                  f"({cajas} cajas, {huecos} huecos)   atascos: {atascos}   roces: {roces}")
    lineas.append("Error final según la odometría (el real hay que medirlo): "
                  f"tesoro {'%.1f cm' % err_tesoro if err_tesoro is not None else '-'}, "
                  f"casa {'%.1f cm' % err_casa if err_casa is not None else '-'}")
    return "\n".join(lineas)
