#!/usr/bin/env python3
"""Patrulla continua: avanza hasta un obstáculo, gira (90° a la derecha por defecto) y sigue,
sin pararse, durante `--segundos`. Mientras tanto un hilo registra sin parar los dos Sharp, los
dos CNY70, los encoders y la fase del movimiento, para analizar después:
  - si los dos Sharp son coherentes entre sí (diferencia, caídas, picos al máximo),
  - cómo salen los giros y los avances según los encoders.

Decide con el Sharp izquierdo (regla: obstáculo válido si 3 lecturas seguidas < --valido cm y
se confirma parado). Si recorre --max mm sin ver nada, o se atasca, gira igualmente.

Uso (en la Raspberry, robot en el suelo con sitio para moverse):
    python3 ~/WaCLI/scripts/patrulla.py                 # 150 s, giros de -90°
    python3 ~/WaCLI/scripts/patrulla.py --segundos 300 --giro 90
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

from wacli.config import default_config  # noqa: E402
from wacli.core.drive import Drive  # noqa: E402
from wacli.core.motion import TURN_SPEED, approach, confirm_static, move_straight, turn_safe, wait_stopped  # noqa: E402
from wacli.hal.pi_sharp import TABLE_DER, TABLE_IZQ, SharpPair, adc_to_cm  # noqa: E402

CFG = default_config()
CAIDA = 25
SATURADO = 1000


class Registro(threading.Thread):
    def __init__(self, robot, pausa=0.003):
        super().__init__(daemon=True)
        self.robot, self.pausa = robot, pausa
        self.fase = "inicio"
        self.filas = []
        self._seguir = True
        self.spi = spidev.SpiDev()
        self.spi.open(0, 0)
        self.spi.max_speed_hz = 1_000_000
        self.t0 = time.monotonic()
        self.saturados_der = 0

    def _leer(self, ch):
        r = self.spi.xfer2([1, (8 + ch) << 4, 0])
        return ((r[1] & 3) << 8) | r[2]

    def run(self):
        e = self.robot.encoders
        while self._seguir:
            si, sd = self._leer(0), self._leer(3)
            ci, cd = self._leer(2), self._leer(1)          # CNY: A2 izquierdo, A1 derecho
            if sd >= SATURADO:
                self.saturados_der += 1
            self.filas.append((time.monotonic() - self.t0, self.fase, si, sd, ci, cd,
                               e[0].count, e[1].count))
            time.sleep(self.pausa)

    def parar(self):
        self._seguir = False
        self.join(timeout=1.0)
        self.spi.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--segundos", type=float, default=150.0)
    ap.add_argument("--giro", type=float, default=-90.0, help="grados (+ = izquierda)")
    ap.add_argument("--vel", type=float, default=200.0)
    ap.add_argument("--vel-giro", dest="vel_giro", type=float, default=TURN_SPEED)
    ap.add_argument("--valido", type=float, default=8.0)
    ap.add_argument("--objetivo", type=float, default=8.0)
    ap.add_argument("--max", type=float, default=1500.0)
    ap.add_argument("--retroceso", type=float, default=30.0)
    a = ap.parse_args()

    sharps = SharpPair()                  # decide sólo el izquierdo (ENABLED); el registro lee los dos
    eventos = []
    mpc, track = CFG.mm_per_count, CFG.track_mm
    print(f"Patrulla {a.segundos:.0f} s: avanza a {a.vel:.0f} mm/s, obstáculo válido < {a.valido:g} cm, "
          f"gira {a.giro:+.0f}°.")
    with Drive(CFG) as robot:
        reg = Registro(robot)
        reg.start()
        t0 = time.monotonic()
        n = 0
        try:
            while time.monotonic() - t0 < a.segundos:
                n += 1
                reg.fase = "avance"
                r = approach(robot, sharps, a.objetivo, a.vel, a.max, valid_cm=a.valido)
                wait_stopped(robot)
                reg.fase = "comprobacion"
                ok, med, vistos = (confirm_static(sharps, a.objetivo + 5.0)
                                   if r["result"] == "OBJETIVO" else (False, math.inf, 0))
                ev = {"n": n, "t": time.monotonic() - t0, "tipo": "avance", "resultado": r["result"],
                      "mm": r["distance_mm"], "rumbo": r["heading_deg"], "final_cm": r["final_cm"],
                      "confirmado": ok, "estatico_cm": med}
                eventos.append(ev)
                print(f"[{n:2d}] {ev['t']:5.1f} s avance {r['result']:13s} {r['distance_mm']:6.0f} mm "
                      f"rumbo {r['heading_deg']:+5.1f}° queda {r['final_cm']:5.1f} cm"
                      + (f" | parado: {vistos}/10, {med:.1f} cm -> {'REAL' if ok else 'FALSA'}"
                         if r["result"] == "OBJETIVO" else ""))
                if r["result"] == "OBJETIVO" and not ok:
                    continue                          # falsa alarma: sigue avanzando sin girar
                if r["result"] not in ("OBJETIVO", "MAX_DISTANCIA"):
                    robot.clear_fault()               # atasco: retrocede más antes de girar
                reg.fase = "retroceso"
                move_straight(robot, -(a.retroceso if r["result"] != "ATASCO" else 100.0), 100.0)
                wait_stopped(robot)
                reg.fase = "giro"
                c0 = (robot.encoders[0].count, robot.encoders[1].count)
                tg = time.monotonic()
                g = turn_safe(robot, a.giro, a.vel_giro)   # si se atasca: retrocede y sigue
                wait_stopped(robot)
                sL = (robot.encoders[0].count - c0[0]) * mpc
                sR = (robot.encoders[1].count - c0[1]) * mpc
                ev = {"n": n, "t": time.monotonic() - t0, "tipo": "giro", "resultado": g["result"],
                      "angulo": g["angle_deg"], "error": g["error_deg"], "intentos": g["tries"],
                      "pasos": g["steps"], "sL": sL, "sR": sR, "centro_mm": (sL + sR) / 2,
                      "duracion": time.monotonic() - tg, "recuperaciones": g["recuperaciones"]}
                eventos.append(ev)
                print(f"[{n:2d}] {ev['t']:5.1f} s giro   {g['result']:13s} {g['angle_deg']:+6.1f}° "
                      f"(intentos {g['tries']}, pasos {g['steps']}) | rueda izq {sL:+6.1f} der {sR:+6.1f} mm "
                      f"| centro {ev['centro_mm']:+5.1f} mm | {ev['duracion']:.1f} s"
                      + (f" | {g['recuperaciones']} recuperación(es), retrocedió {g['retrocedido_mm']:.0f} mm"
                         if g["recuperaciones"] else ""))
                if not g["result"].startswith("OK"):
                    print("   ⚠ No ha podido completar el giro ni retrocediendo: paro la patrulla.")
                    break
                if reg.saturados_der:
                    print(f"   ⚠ Sharp derecho: {reg.saturados_der} lecturas al máximo (>= {SATURADO}) hasta ahora")
        except KeyboardInterrupt:
            robot.emergency_stop()
            print("\nParado.")
        finally:
            reg.fase = "fin"
            reg.parar()
            sharps.close()

    # ------------------------------------------------------------------ guardar
    logs = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "logs"))
    os.makedirs(logs, exist_ok=True)
    base = os.path.join(logs, time.strftime("patrulla_%Y%m%d_%H%M%S"))
    with open(base + "_sensores.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "fase", "sharp_izq", "sharp_der", "cny_izq", "cny_der", "enc_izq", "enc_der"])
        w.writerows(reg.filas)
    with open(base + "_eventos.csv", "w", newline="") as f:
        claves = sorted({k for e in eventos for k in e})
        w = csv.DictWriter(f, fieldnames=claves)
        w.writeheader()
        w.writerows(eventos)

    # ------------------------------------------------------------------ análisis
    print("\n==================== ANÁLISIS ====================")
    filas = reg.filas
    print(f"{len(filas)} lecturas en {filas[-1][0]:.0f} s ({len(filas) / filas[-1][0]:.0f}/s)")
    print("\n--- Sharp por fase (ADC bruto) ---")
    for fase in ("avance", "comprobacion", "giro"):
        sub = [r for r in filas if r[1] == fase]
        if not sub:
            continue
        linea = f"  {fase:12s} {len(sub):6d} lect."
        for k, nombre in ((2, "izq"), (3, "der")):
            x = [r[k] for r in sub]
            v = [a for a in x if a >= CAIDA] or x
            linea += (f" | {nombre}: med {statistics.median(v):4.0f} caídas {100 * sum(a < CAIDA for a in x) / len(x):4.1f}% "
                      f"al máx {100 * sum(a >= SATURADO for a in x) / len(x):4.1f}%")
        print(linea)
    # Coherencia: lecturas en las que los dos ven algo cercano (< 30 cm), ambas válidas
    pares = [(adc_to_cm(r[2], TABLE_IZQ), adc_to_cm(r[3], TABLE_DER)) for r in filas
             if CAIDA <= r[2] < SATURADO and CAIDA <= r[3] < SATURADO]
    cerca = [(i, d) for i, d in pares if i < 30 and d < 30]
    print("\n--- Coherencia entre Sharp (los dos ven algo a < 30 cm, sin caídas ni saturación) ---")
    if cerca:
        dif = [d - i for i, d in cerca]
        print(f"  {len(cerca)} pares | der - izq: mediana {statistics.median(dif):+.1f} cm, "
              f"p10 {sorted(dif)[len(dif) // 10]:+.1f}, p90 {sorted(dif)[9 * len(dif) // 10]:+.1f} cm")
        for lo, hi in ((0, 10), (10, 15), (15, 20), (20, 30)):
            sub = [d - i for i, d in cerca if lo <= i < hi]
            if sub:
                print(f"    izq {lo:2d}-{hi:2d} cm: {len(sub):5d} pares, der - izq mediana {statistics.median(sub):+5.1f} cm")
    solo_izq = sum(1 for i, d in pares if i < 15 and d >= 30)
    solo_der = sum(1 for i, d in pares if d < 15 and i >= 30)
    print(f"  ve algo a < 15 cm sólo uno de ellos: sólo izq {solo_izq}, sólo der {solo_der} lecturas")
    # Comprobaciones parado: ahí el sensor es fiable
    est = [r for r in filas if r[1] == "comprobacion" and CAIDA <= r[2] < SATURADO and CAIDA <= r[3] < SATURADO]
    if est:
        di = [adc_to_cm(r[2], TABLE_IZQ) for r in est]
        dd = [adc_to_cm(r[3], TABLE_DER) for r in est]
        dif = [d - i for i, d in zip(di, dd) if not math.isinf(i) and not math.isinf(d)]
        if dif:
            print(f"  parado ante el obstáculo: der - izq mediana {statistics.median(dif):+.1f} cm ({len(dif)} pares)")

    giros = [e for e in eventos if e["tipo"] == "giro"]
    avances = [e for e in eventos if e["tipo"] == "avance"]
    print("\n--- Giros (según encoders) ---")
    if giros:
        ang = [e["angulo"] for e in giros]
        print(f"  {len(giros)} giros | ángulo medio {statistics.fmean(ang):+.1f}° (pedido {a.giro:+.0f}°), "
              f"min {min(ang):+.1f} max {max(ang):+.1f} | intentos medios {statistics.fmean(e['intentos'] for e in giros):.1f}")
        print(f"  |rueda izq| media {statistics.fmean(abs(e['sL']) for e in giros):.1f} mm, "
              f"|rueda der| media {statistics.fmean(abs(e['sR']) for e in giros):.1f} mm "
              f"(teórico {abs(a.giro) / 360 * math.pi * track:.1f} mm cada una)")
        print(f"  deriva del centro: media {statistics.fmean(e['centro_mm'] for e in giros):+.1f} mm, "
              f"máx {max(abs(e['centro_mm']) for e in giros):.1f} mm | duración media "
              f"{statistics.fmean(e['duracion'] for e in giros):.1f} s")
        print(f"  primer intento: medio {statistics.fmean(e['pasos'][0] for e in giros if e['pasos']):+.1f}° "
              f"(lo que se pasa o se queda corto la parada anticipada)")
    print("\n--- Avances ---")
    for res in ("OBJETIVO", "MAX_DISTANCIA", "ATASCO"):
        sub = [e for e in avances if e["resultado"] == res]
        if sub:
            print(f"  {res:13s}: {len(sub):2d} | mm medio {statistics.fmean(e['mm'] for e in sub):6.0f} | "
                  f"rumbo medio {statistics.fmean(e['rumbo'] for e in sub):+.1f}° "
                  f"(máx {max(abs(e['rumbo']) for e in sub):.1f}°)")
    fal = [e for e in avances if e["resultado"] == "OBJETIVO" and not e["confirmado"]]
    print(f"  falsas alarmas descartadas al comprobar parado: {len(fal)}")
    print(f"\nCSV: {base}_sensores.csv y {base}_eventos.csv")


if __name__ == "__main__":
    main()
