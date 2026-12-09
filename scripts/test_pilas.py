#!/usr/bin/env python3
"""¿Se están agotando las pilas de los motores? Prueba en el suelo, sin lazo de velocidad.

El robot no tiene medida de la tensión de las pilas, así que se mide su efecto en los motores
y se compara con lo medido con PILAS NUEVAS EN ESE MISMO SUELO:

  1. ARRANQUE: sube el PWM de las dos ruedas poco a poco (0,40 -> 1,00, +0,05 cada 0,3 s)
     hasta que las dos se mueven.
  2. VELOCIDAD con PWM fijo (0,70 / 0,80 / 0,85 / 1,00 = potencia máxima): empujón de 0,15 s
     al 100 % para despegar, 0,8 s al PWM de la prueba midiendo la velocidad de los últimos
     0,4 s, y vuelta marcha atrás igual para quedarse en el sitio.
  3. Raspberry: `vcgencmd get_throttled` (si la Pi ha tenido baja tensión en su alimentación).

REFERENCIA (pilas recién puestas):  python3 ~/WaCLI/scripts/test_pilas.py --referencia --suelo casa
  Hace la medida DOS veces y guarda la media en suelos.json, en ese suelo ("pilas_nuevas").
  No comprueba si las pilas son nuevas: se da por hecho (ejecútalo sólo justo tras cambiarlas).
PRUEBA (cualquier otro momento):    python3 ~/WaCLI/scripts/test_pilas.py --suelo casa
  Compara con la referencia de ese suelo (sin --suelo, el ACTUAL de suelos.json). Si el suelo
  no tiene referencia, usa la del 2026-12-01 (pilas nuevas, suelo de casa) y lo avisa.
  Veredicto con la media de las velocidades: >= 75 % de la referencia = BIEN, 50-75 % =
  BAJANDO, < 50 % = AGOTADAS. El arranque más de 0,10 por encima de la referencia = pilas bajas.

Recorre como mucho ~30 cm hacia delante y vuelve (la referencia, dos veces).
Uso: robot en el suelo con ~30 cm libres delante y detrás.
"""
import argparse
import csv
import json
import os
import subprocess
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
from wacli.config import RUTA_SUELOS, cargar_suelos, default_config  # noqa: E402

RAIZ = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
PWMS = (0.70, 0.80, 0.85, 1.00)
# Referencia de reserva (pilas nuevas, suelo de casa, 2026-12-01): sólo si el suelo no tiene la suya
REF_DEFECTO = {"fecha": "2026-12-01 (valores de reserva, suelo de casa)", "arranque_pwm": 0.65,
               "vel_mm_s": {"0.70": 165.0, "0.80": 279.0, "0.85": 300.0}}
MARGEN_ARRANQUE = 0.10
CFG = None
MPC = None


def throttled():
    try:
        out = subprocess.run(["vcgencmd", "get_throttled"], capture_output=True, text=True, timeout=3).stdout
        val = int(out.strip().split("=")[1], 16)
    except Exception as err:          # noqa: BLE001
        return f"no se pudo leer ({err})"
    if val == 0:
        return "OK (0x0: nunca ha tenido baja tensión)"
    partes = []
    if val & 0x1:
        partes.append("BAJA TENSIÓN AHORA")
    if val & 0x10000:
        partes.append("ha tenido baja tensión desde que arrancó")
    if val & 0x4:
        partes.append("limitada ahora")
    return f"0x{val:x}: " + ", ".join(partes or ["otros avisos"])


def poner(motors, u):
    for m in motors:
        m.set(u)


def cuentas(encs):
    return [e.count for e in encs]


def arranque(motors, encs, log, t0):
    """PWM al que se mueven las dos ruedas (None si ni al 100 %)."""
    u = 0.40
    while u <= 1.0001:
        c0 = cuentas(encs)
        poner(motors, u)
        time.sleep(0.3)
        c1 = cuentas(encs)
        mov = [abs(b - a) for a, b in zip(c0, c1)]
        log.writerow([f"{time.monotonic() - t0:.3f}", "arranque", f"{u:.2f}", mov[0], mov[1], "", ""])
        if all(m >= 5 for m in mov):
            poner(motors, 0.0)
            return u
        u = round(u + 0.05, 2)
    poner(motors, 0.0)
    return None


def tramo(motors, encs, u, signo, log, t0):
    """Empujón + PWM fijo; devuelve la velocidad media (izq, der) de los últimos 0,4 s."""
    poner(motors, signo * 1.0)
    time.sleep(0.15)
    poner(motors, signo * u)
    time.sleep(0.4)
    c0, ta = cuentas(encs), time.monotonic()
    time.sleep(0.4)
    c1, tb = cuentas(encs), time.monotonic()
    for m in motors:
        m.brake()
    time.sleep(0.4)
    poner(motors, 0.0)
    v = [abs(b - a) * MPC / (tb - ta) for a, b in zip(c0, c1)]
    log.writerow([f"{time.monotonic() - t0:.3f}", "adelante" if signo > 0 else "atras", f"{u:.2f}", "", "",
                  f"{v[0]:.1f}", f"{v[1]:.1f}"])
    return v


def medir(motors, encs, log, t0, vuelta):
    """Una pasada completa: (pwm de arranque o None, {pwm: (v_adelante[izq, der], v_atras[izq, der])})."""
    resultados = {}
    print(f"\n[{vuelta}] 1) Arranque (subiendo PWM poco a poco)...")
    u_arr = arranque(motors, encs, log, t0)
    print(f"   arranca a PWM {u_arr:.2f}" if u_arr else "   NO arranca ni al 100 %")
    time.sleep(0.5)
    if u_arr:                                   # vuelve atrás lo que haya avanzado al arrancar
        tramo(motors, encs, 0.7, -1, log, t0)
    print(f"[{vuelta}] 2) Velocidad con PWM fijo...")
    for u in PWMS:
        ade = tramo(motors, encs, u, 1, log, t0)
        time.sleep(0.3)
        atr = tramo(motors, encs, u, -1, log, t0)
        time.sleep(0.3)
        resultados[u] = (ade, atr)
        print(f"   PWM {u:.2f}: adelante izq {ade[0]:5.0f} der {ade[1]:5.0f} | "
              f"atrás izq {atr[0]:5.0f} der {atr[1]:5.0f} mm/s")
    return u_arr, resultados


def referencia_de(pasadas):
    """Media de varias pasadas -> referencia para suelos.json (velocidades adelante)."""
    arr = [u for u, _ in pasadas if u is not None]
    vel, por_rueda = {}, {}
    for u in PWMS:
        izq = [r[u][0][0] for _, r in pasadas if u in r]
        der = [r[u][0][1] for _, r in pasadas if u in r]
        if izq:
            mi, md = sum(izq) / len(izq), sum(der) / len(der)
            vel[f"{u:.2f}"] = round((mi + md) / 2, 1)
            por_rueda[f"{u:.2f}"] = [round(mi, 1), round(md, 1)]
    return {"fecha": time.strftime("%Y-%m-%d %H:%M"), "pasadas": len(pasadas),
            "arranque_pwm": round(sum(arr) / len(arr), 3) if arr else None,
            "vel_mm_s": vel, "vel_izq_der_mm_s": por_rueda}


def veredicto(u_arr, resultados, ref):
    """Líneas del resultado y la media en % de la referencia (None si no hay con qué comparar)."""
    lineas, notas = [], []
    ref_arr = ref.get("arranque_pwm")
    if u_arr is None:
        lineas.append("Arranque: NO arranca ni al 100 %  ->  pilas AGOTADAS (o algo bloquea las ruedas)")
        notas.append(0.0)
    elif ref_arr is not None:
        ok = ("normal" if u_arr <= ref_arr + MARGEN_ARRANQUE
              else ("alto: pilas bajas" if u_arr < 0.95 else "muy alto: pilas agotadas"))
        lineas.append(f"Arranque: a PWM {u_arr:.2f} (pilas nuevas {ref_arr:.2f}) -> {ok}")
    por_rueda = ref.get("vel_izq_der_mm_s", {})
    for clave, v_ref in ref.get("vel_mm_s", {}).items():
        u = float(clave)
        if u not in resultados or not v_ref:
            continue
        ade = resultados[u][0]
        pct = 100 * (sum(ade) / 2) / v_ref
        notas.append(pct)
        extra = ""
        if clave in por_rueda and all(por_rueda[clave]):
            pi, pd = (100 * ade[k] / por_rueda[clave][k] for k in (0, 1))
            extra = f"  (izq {pi:3.0f} %, der {pd:3.0f} %)"
        nombre = "PWM 1,00 (máx.)" if u == 1.0 else f"PWM {u:.2f}"
        lineas.append(f"{nombre}: {sum(ade) / 2:4.0f} mm/s adelante (pilas nuevas {v_ref:.0f}) -> {pct:3.0f} %{extra}")
    media = sum(notas) / len(notas) if notas else None
    if media is not None:
        if media >= 75:
            txt = "las pilas están BIEN"
        elif media >= 50:
            txt = "las pilas están BAJANDO: aguantan, pero el robot tiene menos fuerza (más atascos al girar)"
        else:
            txt = "las pilas están AGOTADAS: cámbialas"
        lineas.append(f"\nMedia {media:.0f} % de la referencia con pilas nuevas -> {txt}")
    return lineas, media


def main():
    global CFG, MPC
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--suelo", default=None, help="suelo de suelos.json (por defecto el ACTUAL)")
    ap.add_argument("--referencia", action="store_true",
                    help="PILAS NUEVAS: medir (2 pasadas) y guardar como referencia de ese suelo")
    a = ap.parse_args()
    datos = cargar_suelos()
    suelo = a.suelo or datos.get("actual")
    if suelo not in datos.get("suelos", {}):
        sys.exit(f"El suelo '{suelo}' no está en suelos.json: calibra antes sus giros o elige otro.")
    os.environ["WACLI_SUELO"] = suelo
    CFG = default_config()
    MPC = CFG.mm_per_count
    ref = datos["suelos"][suelo].get("pilas_nuevas")
    from wacli.hal.pi_encoders import QuadratureEncoder
    from wacli.hal.pi_motors import Motor

    pasadas_n = 2 if a.referencia else 1
    if a.referencia:
        print(f"REFERENCIA CON PILAS NUEVAS en el suelo '{suelo}': {pasadas_n} pasadas; el robot avanzará "
              "y retrocederá hasta ~30 cm varias veces.")
    else:
        print(f"Prueba de pilas en el suelo '{suelo}': el robot avanzará y retrocederá hasta ~30 cm varias veces.")
    print(f"Raspberry: {throttled()}")
    os.makedirs(os.path.join(RAIZ, "logs"), exist_ok=True)
    ruta = os.path.abspath(os.path.join(RAIZ, "logs", time.strftime(
        ("pilas_ref_" if a.referencia else "pilas_") + "%Y%m%d_%H%M%S.csv")))
    motors = [Motor(w.motor, CFG.pwm_freq_hz) for w in (CFG.left, CFG.right)]
    encs = [QuadratureEncoder(w.encoder) for w in (CFG.left, CFG.right)]
    pasadas = []
    try:
        with open(ruta, "w", newline="", encoding="utf-8") as f:
            log = csv.writer(f)
            log.writerow(["t_s", "fase", "pwm", "cuentas_izq_0.3s", "cuentas_der_0.3s", "v_izq_mm_s", "v_der_mm_s"])
            t0 = time.monotonic()
            for n in range(1, pasadas_n + 1):
                pasadas.append(medir(motors, encs, log, t0, n))
                time.sleep(0.5)
    except KeyboardInterrupt:
        print("\nInterrumpido.")
    finally:
        for m in motors:
            m.close()
        for e in encs:
            e.close()

    print("\n================ RESULTADO ================")
    print(f"Raspberry: {throttled()}")
    if a.referencia:
        completas = [p for p in pasadas if len(p[1]) == len(PWMS)]
        if not completas:
            print("Ninguna pasada completa: NO se guarda la referencia.")
        else:
            nueva = referencia_de(completas)
            datos = cargar_suelos()                       # releer por si ha cambiado mientras tanto
            datos["suelos"][suelo]["pilas_nuevas"] = nueva
            with open(RUTA_SUELOS, "w", encoding="utf-8") as f:
                json.dump(datos, f, indent=2, ensure_ascii=False)
            print(f"Referencia de PILAS NUEVAS guardada en el suelo '{suelo}' ({len(completas)} pasadas):")
            print(f"  arranque a PWM {nueva['arranque_pwm']}" if nueva["arranque_pwm"] else "  arranque: -")
            for k, v in nueva["vel_mm_s"].items():
                iz, de = nueva["vel_izq_der_mm_s"][k]
                print(f"  PWM {k}: {v:5.0f} mm/s (izq {iz:.0f}, der {de:.0f})"
                      + ("   <- potencia máxima" if k == "1.00" else ""))
            if ref:
                print(f"  (sustituye a la del {ref.get('fecha', '?')})")
    elif pasadas:
        if not ref:
            print(f"AVISO: el suelo '{suelo}' no tiene referencia de pilas nuevas; comparo con la de reserva "
                  f"del {REF_DEFECTO['fecha']}. Con pilas nuevas: Calibración -> Pilas nuevas.")
        else:
            print(f"Referencia: pilas nuevas en '{suelo}' el {ref.get('fecha', '?')}")
        u_arr, resultados = pasadas[0]
        lineas, _ = veredicto(u_arr, resultados, ref or REF_DEFECTO)
        print("\n".join(lineas))
    print(f"CSV: {ruta}")


if __name__ == "__main__":
    main()
