#!/usr/bin/env python3
"""¿Se están agotando las pilas de los motores? Prueba en el suelo, sin lazo de velocidad.

El robot no tiene medida de la tensión de las pilas, así que se mide su efecto en los motores
y se compara con lo medido con PILAS NUEVAS el 2026-12-01 (docs/conexiones_robot.md):

  1. ARRANQUE: sube el PWM de las dos ruedas poco a poco (0,40 -> 1,00, +0,05 cada 0,3 s)
     hasta que las dos se mueven. Con pilas nuevas arrancaba entre 0,55 y 0,75; con pilas
     gastadas ni el 0,95 lo movía.
  2. VELOCIDAD con PWM fijo (0,70 / 0,80 / 0,85 / 1,00): empujón de 0,15 s al 100 % para
     despegar, 0,8 s al PWM de la prueba midiendo la velocidad de los últimos 0,4 s, y vuelta
     marcha atrás igual para quedarse en el sitio. Con pilas nuevas: 0,70 -> ~165 mm/s,
     0,80 -> ~279 mm/s, 0,85 -> ~300 mm/s.
  3. Raspberry: `vcgencmd get_throttled` (si la Pi ha tenido baja tensión en su alimentación).

Recorre como mucho ~30 cm hacia delante y vuelve. La referencia es de otro suelo (casa), así
que diferencias de ±15 % son normales; por debajo del ~75 % de la referencia las pilas están
bajas, por debajo del ~50 % hay que cambiarlas.

Uso (en la Raspberry, robot en el suelo con ~30 cm libres delante y detrás):
    python3 ~/WaCLI/scripts/test_pilas.py
"""
import csv
import os
import subprocess
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
from wacli.config import default_config  # noqa: E402
from wacli.hal.pi_encoders import QuadratureEncoder  # noqa: E402
from wacli.hal.pi_motors import Motor  # noqa: E402

RAIZ = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
REF_VEL = {0.70: 165.0, 0.80: 279.0, 0.85: 300.0}     # mm/s, media de las dos ruedas, pilas nuevas
REF_ARRANQUE = (0.55, 0.75)
CFG = default_config()
MPC = CFG.mm_per_count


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


def main():
    print("Prueba de pilas: el robot avanzará y retrocederá hasta ~30 cm varias veces.")
    print(f"Raspberry: {throttled()}")
    os.makedirs(os.path.join(RAIZ, "logs"), exist_ok=True)
    ruta = os.path.abspath(os.path.join(RAIZ, "logs", time.strftime("pilas_%Y%m%d_%H%M%S.csv")))
    motors = [Motor(w.motor, CFG.pwm_freq_hz) for w in (CFG.left, CFG.right)]
    encs = [QuadratureEncoder(w.encoder) for w in (CFG.left, CFG.right)]
    resultados = {}
    u_arr = None
    try:
        with open(ruta, "w", newline="", encoding="utf-8") as f:
            log = csv.writer(f)
            log.writerow(["t_s", "fase", "pwm", "cuentas_izq_0.3s", "cuentas_der_0.3s", "v_izq_mm_s", "v_der_mm_s"])
            t0 = time.monotonic()
            print("\n1) Arranque (subiendo PWM poco a poco)...")
            u_arr = arranque(motors, encs, log, t0)
            time.sleep(0.5)
            # vuelve atrás lo que haya avanzado al arrancar
            if u_arr:
                tramo(motors, encs, 0.7, -1, log, t0)
            print("2) Velocidad con PWM fijo...")
            for u in (0.70, 0.80, 0.85, 1.00):
                ade = tramo(motors, encs, u, 1, log, t0)
                time.sleep(0.3)
                atr = tramo(motors, encs, u, -1, log, t0)
                time.sleep(0.3)
                resultados[u] = (ade, atr)
                print(f"   PWM {u:.2f}: adelante izq {ade[0]:5.0f} der {ade[1]:5.0f} | "
                      f"atrás izq {atr[0]:5.0f} der {atr[1]:5.0f} mm/s")
    except KeyboardInterrupt:
        print("\nInterrumpido.")
    finally:
        for m in motors:
            m.close()
        for e in encs:
            e.close()

    print("\n================ RESULTADO ================")
    print(f"Raspberry: {throttled()}")
    notas = []
    if u_arr is None:
        print("Arranque: NO arranca ni al 100 %  ->  pilas AGOTADAS (o algo bloquea las ruedas)")
        notas.append(0.0)
    else:
        ok = "normal" if u_arr <= REF_ARRANQUE[1] else ("alto: pilas bajas" if u_arr < 0.95 else "muy alto: pilas agotadas")
        print(f"Arranque: a PWM {u_arr:.2f} (pilas nuevas {REF_ARRANQUE[0]:.2f}-{REF_ARRANQUE[1]:.2f}) -> {ok}")
    for u, ref in REF_VEL.items():
        if u in resultados:
            ade = sum(resultados[u][0]) / 2
            pct = 100 * ade / ref
            notas.append(pct)
            print(f"PWM {u:.2f}: {ade:4.0f} mm/s adelante (pilas nuevas ~{ref:.0f}) -> {pct:3.0f} %")
    if 1.00 in resultados:
        print(f"PWM 1,00: {sum(resultados[1.00][0]) / 2:4.0f} mm/s adelante (velocidad máxima ahora)")
    if notas:
        media = sum(notas) / len(notas)
        if media >= 75:
            veredicto = "las pilas están BIEN"
        elif media >= 50:
            veredicto = "las pilas están BAJANDO: aguantan, pero el robot tiene menos fuerza (más atascos al girar)"
        else:
            veredicto = "las pilas están AGOTADAS: cámbialas"
        print(f"\nMedia {media:.0f} % de la referencia con pilas nuevas -> {veredicto}")
    print(f"CSV: {ruta}")


if __name__ == "__main__":
    main()
