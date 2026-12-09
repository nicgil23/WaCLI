#!/usr/bin/env python3
"""Calibra los giros para un suelo: ajusta la VÍA EFECTIVA de cada lado y la guarda en suelos.json.

Los encoders miden cuánto gira cada rueda, pero no cuánto derrapan: en cada suelo (y a cada
lado: izquierda y derecha no derrapan igual) la misma vuelta de rueda gira el robot un ángulo
distinto. Por cada lado, el script hace 4 giros de 90° (360° en total), tú miras cuánto se ha
pasado o quedado corto respecto a como empezó, y recalcula:

    vía_nueva = vía_usada · ángulo_encoders / ángulo_real

Se repite hasta que digas que ha quedado bien (0). Guarda en suelos.json `track_der_mm` y/o
`track_izq_mm` del suelo y lo deja como suelo ACTUAL (lo usará todo el código).

Uso (en la Raspberry, robot en el suelo con ~30 cm libres alrededor):
    python3 ~/WaCLI/scripts/calibrar_giro.py --suelo clase                    # derecha y luego izquierda
    python3 ~/WaCLI/scripts/calibrar_giro.py --suelo clase --lado izquierda   # sólo un lado
Para usar otro suelo ya calibrado sin recalibrar:  WACLI_SUELO=casa python3 ...
"""
import argparse
import json
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
from wacli.config import RUTA_SUELOS, cargar_suelos, default_config  # noqa: E402
from wacli.core.drive import Drive  # noqa: E402
from wacli.core.motion import TURN_SPEED, turn_safe  # noqa: E402

LADOS = {"derecha": (-1, "track_der_mm"), "izquierda": (1, "track_izq_mm")}


def preguntar_error():
    print("\n   El robot ha dado 4 giros de 90° = UNA VUELTA COMPLETA (360°). Compara hacia dónde")
    print("   mira AHORA con hacia dónde miraba al EMPEZAR, y escribe la diferencia en GRADOS (°):")
    print("     + (positivo): se ha PASADO, ha girado DE MÁS.       Ej.: le sobran 10° -> 10")
    print("     - (negativo): se ha QUEDADO CORTO, le ha FALTADO.   Ej.: le faltan 10° -> -10")
    print("     0: mira exactamente igual que al empezar (calibrado).   q: terminar sin guardar.")
    print("   Referencia: un cuarto de vuelta son 90°; una baldosa o una junta del suelo ayuda a verlo.")
    while True:
        r = input("   Grados (+ se pasa, - se queda corto): ").strip().lower().replace(",", ".").replace("°", "")
        if r == "q":
            return None
        try:
            v = float(r)
        except ValueError:
            print("   Escribe un número de GRADOS, por ejemplo 10, -15 o 0.")
            continue
        if abs(v) > 90 and input(f"   ¿Seguro? {v:+.0f}° es más de un cuarto de vuelta (s = sí): ").strip().lower() != "s":
            continue
        return v


def cuatro_giros(cfg, signo, vel):
    """4 giros de 90° hacia `signo`; devuelve el total según encoders (None si no pudo girar)."""
    total = 0.0
    with Drive(cfg) as robot:
        for i in range(4):
            g = turn_safe(robot, signo * 90, vel)
            total += g["angle_deg"]
            extra = f", {g['recuperaciones']} recuperación(es)" if g["recuperaciones"] else ""
            print(f"   giro {i + 1}: {g['result']} {g['angle_deg']:+.1f}° (intentos {g['tries']}{extra})")
            if not g["result"].startswith("OK"):
                print("   ⚠ No ha podido girar: revisa que no toque nada y las pilas, y repite.")
                return None
            time.sleep(0.5)
    print(f"   Total según encoders: {total:+.1f}°")
    return total


def calibrar_lado(cfg, lado, vel):
    """Devuelve la vía calibrada para `lado`, o None si se cancela."""
    signo, clave = LADOS[lado]
    via = getattr(cfg, clave) or cfg.track_mm
    print(f"\n======== Giros a la {lado.upper()} (vía inicial {via:.1f} mm) ========")
    while True:
        setattr(cfg, clave, via)
        input(f"Fíjate en hacia dónde mira el robot y pulsa Enter: 4 giros de {signo * 90:+d}°...")
        total = cuatro_giros(cfg, signo, vel)
        if total is None:
            continue
        err = preguntar_error()
        if err is None:
            return None
        if abs(err) < 0.5:
            return via
        real = abs(total) + err
        nueva = round(via * abs(total) / real, 1)
        print(f"   Ángulo real ≈ {real:.0f}° -> vía {via:.1f} · {abs(total):.1f} / {real:.0f} = {nueva:.1f} mm")
        via = nueva
        if input("   ¿Repetir para comprobar con la vía nueva? (Enter = sí, n = guardar ya): ").strip().lower() == "n":
            return via


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--suelo", required=True, help="nombre del suelo (p. ej. clase, casa, pista)")
    ap.add_argument("--lado", choices=("ambos", "derecha", "izquierda"), default="ambos")
    ap.add_argument("--vel", type=float, default=TURN_SPEED, help="°/s")
    # Igual que tesoro.py (--pwm-giro / --vel-min-giro): la vía calibrada depende de con cuánta
    # potencia gira (2026-12-08: con 0,80 la derecha daba 109,1 mm; con 1,0, 104,7).
    ap.add_argument("--pwm-giro", dest="pwm_giro", type=float, default=1.0,
                    help="PWM base al girar sobre sí mismo (el mismo que usa tesoro.py)")
    ap.add_argument("--vel-min-giro", dest="vel_min_giro", type=float, default=90.0,
                    help="mm/s mínimos de cada rueda al girar (el mismo que usa tesoro.py)")
    a = ap.parse_args()

    datos = cargar_suelos()
    cfg = default_config()
    perfil = datos.get("suelos", {}).get(a.suelo, {})
    cfg.track_mm = float(perfil.get("track_mm", cfg.track_mm))
    cfg.track_der_mm = perfil.get("track_der_mm")
    cfg.track_izq_mm = perfil.get("track_izq_mm")
    cfg.control.pivot_u_kinetic = a.pwm_giro
    cfg.control.pivot_v_min_mm_s = a.vel_min_giro
    print(f"Suelo '{a.suelo}' ({'ya existe' if perfil else 'nuevo'}): vía derecha "
          f"{cfg.track_for(-90):.1f} mm, izquierda {cfg.track_for(90):.1f} mm")

    lados = ("derecha", "izquierda") if a.lado == "ambos" else (a.lado,)
    for lado in lados:
        via = calibrar_lado(cfg, lado, a.vel)
        if via is None:
            print("Terminado sin guardar.")
            return
        perfil[LADOS[lado][1]] = via
        print(f"   -> vía {lado}: {via:.1f} mm")

    perfil.setdefault("track_mm", cfg.track_mm)
    perfil["fecha"] = time.strftime("%Y-%m-%d")
    datos.setdefault("suelos", {})[a.suelo] = perfil
    datos["actual"] = a.suelo
    with open(RUTA_SUELOS, "w", encoding="utf-8") as f:
        json.dump(datos, f, indent=2, ensure_ascii=False)
    print(f"\nGuardado en {os.path.abspath(RUTA_SUELOS)}: suelo '{a.suelo}' (ACTUAL) con vía derecha "
          f"{perfil.get('track_der_mm', cfg.track_mm)} mm e izquierda {perfil.get('track_izq_mm', cfg.track_mm)} mm.")


if __name__ == "__main__":
    main()
