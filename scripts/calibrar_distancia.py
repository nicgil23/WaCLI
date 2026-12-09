#!/usr/bin/env python3
"""Calibra la ESCALA DE DISTANCIA de un suelo: mm reales por cada mm que dicen los encoders.

1. Marca en el suelo dónde está un punto fijo del robot (p. ej. el borde delantero o el centro
   de una rueda) y pulsa Enter.
2. El robot avanza --mm milímetros REALES en recta (con la escala actual de ese suelo).
3. Mide con cinta cuánto ha avanzado de verdad ese mismo punto y escríbelo en cm.
4. Escala nueva = distancia real / distancia según los encoders (la que de verdad ha
   recorrido según ellos, no la pedida: el robot no para exactamente en el objetivo).
   Se guarda como "escala_distancia" de ese suelo en suelos.json (la usan la odometría y
   tesoro.py con ese suelo). Ejemplo real del 2026-12-08: con la escala 1,456, 1000 mm pedidos
   = 687 mm de encoder, y fueron 1030 mm reales -> 1030 / 687 = 1,499 (la 1,500 actual).

Uso (en la Raspberry, robot en el suelo con --mm + 20 cm libres delante):
    python3 ~/WaCLI/scripts/calibrar_distancia.py --suelo casa
    python3 ~/WaCLI/scripts/calibrar_distancia.py --suelo suelo_clase --mm 1500
"""
import argparse
import json
import os
import sys
import time

RAIZ = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.join(RAIZ, "src"))
from wacli.config import RUTA_SUELOS, cargar_suelos, default_config  # noqa: E402


def escala_nueva(real_mm, encoder_mm):
    """mm reales por mm de encoder, a partir de lo recorrido de verdad y según los encoders."""
    if encoder_mm <= 0:
        raise ValueError("el robot no ha avanzado según los encoders")
    return real_mm / encoder_mm


def pedir_cm(texto):
    while True:
        r = input(texto).strip().replace(",", ".").lower()
        if r == "q":
            return None
        try:
            v = float(r)
            if v > 0:
                return v
        except ValueError:
            pass
        print("   Escribe los cm medidos, p. ej. 98.5 (o q para salir sin guardar).")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--suelo", required=True, help="perfil de suelos.json donde guardar la escala")
    ap.add_argument("--mm", type=float, default=1000.0, help="mm reales a avanzar")
    ap.add_argument("--vel", type=float, default=120.0, help="mm/s reales")
    a = ap.parse_args()

    datos = cargar_suelos()
    if a.suelo not in datos.get("suelos", {}):
        sys.exit(f"El suelo '{a.suelo}' no está en suelos.json: calíbralo antes (giros) o elige otro.")
    os.environ["WACLI_SUELO"] = a.suelo
    cfg = default_config()
    k = cfg.distance_scale
    print(f"Suelo '{a.suelo}': escala actual {k:.4f} mm reales por mm de encoder.")
    print(f"El robot avanzará {a.mm / 10:.0f} cm reales en recta ({a.mm / k:.0f} mm de encoder).")
    input("Marca en el suelo un punto fijo del robot (borde delantero o centro de una rueda) y pulsa Enter...")

    from wacli.core.drive import Drive
    from wacli.core.motion import move_straight, wait_stopped
    with Drive(cfg) as robot:
        r = move_straight(robot, a.mm / k, a.vel / k)
        wait_stopped(robot)
    enc = r["distance_mm"]
    print(f"\nResultado {r['result']}: {enc:.0f} mm de encoder = {enc * k:.0f} mm reales con la escala actual "
          f"(desvío de rumbo {r['heading_deg']:+.1f}°).")
    real_cm = pedir_cm("¿Cuántos CENTÍMETROS ha avanzado DE VERDAD ese punto? (medido con cinta): ")
    if real_cm is None:
        print("Sin guardar.")
        return
    nueva = escala_nueva(real_cm * 10.0, enc)
    print(f"\nEscala nueva = {real_cm * 10:.0f} mm reales / {enc:.0f} mm de encoder = {nueva:.4f} "
          f"(antes {k:.4f}; {100 * (nueva / k - 1):+.1f} %).")
    if input("¿Guardarla en suelos.json para este suelo? (Enter = sí, n = no): ").strip().lower() == "n":
        print("Sin guardar.")
        return
    datos = cargar_suelos()                         # releer por si ha cambiado mientras tanto
    perfil = datos["suelos"][a.suelo]
    perfil["escala_distancia"] = round(nueva, 4)
    perfil["escala_fecha"] = time.strftime("%Y-%m-%d %H:%M")
    perfil["escala_nota"] = (f"recto {a.mm:.0f} mm pedidos: {enc:.0f} mm de encoder, {real_cm * 10:.0f} mm reales "
                             f"(escala anterior {k:.4f})")
    with open(RUTA_SUELOS, "w", encoding="utf-8") as f:
        json.dump(datos, f, indent=2, ensure_ascii=False)
    print(f"Guardada: suelo '{a.suelo}', escala {nueva:.4f}. La usarán la odometría y tesoro.py con este suelo.")


if __name__ == "__main__":
    main()
