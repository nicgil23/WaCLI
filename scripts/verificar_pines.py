#!/usr/bin/env python3
"""¿Deja el cliente libres los pines que necesitan los programas que lanza? (NO mueve el robot)

Repite en este proceso lo que hace scripts/cliente.py con los GPIO (abre LEDs y botones,
asegura los motores tras cada programa varias veces, suelta los LEDs antes del tesoro) y, como
un programa lanzado por él, un proceso HIJO intenta reservar todos los pines que usan los
programas: motores (como salida a 0 = parados), encoders y LEDs. Cualquier 'GPIO busy' es un
fallo. Ejecútalo con el cliente CERRADO (si no, el cliente de verdad tiene los botones).

Uso (en la Raspberry):  python3 ~/WaCLI/scripts/verificar_pines.py
"""
import os
import subprocess
import sys

RAIZ = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.join(RAIZ, "src"))
sys.path.insert(0, os.path.join(RAIZ, "scripts"))
from wacli.cliente import BOTONES  # noqa: E402
from wacli.config import default_config  # noqa: E402
from wacli.hal.pi_leds import L1_PIN, L2_PIN, L3_PIN, Leds  # noqa: E402

HIJO = r'''
import json, sys, lgpio
salidas, entradas = json.loads(sys.argv[1]), json.loads(sys.argv[2])
h = lgpio.gpiochip_open(0)
mal = []
for pin in salidas:
    try:
        lgpio.gpio_claim_output(h, pin, 0); lgpio.gpio_free(h, pin)
    except Exception as e:
        mal.append(f"B{pin}: {e}")
for pin in entradas:
    try:
        lgpio.gpio_claim_input(h, pin); lgpio.gpio_free(h, pin)
    except Exception as e:
        mal.append(f"B{pin}: {e}")
lgpio.gpiochip_close(h)
print("; ".join(mal) if mal else "libres")
sys.exit(1 if mal else 0)
'''


def hijo(salidas, entradas):
    import json
    r = subprocess.run([sys.executable, "-c", HIJO, json.dumps(salidas), json.dumps(entradas)],
                       capture_output=True, text=True)
    return r.returncode == 0, (r.stdout + r.stderr).strip()


def main():
    from gpiozero import Button
    from cliente import parar_motores
    cfg = default_config()
    motores = [p for w in (cfg.left, cfg.right) for p in (w.motor.pin_en, w.motor.pin_in_a, w.motor.pin_in_b)]
    encoders = [p for w in (cfg.left, cfg.right) for p in (w.encoder.pin_a, w.encoder.pin_b)]
    leds_pins = [p for p in (L1_PIN, L2_PIN, L3_PIN) if p is not None]

    fallos = 0
    leds = Leds()
    botones = [Button(pin, pull_up=True, bounce_time=0.05) for pin in BOTONES.values()]
    try:
        for n in range(3):                  # como tras tres programas seguidos
            parar_motores()
            ok, txt = hijo(motores + [], encoders)
            print(f"Tras asegurar los motores ({n + 1}.ª vez): motores y encoders {txt}  {'OK' if ok else 'FALLO'}")
            fallos += not ok
        ok, txt = hijo(leds_pins, [])
        print(f"Con los LEDs del cliente abiertos, el hijo NO debe poder cogerlos: {txt}  "
              f"{'OK' if not ok else 'FALLO (¿LEDs no abiertos?)'}")
        fallos += ok
        leds.close()                        # lo que hace el cliente antes del tesoro
        ok, txt = hijo(motores + leds_pins, encoders)
        print(f"Con los LEDs soltados (tesoro): motores, encoders y LEDs {txt}  {'OK' if ok else 'FALLO'}")
        fallos += not ok
        leds = Leds()                       # y al acabar los vuelve a abrir
        leds.close()
        ok, txt = hijo(leds_pins, [])
        print(f"Reabrir y volver a soltar los LEDs: {txt}  {'OK' if ok else 'FALLO'}")
        fallos += not ok
    finally:
        for b in botones:
            b.close()
        leds.close()
    print("\nTODO OK: el cliente deja libres los pines de los programas." if not fallos
          else f"\n{fallos} FALLO(S)")
    sys.exit(1 if fallos else 0)


if __name__ == "__main__":
    main()
