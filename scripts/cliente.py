#!/usr/bin/env python3
"""Cliente del robot: menú en terminal + botones físicos + avisos con los LEDs.

    python3 ~/WaCLI/scripts/cliente.py

SW1 (B24) = sigue líneas · SW2 (B4) = tesoro con la normativa · SW3 (B6) = parar / cancelar.
SALIDA ARMADA: se eligen por consola perfil, suelo y datos; el robot queda armado y SÓLO sale
al pulsar SW1 o SW2 (la terminal no da la salida). SW3 desarma.
Detalles (menús, LEDs, cómo se para cada programa): src/wacli/cliente.py.

Opciones para probarlo sin el hardware: --sin-botones, --sin-leds.
Si se usa por SSH, mejor dentro de `tmux` (si se corta la conexión, el cliente sigue).
"""
import argparse
import json
import os
import signal
import subprocess
import sys

RAIZ = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.join(RAIZ, "src"))
from wacli.cliente import BOTONES, Cliente, LectorTerminal, construir_menu  # noqa: E402
from wacli.config import cargar_suelos, default_config  # noqa: E402


def lanzar(cmd, interactivo):
    # Los programas no interactivos no leen la terminal: así las teclas no se les cuelan.
    return subprocess.Popen(cmd, cwd=RAIZ, stdin=None if interactivo else subprocess.DEVNULL)


def parar_motores():
    """Red de seguridad al acabar cualquier programa: motores en rueda libre."""
    try:
        from wacli.hal.pi_motors import rueda_libre_y_soltar
        cfg = default_config()
        rueda_libre_y_soltar([cfg.left.motor, cfg.right.motor])     # lgpio: los pines quedan LIBRES
    except Exception as e:          # el programa aún tiene los pines o no hay hardware
        print(f"  (aviso: no he podido asegurar los motores: {e})")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sin-botones", action="store_true", help="no usar los botones físicos")
    ap.add_argument("--sin-leds", action="store_true", help="no usar los LEDs")
    a = ap.parse_args()

    def leer_suelos():
        """Suelos de suelos.json, leídos en el momento (un suelo recién calibrado aparece)."""
        return sorted(cargar_suelos().get("suelos", {}))

    ruta_perfiles = os.path.join(RAIZ, "perfiles.json")

    def leer_perfiles():
        """perfiles.json leído en el momento (lo editado desde Ajustes se usa al instante)."""
        try:
            with open(ruta_perfiles, encoding="utf-8") as f:
                return json.load(f)
        except (OSError, ValueError) as e:
            print(f"  (aviso: no puedo leer perfiles.json: {e})")
            return {}

    def guardar_perfiles(datos):
        with open(ruta_perfiles, "w", encoding="utf-8") as f:
            json.dump(datos, f, indent=2, ensure_ascii=False)

    menu, por_boton = construir_menu(sys.executable, os.path.join(RAIZ, "scripts"), leer_suelos,
                                     leer_perfiles, guardar_perfiles, os.path.join(RAIZ, "logs"))

    leds = abrir_leds = None
    if not a.sin_leds:
        from wacli.hal.pi_leds import Leds
        abrir_leds = Leds
        leds = Leds()

    from wacli.estilo import Estilo, color_por_defecto

    def info():
        """Bajo el nombre: suelo por defecto y versión desplegada."""
        txt = f"suelo {cargar_suelos().get('actual', '?')}"
        ruta_v = os.path.join(RAIZ, "VERSION")
        if os.path.exists(ruta_v):
            with open(ruta_v, encoding="utf-8") as f:
                txt += f" · versión {f.read().strip()}"
        return txt

    cli = Cliente(menu, por_boton, LectorTerminal(), lanzar, leds=leds, abrir_leds=abrir_leds,
                  parar_motores=parar_motores, cfg_ruta=os.path.join(RAIZ, "cliente.json"),
                  estilo=Estilo(color_por_defecto()), info=info)

    botones = []
    if not a.sin_botones:
        from gpiozero import Button
        for n, pin in BOTONES.items():
            b = Button(pin, pull_up=True, bounce_time=0.05)    # activos a nivel bajo
            b.when_pressed = (lambda n=n: cli.boton(n))
            botones.append(b)

    # Con un programa en marcha, Ctrl+C lo recibe el programa (mismo grupo de procesos) y el
    # cliente lo ignora: sólo vuelve al menú cuando el programa termina.
    def sigint(*_):
        if cli.proceso is None:
            raise KeyboardInterrupt
    signal.signal(signal.SIGINT, sigint)

    print("\x1b[2J\x1b[H" if cli.es.color else "", end="")      # pantalla limpia al empezar
    try:
        cli.ejecutar()
    except KeyboardInterrupt:
        print()
    finally:
        if cli.proceso:
            cli.parar_proceso()
        for b in botones:
            b.close()
        if cli.leds:
            cli.leds.off()
            cli.leds.close()
        print("Cliente cerrado.")


if __name__ == "__main__":
    main()
