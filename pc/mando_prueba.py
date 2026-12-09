#!/usr/bin/env python3
"""PRUEBA DEL MANDO en el PC (no se conecta al robot): lee un mando de PS5 (DualSense) por
cable y enseña en directo lo que leería el robot y la orden que le daría.

Enseña el dibujo del mando con lo que tocas y la orden que recibiría el robot, con la misma
traducción que usa el robot (src/wacli/mando.py): R2 acelerar, L2 atrás, stick curva,
□ mantenido giro en el sitio, ○ parar, L1/R1 nivel, △ freno por obstáculo, OPTIONS salir.

Uso (en el PC, con el mando enchufado por USB):
    python pc/mando_prueba.py           # lectura con nombres (R2, L2, stick...)
    python pc/mando_prueba.py --crudo   # todos los ejes y botones en bruto (para identificarlos)
Necesita pygame:  python -m pip install pygame
"""
import argparse
import os
import sys
import time

# Sin ventana: que SDL lea el mando aunque la terminal no sea "su" ventana
os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")
os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
import pygame  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))

def con_nombres(indice):
    """Pantalla completa: dibujo del mando y la orden que recibiría el robot (la misma
    traducción que usa el robot: src/wacli/mando.py)."""
    from pygame._sdl2 import controller
    from vista_mando import pantalla, redibujar
    from wacli.estilo import Estilo, color_por_defecto
    from wacli.mando import Entrada, ordenar
    controller.init()
    if not controller.is_controller(indice):
        sys.exit("SDL no lo reconoce como mando estándar: prueba con --crudo.")
    c = controller.Controller(indice)
    es = Estilo(color_por_defecto())
    eje = lambda a: c.get_axis(a) / 32767.0               # noqa: E731
    e = Entrada()
    antes = {}

    def flanco(boton):
        ahora = bool(c.get_button(boton))
        pulsado = ahora and not antes.get(boton, False)
        antes[boton] = ahora
        return pulsado

    sys.stdout.write("\x1b[2J\x1b[?25l" if es.color else "")
    try:
        while True:
            pygame.event.pump()
            if flanco(pygame.CONTROLLER_BUTTON_START):
                break
            if flanco(pygame.CONTROLLER_BUTTON_LEFTSHOULDER):
                e.nivel = max(1, e.nivel - 1)
            if flanco(pygame.CONTROLLER_BUTTON_RIGHTSHOULDER):
                e.nivel = min(5, e.nivel + 1)
            if flanco(pygame.CONTROLLER_BUTTON_Y):
                e.freno = not e.freno
            e.r2 = max(0.0, eje(pygame.CONTROLLER_AXIS_TRIGGERRIGHT))
            e.l2 = max(0.0, eje(pygame.CONTROLLER_AXIS_TRIGGERLEFT))
            e.lx = max(-1.0, eje(pygame.CONTROLLER_AXIS_LEFTX))
            e.cuadrado = bool(c.get_button(pygame.CONTROLLER_BUTTON_X))
            e.circulo = bool(c.get_button(pygame.CONTROLLER_BUTTON_B))
            b = c.get_button
            crudo = (e.r2, e.l2, e.lx, b(pygame.CONTROLLER_BUTTON_LEFTSHOULDER), b(pygame.CONTROLLER_BUTTON_RIGHTSHOULDER),
                     b(pygame.CONTROLLER_BUTTON_Y), b(pygame.CONTROLLER_BUTTON_START), b(pygame.CONTROLLER_BUTTON_A))
            lineas = pantalla(es, e, ordenar(e), None, False, crudo, "", con_robot=False)
            if es.color:
                sys.stdout.write(redibujar(lineas))
            else:
                sys.stdout.write("\n".join(lineas) + "\n")
            sys.stdout.flush()
            time.sleep(0.1)
    finally:
        if es.color:
            sys.stdout.write("\x1b[?25h")


def crudo(indice):
    j = pygame.joystick.Joystick(indice)
    print(f"Mando: {j.get_name()} | {j.get_numaxes()} ejes, {j.get_numbuttons()} botones, "
          f"{j.get_numhats()} crucetas\nMueve cada control y apunta qué número cambia. Ctrl+C para salir.\n")
    while True:
        pygame.event.pump()
        ejes = " ".join(f"{k}:{j.get_axis(k):+.2f}" for k in range(j.get_numaxes()))
        botones = "".join(str(k % 10) if j.get_button(k) else "·" for k in range(j.get_numbuttons()))
        hats = " ".join(str(j.get_hat(k)) for k in range(j.get_numhats()))
        sys.stdout.write(f"\r ejes {ejes} | botones {botones} | cruceta {hats}   ")
        sys.stdout.flush()
        time.sleep(0.03)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--crudo", action="store_true", help="ver todos los ejes y botones en bruto")
    a = ap.parse_args()
    pygame.init()
    pygame.joystick.init()
    if pygame.joystick.get_count() == 0:
        sys.exit("No veo ningún mando: enchúfalo por USB (cable de datos, no sólo de carga) y repite.")
    try:
        crudo(0) if a.crudo else con_nombres(0)
    except KeyboardInterrupt:
        pass
    finally:
        print("\nFin de la prueba del mando.")
        pygame.quit()


if __name__ == "__main__":
    main()
