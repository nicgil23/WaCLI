#!/usr/bin/env python3
"""CONDUCIR EL ROBOT CON EL MANDO DE PS5 (lado del PC).

1. En el robot, lanza el receptor: desde el cliente (menú 8, "Control con mando") o por SSH:
       python3 ~/WaCLI/scripts/control_mando.py
2. En el PC, con el mando enchufado por USB y la misma wifi que el robot:
       python pc/mando_robot.py                       (robot en raspberrypi.local)
       python pc/mando_robot.py --robot 192.168.1.50  (o su IP)

Controles:
    R2          acelerar (la presión = la velocidad)      L2   marcha atrás
    stick izq.  girar mientras avanza (curva; cuanto más, más cerrada)
    □ mantenido GIRO EN EL SITIO: el stick manda el sentido y la velocidad del giro
    ○           PARADA con freno                          L1 / R1  nivel de velocidad - / +
    △           freno por obstáculo sí / no               OPTIONS  salir (el robot para y espera)
Si se cierra este programa o se corta la wifi, el robot se para solo en 0,3 s.
Sólo PC: sin el robot, prueba el mando con  python pc/mando_prueba.py
"""
import argparse
import json
import os
import socket
import sys
import time

os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")
os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
import pygame  # noqa: E402

from wacli.estilo import Estilo, color_por_defecto  # noqa: E402
from wacli.mando import MAGIA, NIVELES, PUERTO, Entrada, ordenar  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from vista_mando import pantalla, redibujar  # noqa: E402

PERIODO = 1 / 30


class Flanco:
    """True sólo en el instante en que se pulsa un botón (no mientras se mantiene)."""
    def __init__(self):
        self.antes = False

    def __call__(self, ahora):
        pulsado = ahora and not self.antes
        self.antes = ahora
        return pulsado


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot", default="raspberrypi.local", help="nombre o IP de la Raspberry")
    ap.add_argument("--puerto", type=int, default=PUERTO)
    a = ap.parse_args()

    try:
        ip = socket.gethostbyname(a.robot)
    except OSError:
        sys.exit(f"No encuentro '{a.robot}' en la red: ¿misma wifi? Prueba con --robot y su IP.")
    pygame.init()
    from pygame._sdl2 import controller
    controller.init()
    if controller.get_count() == 0 or not controller.is_controller(0):
        sys.exit("No veo el mando: enchúfalo por USB (cable de datos) y repite.")
    c = controller.Controller(0)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setblocking(False)
    es = Estilo(color_por_defecto())
    grande = es.color                           # terminal de verdad: pantalla completa con el dibujo
    if grande:
        sys.stdout.write("\x1b[2J\x1b[?25l")    # limpiar y esconder el cursor
    else:
        print(__doc__.split("Controles:")[1].split("Si se cierra")[0])
        print(f"Mando: {c.name}  ->  robot {a.robot} ({ip}:{a.puerto}). OPTIONS para salir.\n")
    vuelta = 0

    e = Entrada()
    l1, r1, tri, opt = Flanco(), Flanco(), Flanco(), Flanco()
    eje = lambda k: c.get_axis(k) / 32767.0               # noqa: E731
    seq, estado, t_estado = 0, None, 0.0
    try:
        while True:
            t0 = time.monotonic()
            pygame.event.pump()
            if opt(c.get_button(pygame.CONTROLLER_BUTTON_START)):
                break
            if l1(c.get_button(pygame.CONTROLLER_BUTTON_LEFTSHOULDER)):
                e.nivel = max(1, e.nivel - 1)
            if r1(c.get_button(pygame.CONTROLLER_BUTTON_RIGHTSHOULDER)):
                e.nivel = min(5, e.nivel + 1)
            if tri(c.get_button(pygame.CONTROLLER_BUTTON_Y)):
                e.freno = not e.freno
            e.r2 = max(0.0, eje(pygame.CONTROLLER_AXIS_TRIGGERRIGHT))
            e.l2 = max(0.0, eje(pygame.CONTROLLER_AXIS_TRIGGERLEFT))
            e.lx = max(-1.0, eje(pygame.CONTROLLER_AXIS_LEFTX))
            e.cuadrado = bool(c.get_button(pygame.CONTROLLER_BUTTON_X))     # □ en el mando de PlayStation
            e.circulo = bool(c.get_button(pygame.CONTROLLER_BUTTON_B))      # ○
            seq += 1
            try:
                sock.sendto(json.dumps({"magia": MAGIA, "seq": seq, **e.a_dict()}).encode("utf-8"), (ip, a.puerto))
            except OSError:
                pass
            while True:                                                     # estado que devuelve el robot
                try:
                    m = json.loads(sock.recvfrom(2048)[0].decode("utf-8"))
                    if m.get("magia") == MAGIA:
                        estado, t_estado = m, time.monotonic()
                except (BlockingIOError, ConnectionResetError, ValueError):
                    break
            o = ordenar(e)
            conectado = bool(estado) and time.monotonic() - t_estado < 0.5
            vuelta += 1
            if grande:
                if vuelta % 3 == 0:             # ~10 veces por segundo
                    boton = c.get_button
                    crudo = (e.r2, e.l2, e.lx, boton(pygame.CONTROLLER_BUTTON_LEFTSHOULDER),
                             boton(pygame.CONTROLLER_BUTTON_RIGHTSHOULDER), boton(pygame.CONTROLLER_BUTTON_Y),
                             boton(pygame.CONTROLLER_BUTTON_START), boton(pygame.CONTROLLER_BUTTON_A))
                    sys.stdout.write(redibujar(pantalla(es, e, o, estado, conectado, crudo,
                                                        f"{a.robot} ({ip})  ·  mando: {c.name}")))
                    sys.stdout.flush()
            elif conectado:
                sh = lambda v: " -- " if v is None else f"{v:4.0f}"          # noqa: E731
                robot = (f"ROBOT: {estado['texto']:40s} x {estado['x']:6.1f} y {estado['y']:6.1f} "
                         f"θ {estado['th']:+6.1f}° Sharp {sh(estado['izq'])} {sh(estado['der'])}")
            else:
                robot = "ROBOT: sin respuesta (¿está lanzado control_mando.py? ¿misma wifi?)".ljust(95)
            if not grande:
                sys.stdout.write(f"\r nivel {e.nivel} ({NIVELES[e.nivel] / 10:.0f} cm/s) freno {'sí' if e.freno else 'NO'} | "
                                 f"mando: {o.texto:28s} ruedas {o.izq / 10:+5.1f} {o.der / 10:+5.1f} cm/s | {robot} ")
                sys.stdout.flush()
            time.sleep(max(0.0, PERIODO - (time.monotonic() - t0)))
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(3):                      # que el robot pare ya (si no, para en 0,3 s igualmente)
            try:
                sock.sendto(json.dumps({"magia": MAGIA, "seq": seq + 1, **Entrada(nivel=e.nivel).a_dict()})
                            .encode("utf-8"), (ip, a.puerto))
            except OSError:
                pass
        sock.close()
        pygame.quit()
        if grande:
            sys.stdout.write("\x1b[?25h")         # volver a enseñar el cursor
        print("\nMando desconectado: el robot se para.")


if __name__ == "__main__":
    main()
