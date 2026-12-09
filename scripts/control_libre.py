#!/usr/bin/env python3
"""CONTROL LIBRE: conducir el robot con las flechas del teclado (por SSH o desde el cliente).

    ↑ / W   adelante            ↓ / S   atrás
    ← / A   girar a la izquierda sobre sí mismo
    → / D   girar a la derecha sobre sí mismo
    Q / E   curva adelante a la izquierda / a la derecha
    1 ... 5 velocidad (1 = muy lenta, 3 = normal, 5 = rápida)
    espacio PARAR          G  activar/desactivar el freno por obstáculo (Sharp)
    X       salir          (Ctrl+C o SW3 desde el cliente también)

Se mueve MIENTRAS MANTIENES la tecla. Una terminal no avisa al soltar una tecla, sólo repite la
pulsación (tras ~0,5 s, ~30 veces por segundo); así que el robot se para solo si dejan de
llegar pulsaciones: 0,6 s tras la primera (lo que tarda la repetición en empezar) y 0,2 s una
vez está repitiendo. Si se corta el SSH, también se para.

Freno por obstáculo (activado al empezar): si un Sharp ve algo a menos de --parada-cm, no deja
ir hacia delante (sí girar y retroceder). Muestra la odometría (x, y, θ desde donde salió).

Uso (en la Raspberry, en una terminal de verdad):
    python3 ~/WaCLI/scripts/control_libre.py
"""
import argparse
import math
import os
import select
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))

# Velocidad de cada nivel: (recta mm/s, giro sobre sí mismo mm/s por rueda)
NIVELES = {1: (80, 90), 2: (120, 100), 3: (170, 120), 4: (230, 140), 5: (300, 170)}
CURVA = 0.45                      # en curva la rueda de dentro va al 45 % de la de fuera
ATRAS = 0.7                       # marcha atrás al 70 % (no se ve lo que hay detrás)

TECLAS = {
    "\x1b[A": "adelante", "\x1bOA": "adelante", "w": "adelante",
    "\x1b[B": "atras", "\x1bOB": "atras", "s": "atras",
    "\x1b[D": "izquierda", "\x1bOD": "izquierda", "a": "izquierda",
    "\x1b[C": "derecha", "\x1bOC": "derecha", "d": "derecha",
    "q": "curva_izq", "e": "curva_der",
    " ": "parar", "x": "salir", "g": "freno",
}


def trocear(texto):
    """Separa lo leído de la terminal en teclas (las flechas son secuencias de 3 caracteres)."""
    out, i = [], 0
    while i < len(texto):
        if texto[i] == "\x1b" and i + 2 < len(texto) and texto[i + 1] in "[O":
            out.append(texto[i:i + 3])
            i += 3
        else:
            out.append(texto[i].lower())
            i += 1
    return out


class Mando:
    """Lógica del mando sin hardware: teclas -> velocidades de rueda, con hombre muerto."""

    def __init__(self, nivel=2, t_primera=0.6, t_repite=0.2, umbral_repite=0.15):
        self.nivel = nivel
        self.t_primera, self.t_repite, self.umbral_repite = t_primera, t_repite, umbral_repite
        self.accion = None
        self.t_ultima = -math.inf
        self.repitiendo = False
        self.freno = True
        self.salir = False

    def tecla(self, k, now):
        if k in ("1", "2", "3", "4", "5"):
            self.nivel = int(k)
            return
        a = TECLAS.get(k)
        if a is None:
            return
        if a == "salir":
            self.salir, self.accion = True, None
        elif a == "parar":
            self.accion = None
        elif a == "freno":
            self.freno = not self.freno
        else:
            # misma tecla muy seguida = la repetición automática de la terminal
            self.repitiendo = a == self.accion and now - self.t_ultima < self.umbral_repite
            self.accion, self.t_ultima = a, now

    def activa(self, now):
        """Acción vigente (None = parado) aplicando el hombre muerto."""
        if self.accion is None:
            return None
        limite = self.t_repite if self.repitiendo else self.t_primera
        if now - self.t_ultima > limite:
            self.accion = None
        return self.accion

    def ruedas(self, now, obstaculo=False):
        """(izq, der) en mm/s y el texto de lo que hace."""
        a = self.activa(now)
        v, vg = NIVELES[self.nivel]
        if a in ("adelante", "curva_izq", "curva_der") and obstaculo and self.freno:
            return (0.0, 0.0), "OBSTÁCULO delante: sólo girar o atrás"
        return {
            None: ((0.0, 0.0), "parado"),
            "adelante": ((v, v), "adelante"),
            "atras": ((-v * ATRAS, -v * ATRAS), "atrás"),
            "izquierda": ((-vg, vg), "gira izquierda"),
            "derecha": ((vg, -vg), "gira derecha"),
            "curva_izq": ((v * CURVA, v), "curva izquierda"),
            "curva_der": ((v, v * CURVA), "curva derecha"),
        }[a]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--nivel", type=int, default=2, choices=sorted(NIVELES), help="velocidad inicial")
    ap.add_argument("--parada-cm", type=float, default=12.0, help="freno por obstáculo (cm)")
    ap.add_argument("--suelo", default=None, help="perfil de suelos.json (por defecto el ACTUAL)")
    ap.add_argument("--espera-repeticion", type=float, default=0.6,
                    help="s que aguanta tras la PRIMERA pulsación (súbelo si el robot da tirones al empezar)")
    a = ap.parse_args()
    if not sys.stdin.isatty():
        sys.exit("Necesita una terminal de verdad (ssh -t, o lánzalo desde el cliente).")
    if a.suelo:
        os.environ["WACLI_SUELO"] = a.suelo

    import signal
    import termios
    import tty

    def terminar(*_):                          # SIGTERM (el cliente, si Ctrl+C no basta) = Ctrl+C
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, terminar)
    from wacli.config import default_config
    from wacli.core.drive import Drive
    from wacli.core.odometry import Odometry
    from wacli.hal.pi_sharp import SharpPair

    cfg = default_config()
    cfg.control.pivot_u_kinetic = 1.0          # como el tesoro: los giros sobre sí mismo se atascan
    cfg.control.pivot_v_min_mm_s = 90.0
    mando = Mando(a.nivel, t_primera=a.espera_repeticion)
    print(__doc__.split("Se mueve")[0].split("\n", 2)[2])
    print(f"Suelo '{cfg.floor}'. Velocidad {mando.nivel}. Freno por obstáculo a {a.parada_cm:.0f} cm.\n")

    fd = sys.stdin.fileno()
    viejo = termios.tcgetattr(fd)
    sharps = SharpPair()
    robot = Drive(cfg).start()
    odo = Odometry(cfg).attach(robot)
    try:
        tty.setcbreak(fd)                      # tecla a tecla, sin eco; Ctrl+C sigue funcionando
        t_pinta = 0.0
        while not mando.salir:
            if select.select([fd], [], [], 0.02)[0]:
                datos = os.read(fd, 64).decode("utf-8", "replace")
                if not datos:                  # terminal cerrada
                    break
                now = time.monotonic()
                for k in trocear(datos):
                    mando.tecla(k, now)
            now = time.monotonic()
            izq_cm, der_cm = sharps.read_cm()
            obst = min(izq_cm, der_cm) < a.parada_cm
            (vi, vd), txt = mando.ruedas(now, obst)
            robot.set_wheel_speeds(vi, vd)     # se reenvía siempre: el watchdog de Drive no salta
            if robot.fault:
                robot.clear_fault()            # un atasco no deja el robot bloqueado
                txt = "ATASCO (rueda bloqueada): suelta y prueba otra dirección"
            if now - t_pinta > 0.1:
                x, y, th = odo.pose()
                f = (lambda c: "  -- " if math.isinf(c) else f"{c:4.0f}")
                sys.stdout.write(f"\r vel {mando.nivel} | {txt:38s} | x {x / 10:6.1f} y {y / 10:6.1f} cm "
                                 f"θ {math.degrees(th):+6.1f}° | Sharp {f(izq_cm)} {f(der_cm)} cm | "
                                 f"freno {'sí' if mando.freno else 'NO'}  ")
                sys.stdout.flush()
                t_pinta = now
    except KeyboardInterrupt:
        pass
    finally:
        robot.stop()
        robot.brake(0.15)
        time.sleep(0.25)
        robot.close()
        sharps.close()
        termios.tcsetattr(fd, termios.TCSADRAIN, viejo)
        print("\nControl libre terminado: robot parado.")


if __name__ == "__main__":
    main()
