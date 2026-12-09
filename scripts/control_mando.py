#!/usr/bin/env python3
"""CONTROL CON MANDO (lado del robot): recibe por wifi el mando de PS5 que lee el PC y conduce.

En el PC:   python pc/mando_robot.py            (lee el mando y lo envía; ver los controles allí)
Aquí:       python3 ~/WaCLI/scripts/control_mando.py     (o desde el cliente: menú 8)

  - Escucha en UDP (puerto 5005) y sólo obedece al PRIMER ordenador que le envía (lo dice en
    pantalla); para cambiar de ordenador, reinicia este programa.
  - HOMBRE MUERTO: si en 0,3 s no llega nada del mando (wifi, PC, programa cerrado), para.
  - RECTO (stick suelto): mantiene el rumbo con los encoders (el mismo control que las rectas
    de move_straight); al girar o parar, el rumbo de referencia se toma de nuevo.
  - Freno por obstáculo (△ en el mando): hacia delante no pasa de --parada-cm de un Sharp.
  - Devuelve al PC su estado (modo, x, y, θ, Sharp) unas 10 veces por segundo.
OPTIONS en el mando cierra el programa del PC: el robot se para y sigue esperando (se puede
volver a conectar). Este programa se termina con Ctrl+C o SW3 desde el cliente.
"""
import argparse
import json
import math
import os
import signal
import socket
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
from wacli.mando import MAGIA, PUERTO, Entrada, ordenar  # noqa: E402

HOMBRE_MUERTO_S = 0.3


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--puerto", type=int, default=PUERTO)
    ap.add_argument("--parada-cm", type=float, default=12.0, help="freno por obstáculo (cm)")
    ap.add_argument("--suelo", default=None, help="perfil de suelos.json (por defecto el ACTUAL)")
    a = ap.parse_args()
    if a.suelo:
        os.environ["WACLI_SUELO"] = a.suelo

    from wacli.config import default_config
    from wacli.core.drive import Drive
    from wacli.core.motion import HeadingHold
    from wacli.core.odometry import Odometry
    from wacli.hal.pi_sharp import SharpPair

    def terminar(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, terminar)

    cfg = default_config()
    cfg.control.pivot_u_kinetic = 1.0          # como el tesoro: los giros en el sitio se atascan
    cfg.control.pivot_v_min_mm_s = 90.0
    k = cfg.distance_scale                     # mm reales por mm de encoder
    mpc = cfg.mm_per_count

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", a.puerto))
    sock.setblocking(False)
    print(f"Control con mando: escuchando en UDP {a.puerto} (suelo '{cfg.floor}', escala {k:.3f}).")
    print("En el PC: python pc/mando_robot.py   |   Ctrl+C o SW3 para terminar.", flush=True)

    sharps = SharpPair()
    cny_u = [393.0, 380.0]                     # umbrales [izq A2, der A1]: sólo para enseñarlos en el PC
    try:
        with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "cny_umbrales.json"),
                  encoding="utf-8") as fu:
            u = json.load(fu)["umbral"]
        cny_u = [float(u["A2"]), float(u["A1"])]
    except Exception:
        pass
    robot = Drive(cfg).start()
    odo = Odometry(cfg).attach(robot)
    pc = None                                  # (ip, puerto) del ordenador que manda
    seq_ultimo, t_ultimo = -1, -math.inf
    entrada = Entrada()
    recta = None                               # (HeadingHold, cuentas izq, cuentas der) del tramo recto
    t_ant = time.monotonic()
    t_estado = 0.0
    circulo_antes = False
    try:
        while True:
            now = time.monotonic()
            dt, t_ant = now - t_ant, now
            # ---------------------------------------------------- mensajes del PC
            while True:
                try:
                    datos, origen = sock.recvfrom(1024)
                except BlockingIOError:
                    break
                try:
                    m = json.loads(datos.decode("utf-8"))
                except ValueError:
                    continue
                if m.get("magia") != MAGIA:
                    continue
                if pc is None:
                    pc = origen
                    print(f"\nMando conectado desde {origen[0]} (sólo obedezco a ese ordenador).", flush=True)
                if origen[0] != pc[0]:
                    continue
                if origen != pc:               # mismo PC, programa reiniciado (otro puerto)
                    pc, seq_ultimo = origen, -1
                if m.get("seq", 0) <= seq_ultimo:
                    continue                   # llegó tarde y desordenado: se ignora
                seq_ultimo, t_ultimo = m["seq"], now
                entrada = Entrada.de_dict(m)
            sin_mando = now - t_ultimo > HOMBRE_MUERTO_S
            if sin_mando:
                entrada = Entrada(nivel=entrada.nivel, freno=entrada.freno)
            orden = ordenar(entrada)
            izq_cm, der_cm = sharps.read_cm()
            texto = "SIN MANDO: parado" if sin_mando and pc else ("esperando el mando" if pc is None else orden.texto)

            # ---------------------------------------------------- de la orden a las ruedas
            vi, vd = orden.izq / k, orden.der / k          # a mm/s de encoder
            if entrada.freno and orden.modo in ("recto", "curva") and vi + vd > 0 \
                    and min(izq_cm, der_cm) < a.parada_cm:
                vi = vd = 0.0
                texto = f"OBSTÁCULO a {min(izq_cm, der_cm):.0f} cm: sólo atrás o □"
            if orden.modo == "recto" and vi != 0:
                c = (robot.encoders[0].count, robot.encoders[1].count)
                if recta is None or (recta[3] > 0) != (vi > 0):   # tramo nuevo (o cambio de sentido)
                    recta = (HeadingHold(), c[0], c[1], vi)
                hh = recta[0]
                corr = hh.correction((c[0] - recta[1]) * mpc, (c[1] - recta[2]) * mpc, dt)
                vi, vd = vi + corr, vd - corr
            else:
                recta = None
            if orden.modo == "PARADA" and not circulo_antes:
                robot.brake(0.2)
            elif orden.modo != "PARADA":
                robot.set_wheel_speeds(vi, vd)              # se reenvía siempre (watchdog de Drive)
            circulo_antes = orden.modo == "PARADA"
            if robot.fault:
                robot.clear_fault()
                texto = "ATASCO (rueda bloqueada): suelta y prueba otra cosa"

            # ---------------------------------------------------- estado (pantalla y PC)
            if now - t_estado > 0.1:
                t_estado = now
                x, y, th = odo.pose()
                f = (lambda v: None if math.isinf(v) else round(v, 1))
                estado = {"magia": MAGIA, "texto": texto, "x": round(x / 10, 1), "y": round(y / 10, 1),
                          "th": round(math.degrees(th), 1), "izq": f(izq_cm), "der": f(der_cm),
                          "nivel": entrada.nivel, "freno": entrada.freno}
                try:                           # CNY70: sólo información para el PC (no intervienen al conducir)
                    estado["cny"] = [sharps._adc(2), sharps._adc(1)]     # [izq A2, der A1]
                    estado["cny_u"] = cny_u
                except Exception:
                    pass
                if pc:
                    try:
                        sock.sendto(json.dumps(estado).encode("utf-8"), pc)
                    except OSError:
                        pass
                sys.stdout.write(f"\r {texto:42s} | x {estado['x']:6.1f} y {estado['y']:6.1f} cm "
                                 f"θ {estado['th']:+6.1f}° | nivel {entrada.nivel}  ")
                sys.stdout.flush()
            time.sleep(0.02)
    except KeyboardInterrupt:
        pass
    finally:
        robot.stop()
        robot.brake(0.15)
        time.sleep(0.25)
        robot.close()
        sharps.close()
        sock.close()
        print("\nControl con mando terminado: robot parado.")


if __name__ == "__main__":
    main()
