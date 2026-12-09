#!/usr/bin/env python3
"""Competición 2: "En busca del tesoro" (odometría + 2 Sharp).

    Casa de salida -> Tesoro (parar >= 2 s con L1) -> Casa de la diagonal opuesta (parar, L2 fijo)

DOS MODOS (todas las coordenadas en cm y los ángulos en grados, θ = 0 hacia +X, + antihorario):

  normativa  Arena de 300 x 300 cm y casas de la normativa. Sólo hay que decir la casa de
             salida (1-4, = nº de equipo), el suelo (perfil de suelos.json) y el tesoro.
             La casa destino es la de la diagonal opuesta.
      python3 ~/WaCLI/scripts/tesoro.py normativa CASA SUELO X_TESORO Y_TESORO
      python3 ~/WaCLI/scripts/tesoro.py normativa 1 suelo_clase 150 165

  libre      Todo parametrizable: tamaño de la arena, pose de salida, tesoro y pose final.
      python3 ~/WaCLI/scripts/tesoro.py libre --arena 200,150 --salida 20,20,0 \
              --tesoro 120,90 --destino 180,130,90 [--suelo casa]
             --destino X,Y,θ deja el centro del robot en (X, Y) mirando hacia θ; con sólo
             X,Y se para mirando hacia donde llegue (como en la normativa).

Opciones comunes (ver `tesoro.py normativa --help`), p. ej.:
      --via 120,60 --via-casa 200,240     puntos de paso
      --arranque mano                      esperar la mano delante de un Sharp

Arranque (--arranque): "ya" (por defecto) -> arranca al momento. "mano" -> pon la mano delante
de un Sharp (se enciende L1), retírala y arranca. "boton" -> pulsador en --pin-boton.

VERSIÓN base-1152: reconstrucción de la que mejor funcionó en el robot (run del 2026-12-08 a
las 11:52: llegó al tesoro con precisión), antes del mapa de obstáculos, la regla de "muy
cerca" y el atasco tratado como obstáculo. Se conservan los cambios pedidos aparte: arranque
directo, sin límite de tiempo, L3 en B18 y entrada en recta a la casa con orientación final.

ESTRATEGIA:
1. Pose global desde el principio: la odometría lee los encoders en cada ciclo (50 Hz), durante
   TODOS los movimientos. Pose inicial = la de la casa (se restablece al arrancar).
2. Cada tramo = apuntar a la meta + avanzar corrigiendo el rumbo con la pose. GIROS (paso
   "giros-arco", sobre base-1152): si el error de rumbo es menor de --arco-max grados NO pivota
   parado: gira en curva mientras avanza (girar sobre sí mismo desde parado necesita casi el
   100 % de PWM, se clava, da tirones y patina; 2026-12-08 15:20: el giro de salida de +37°
   tardó 10 s con 7 intentos). Si es mayor, pivota con tolerancia --tol-giro y como mucho
   --intentos-giro intentos (lo que falte lo corrige la marcha). En marcha, si el error pasa de
   --realinear grados, para y vuelve a girar. Al llegar comprueba el error y, si pasa de
   --tol-mm, corrige (hasta 3 veces).
3. Obstáculos (los dos Sharp): frena desde --frenado-cm y para a --parada-cm si un mismo sensor
   lo confirma 3 lecturas seguidas. Lo que está más allá de la meta se ignora. Parado:
     a) ESPERA hasta --espera s por si es un robot rival que pasa.
     b) Si sigue ahí lo rodea en "caja": retrocede, gira 90° hacia el lado libre (el Sharp que
        lo ve más lejos o hacia el centro de la arena; nunca hacia fuera), avanza --lateral-mm,
        gira --giro-salida-caja grados de vuelta (45: sale en diagonal; 90 = caja clásica),
        avanza lo justo para dejar el obstáculo atrás y vuelve hacia la meta.
        CAJA MEDIDA (prueba del 2026-12-08 21:05: rozaba y empujaba obstáculos): retrocede
        --retroceso-mm, barre ±--escaneo-caja grados y mide el obstáculo (medir_obstaculo):
        lateral = borde del obstáculo por ese lado + --medio-ancho-mm + --margen-lateral-mm (y
        más si no se vio el borde); elige el lado que pide menos y cabe en la arena. Avance para
        pasar = cara del obstáculo + --fondo-obstaculo-mm + trasera del robot + margen (antes
        avanzaba 35 cm y el obstáculo seguía al lado). Cada giro se comprueba: si se queda a más
        de 15°, retrocede y lo completa; si no lo consigue, NO avanza en la dirección errónea.
        MENOS GIRO = MENOS ERROR: cada grado girado sobre sí mismo añade error de odometría
        (ronda del 2026-12-08 20:21: más de 3.000° girados y la posición perdida).
     c) PLAN B, BUSCAR HUECO: si --cajas-antes-hueco intentos seguidos no salen bien (cajas que
        acaban bloqueadas o se vuelven a encontrar el obstáculo, o atascos) sin acercarse 25 cm
        a la meta, pasa a modo HUECO hasta que se acerque esos 25 cm: en cada obstáculo o
        atasco retrocede, BARRE girando ±--barrido grados (primero hacia el lado de la
        meta) leyendo los Sharp, elige el hueco libre (> --libre-cm, de al menos --ancho-hueco
        grados) más cercano a la dirección de la meta, gira hacia él (normalmente poco) y
        avanza --paso-hueco-mm. Si no hay hueco, va hacia lo más despejado. Si el último
        barrido se hizo a menos de --reusar-barrido-mm, NO vuelve a barrer: reutiliza esas
        lecturas descartando las direcciones que ya probó.
4. Atasco: retrocede 5 cm y vuelve a intentarlo. ROCES (paso "roces"): en cada avance se
   compara lo que se manda a cada rueda con lo que hace (ContactDetector): si una rueda no
   avanza o el robot gira al revés de lo mandado durante 0,4 s, algo lo toca por donde los
   Sharp no ven: para, retrocede 5 cm y cuenta como intento fallido (antes empujaba el
   obstáculo ~3 s hasta saltar el ATASCO). Un obstáculo sólo se da por apartado si deja de
   verse --libre-s s seguidos.
5. Sin límite de tiempo por defecto: insiste en el tesoro hasta alcanzarlo y luego en la casa
   (--t-tesoro-max / --t-max para ponerlo; en la competición la manga dura 90 s).
6. --via / --via-casa: puntos de paso opcionales (cm) para rodear obstáculos que se ven antes.
7. Orientación final (sólo modo libre, --destino X,Y,θ): punto de entrada a --entrada-mm en
   espacio libre, giro allí y entrada en recta; si no hay sitio para girar, llega sin orientarse.

El punto que se lleva a cada meta es el CENTRO del robot (--centro-mm por delante del eje),
que es lo que mide el juez. Al salir, el centro del robot debe estar en el centro de la casa.

LEDs: L1 = B19 (tesoro), L2 = B25 (fin), L3 = B18 (sólo celebración).
Registro: ~/WaCLI/logs/tesoro_FECHA.csv (pose, Sharp, velocidades y eventos).
Ctrl+C para en seco.
"""
import argparse
import csv
import math
import os
import signal
import sys
import time
from types import SimpleNamespace

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
from wacli.config import cargar_suelos, default_config  # noqa: E402
from wacli.core.motion import TURN_SPEED, StraightController, move_straight, turn, turn_safe, wait_stopped  # noqa: E402
from wacli.core.navigation import (ARENA_MM, CENTER_X_MM, GIRO_RADIO_MM, ContactDetector, GoToController,  # noqa: E402
                                   ObstacleFilter, axle_from_reference, elegir_hueco,
                                   heading_to, medir_obstaculo, mision)
from wacli.core.odometry import Odometry, wrap  # noqa: E402

RAIZ = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
LENS_MM = 161.5          # eje -> lente de los Sharp
VERSION = "roces"


def version():
    """Versión del código y, si existe, la que escribió scripts/desplegar.sh al copiarlo."""
    ruta = os.path.join(RAIZ, "VERSION")
    desplegada = open(ruta, encoding="utf-8").read().strip() if os.path.exists(ruta) else "sin desplegar"
    return f"{VERSION} ({desplegada})"
SATURADO = 900          # ADC >= esto = lectura falsa (el derecho satura en marcha); el Sharp a 4 cm da ~730


def _numeros(txt, n, que):
    try:
        v = [float(t) for t in txt.split(",")]
    except ValueError:
        v = []
    if len(v) not in n:
        raise argparse.ArgumentTypeError(f"'{txt}' no es {que}")
    return v


def punto(txt):
    """'X,Y' en cm -> (x_mm, y_mm)."""
    x, y = _numeros(txt, (2,), "X,Y (cm)")
    return x * 10, y * 10


def pose(txt):
    """'X,Y,θ' (cm, grados) -> (x_mm, y_mm, θ_rad)."""
    x, y, t = _numeros(txt, (3,), "X,Y,θ (cm, grados)")
    return x * 10, y * 10, math.radians(t)


def pose_opcional(txt):
    """'X,Y' o 'X,Y,θ' -> (x_mm, y_mm, θ_rad o None)."""
    v = _numeros(txt, (2, 3), "X,Y o X,Y,θ (cm, grados)")
    return v[0] * 10, v[1] * 10, math.radians(v[2]) if len(v) == 3 else None


def dimensiones(txt):
    w, h = _numeros(txt, (2,), "ANCHO,ALTO (cm)")
    if w <= 0 or h <= 0:
        raise argparse.ArgumentTypeError("la arena debe tener ancho y alto positivos")
    return w * 10, h * 10


def opciones_comunes():
    ap = argparse.ArgumentParser(add_help=False)
    g = ap.add_argument_group("recorrido")
    g.add_argument("--via", type=punto, action="append", default=[], help="X,Y (cm) de paso hacia el tesoro")
    g.add_argument("--via-casa", dest="via_casa", type=punto, action="append", default=[],
                   help="X,Y (cm) de paso hacia la casa destino")
    g = ap.add_argument_group("arranque")
    g.add_argument("--arranque", choices=("mano", "boton", "ya"), default="ya")
    g.add_argument("--pin-boton", dest="pin_boton", type=int, default=None,
                   help="BCM del pulsador (practica2/boton.py usaba 15: compruébalo)")
    g.add_argument("--cuenta-atras", dest="cuenta_atras", type=float, default=0.0,
                   help="s de cuenta atrás con los LEDs tras la señal (0 = arranca al retirar la mano)")
    g = ap.add_argument_group("movimiento")
    g.add_argument("--vel", type=float, default=200.0, help="mm/s REALES en recta")
    g.add_argument("--escala-distancia", dest="escala_distancia", type=float, default=None,
                   help="mm reales por mm de encoder (por defecto el de config/suelos.json: 1,500)")
    g.add_argument("--vel-giro", dest="vel_giro", type=float, default=TURN_SPEED, help="°/s al girar")
    g.add_argument("--centro-mm", dest="centro_mm", type=float, default=CENTER_X_MM,
                   help="punto que se lleva a la meta: mm por delante del eje (centro del robot)")
    g.add_argument("--tol-mm", dest="tol_mm", type=float, default=40.0,
                   help="error de llegada (odometría) por encima del cual corrige")
    g.add_argument("--realinear", type=float, default=60.0, help="° de error de rumbo en marcha para parar y girar")
    g.add_argument("--arco-max", dest="arco_max", type=float, default=45.0,
                   help="° de error por debajo de los cuales gira en curva avanzando, sin pivotar parado")
    g.add_argument("--tol-giro", dest="tol_giro", type=float, default=4.0,
                   help="° de tolerancia de los giros sobre sí mismo")
    g.add_argument("--intentos-giro", dest="intentos_giro", type=int, default=2,
                   help="intentos de corrección de cada giro sobre sí mismo")
    g.add_argument("--pwm-giro", dest="pwm_giro", type=float, default=1.0,
                   help="PWM base de las ruedas al girar sobre sí mismo (config: 0,80; se atascaba). "
                        "La vía de los giros de 'casa' está calibrada con 1,0")
    g.add_argument("--vel-min-giro", dest="vel_min_giro", type=float, default=90.0,
                   help="mm/s mínimos de cada rueda al girar sobre sí mismo (config: 50; se paraba al final)")
    g = ap.add_argument_group("obstáculos")
    g.add_argument("--parada-cm", dest="parada_cm", type=float, default=14.0)
    g.add_argument("--frenado-cm", dest="frenado_cm", type=float, default=35.0)
    g.add_argument("--espera", type=float, default=2.0, help="s esperando a que un obstáculo se aparte")
    g.add_argument("--libre-s", dest="libre_s", type=float, default=1.0,
                   help="s seguidos sin ver el obstáculo para darlo por apartado (era 0,5: un obstáculo fijo "
                        "visto por el borde del haz 'desaparecía' y el robot lo empujaba)")
    g.add_argument("--retroceso-mm", dest="retroceso_mm", type=float, default=120.0,
                   help="cuánto retrocede ante un obstáculo antes de medirlo y rodearlo")
    g.add_argument("--escaneo-caja", dest="escaneo_caja", type=float, default=35.0,
                   help="° que barre a cada lado para MEDIR el obstáculo antes de rodearlo (0 = no mide)")
    g.add_argument("--medio-ancho-mm", dest="medio_ancho_mm", type=float, default=90.0,
                   help="medio ancho del robot CON cables (las ruedas llegan a ±75 mm)")
    g.add_argument("--margen-lateral-mm", dest="margen_lateral_mm", type=float, default=50.0,
                   help="holgura entre el lateral del robot y el borde del obstáculo al rodearlo")
    g.add_argument("--fondo-obstaculo-mm", dest="fondo_obstaculo_mm", type=float, default=200.0,
                   help="fondo que se supone al obstáculo (sólo se ve su cara) para dejarlo atrás")
    g.add_argument("--lateral-mm", dest="lateral_mm", type=float, default=300.0,
                   help="desplazamiento lateral si no se ha podido medir el obstáculo")
    g.add_argument("--pasar-mm", dest="pasar_mm", type=float, default=350.0,
                   help="(sin uso: el avance para dejar atrás el obstáculo se calcula)")
    g.add_argument("--max-esquivas", dest="max_esquivas", type=int, default=6, help="por intento")
    g.add_argument("--cajas-antes-hueco", dest="cajas_antes_hueco", type=int, default=2,
                   help="cajas seguidas sin éxito tras las que busca un hueco barriendo con los Sharp")
    g.add_argument("--barrido", type=float, default=60.0, help="° que barre a cada lado buscando hueco")
    g.add_argument("--reusar-barrido-mm", dest="reusar_barrido_mm", type=float, default=200.0,
                   help="si el último barrido se hizo a menos de esto, lo reutiliza en vez de volver a barrer")
    g.add_argument("--giro-salida-caja", dest="giro_salida_caja", type=float, default=90.0,
                   help="° del segundo giro de la caja (90 = paralelo al obstáculo; 45 = diagonal, "
                        "gira menos pero puede meter la esquina contra el obstáculo)")
    g.add_argument("--libre-cm", dest="libre_cm", type=float, default=35.0,
                   help="distancia a partir de la cual una dirección cuenta como libre al buscar hueco")
    g.add_argument("--ancho-hueco", dest="ancho_hueco", type=float, default=35.0,
                   help="° de la franja que ocupa el robot (15 cm + margen ~ 33° a 35 cm) al buscar hueco")
    g.add_argument("--paso-hueco-mm", dest="paso_hueco_mm", type=float, default=300.0,
                   help="mm que avanza por el hueco antes de volver a apuntar a la meta")
    g.add_argument("--margen-mm", dest="margen_mm", type=float, default=200.0,
                   help="distancia mínima del centro del robot al borde de la arena al esquivar")
    g = ap.add_argument_group("tiempos y señales")
    g.add_argument("--entrada-mm", dest="entrada_mm", type=float, default=250.0,
                   help="distancia del punto de entrada a la casa destino (giro final en espacio libre)")
    g.add_argument("--fijo-tesoro", dest="fijo_tesoro", type=float, default=4.0,
                   help="s parado en el tesoro con L1 fijo (>= 2; después, ~2 s de celebración)")
    # Sin límite por defecto. En la competición la manga dura 90 s: usar --t-max 85.
    g.add_argument("--t-tesoro-max", dest="t_tesoro_max", type=float, default=math.inf,
                   help="s máximos para llegar al tesoro (por defecto sin límite)")
    g.add_argument("--t-max", dest="t_max", type=float, default=math.inf,
                   help="s máximos de toda la prueba: al llegar, para y enciende L2 (por defecto sin límite)")
    g.add_argument("--l2-segundos", dest="l2_segundos", type=float, default=0.0,
                   help="s con L2 encendido al terminar (0 = hasta Ctrl+C)")
    return ap


def argumentos(argv=None):
    """Devuelve (args, plan). plan: arena (ancho, alto) mm, salida (x, y, θ) del CENTRO del robot,
    tesoro (x, y), destino (x, y), destino_th (rad o None), suelo."""
    suelos = sorted(cargar_suelos().get("suelos", {}))
    comun = opciones_comunes()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="modo", required=True, metavar="{normativa,libre}")
    n = sub.add_parser("normativa", parents=[comun], help="arena y casas de la normativa",
                       description="Arena de 300 x 300 cm y casas de la normativa; destino = diagonal opuesta.")
    n.add_argument("casa", type=int, choices=(1, 2, 3, 4), help="casa de salida (= nº de equipo)")
    n.add_argument("suelo", choices=suelos, help="perfil de suelos.json")
    n.add_argument("x_tesoro", type=float, help="cm")
    n.add_argument("y_tesoro", type=float, help="cm")
    lb = sub.add_parser("libre", parents=[comun], help="todo parametrizable",
                        description="Arena, salida, tesoro y destino a medida (cm y grados).")
    lb.add_argument("--arena", type=dimensiones, default=(ARENA_MM, ARENA_MM), help="ANCHO,ALTO (cm), 300,300")
    lb.add_argument("--salida", type=pose, required=True, help="X,Y,θ: centro del robot en la casa y orientación")
    lb.add_argument("--tesoro", type=punto, required=True, help="X,Y")
    lb.add_argument("--destino", type=pose_opcional, required=True,
                    help="X,Y[,θ]: centro del robot en la casa objetivo y, opcional, orientación final")
    lb.add_argument("--suelo", choices=suelos, default=None, help="perfil de suelos.json (por defecto el ACTUAL)")
    a = ap.parse_args(argv)
    p = ap if a.modo is None else sub.choices[a.modo]
    if a.fijo_tesoro < 2.0:
        p.error("--fijo-tesoro debe ser >= 2 s (normativa)")
    if a.arranque == "boton" and a.pin_boton is None:
        p.error("--arranque boton necesita --pin-boton")

    if a.modo == "normativa":
        salida, destino = mision(a.casa)
        plan = SimpleNamespace(arena=(ARENA_MM, ARENA_MM), salida=salida, tesoro=(a.x_tesoro * 10, a.y_tesoro * 10),
                               destino=destino, destino_th=None, suelo=a.suelo,
                               nombre=f"normativa, casa {a.casa}")
    else:
        plan = SimpleNamespace(arena=a.arena, salida=a.salida, tesoro=a.tesoro, destino=a.destino[:2],
                               destino_th=a.destino[2], suelo=a.suelo, nombre="libre")
    w, h = plan.arena
    for nombre, q in ([("salida", plan.salida), ("tesoro", plan.tesoro), ("destino", plan.destino)]
                      + [(f"--via {q[0] / 10:g},{q[1] / 10:g}", q) for q in a.via]
                      + [(f"--via-casa {q[0] / 10:g},{q[1] / 10:g}", q) for q in a.via_casa]):
        if not (0 <= q[0] <= w and 0 <= q[1] <= h):
            p.error(f"{nombre} ({q[0] / 10:g}, {q[1] / 10:g}) cm está fuera de la arena ({w / 10:g} x {h / 10:g} cm)")
    return a, plan


class Registro:
    COLS = ["t_s", "fase", "x_mm", "y_mm", "th_deg", "cx_mm", "cy_mm", "sharp_izq_cm", "sharp_der_cm",
            "v_izq", "v_der", "evento"]

    def __init__(self, ruta):
        self.f = open(ruta, "w", newline="", encoding="utf-8")
        self.w = csv.writer(self.f)
        self.w.writerow(self.COLS)
        self.n = 0

    def fila(self, t, fase, pose, centro, sharps=(math.inf, math.inf), v=(0.0, 0.0), evento=""):
        x, y, th = pose
        self.w.writerow([f"{t:.3f}", fase, f"{x:.1f}", f"{y:.1f}", f"{math.degrees(th):.1f}",
                         f"{centro[0]:.1f}", f"{centro[1]:.1f}", f"{sharps[0]:.1f}", f"{sharps[1]:.1f}",
                         f"{v[0]:.0f}", f"{v[1]:.0f}", evento])
        self.n += 1
        if self.n % 50 == 0:
            self.f.flush()

    def close(self):
        self.f.close()


class Tesoro:
    def __init__(self, a, plan, robot, odo, sharps, leds, reg):
        self.a, self.plan, self.robot, self.odo, self.sharps, self.leds, self.reg = a, plan, robot, odo, sharps, leds, reg
        self.arena = plan.arena
        self.escala = odo.scale                     # mm reales por mm de encoder
        self.pose0 = odo.pose()                     # pose de salida (se restablece al arrancar)
        self.cfg = robot.cfg
        # close_cm=0: sin la regla de "muy cerca" (2 lecturas < 10 cm), como a las 11:52
        self.filt = ObstacleFilter(close_cm=0.0)
        self.t0 = time.monotonic()
        self.fase = "espera"
        self.lado_fallido = None
        self.cajas = {"meta": None, "fallidas": 0, "dist": None}   # cajas sin éxito hacia la meta actual
        self.ultimo_barrido = None                  # {"pos", "muestras", "probados"} del último barrido
        self.roce = ContactDetector(self.cfg.track_mm)   # roces que los Sharp no ven (laterales)

    # ------------------------------------------------------------------ utilidades
    def t(self):
        return time.monotonic() - self.t0

    def centro(self):
        return self.odo.point(self.a.centro_mm)

    def evento(self, txt):
        x, y = self.centro()
        print(f"[{self.t():5.1f} s] {self.fase:10s} centro ({x / 10:5.1f}, {y / 10:5.1f}) cm "
              f"θ {math.degrees(self.odo.pose()[2]):+6.1f}° | {txt}", flush=True)
        self.reg.fila(self.t(), self.fase, self.odo.pose(), self.centro(), self.filt.per_sensor(), evento=txt)

    def leer_sharps(self):
        """(izq_cm, der_cm) filtrados; también alimenta el filtro de obstáculos."""
        from wacli.hal.pi_sharp import adc_to_cm
        raw = tuple(0 if v >= SATURADO else v for v in self.sharps.read_raw())   # saturado = caída
        adc = self.sharps.filter(raw)
        cms = tuple(adc_to_cm(v, tb) for v, tb in zip(adc, self.sharps.tables))
        self.filt.feed(*cms)
        return cms

    def parar(self):
        self.robot.brake(0.15)
        time.sleep(0.25)
        wait_stopped(self.robot)

    def enc(self, mm_reales):
        """mm reales -> mm de encoder (lo que entienden move_straight y StraightController)."""
        return mm_reales / self.escala

    def comprobar_roce(self, now):
        """True si el detector ve un roce en este ciclo (y lo anota en el registro)."""
        st = self.robot.status()
        motivo = self.roce.update(now, st["izq"]["v_ref"], st["der"]["v_ref"], st["izq"]["v"], st["der"]["v"])
        if motivo:
            self.evento(f"roce: {motivo}")
            return True
        return False

    def retroceder_roce(self):
        move_straight(self.robot, -self.enc(50), 100)
        wait_stopped(self.robot)
        self.robot.clear_fault()

    def limpiar_fallo(self):
        if self.robot.fault:
            self.evento(f"fallo {self.robot.fault}: retrocedo 50 mm")
            self.robot.clear_fault()
            move_straight(self.robot, -self.enc(50), 100)
            wait_stopped(self.robot)
            self.robot.clear_fault()

    def girar(self, grados):
        if abs(grados) < max(3.0, self.a.tol_giro):
            return True
        t0 = time.monotonic()
        g = turn_safe(self.robot, grados, self.a.vel_giro, max_recoveries=1,
                      tol_deg=self.a.tol_giro, max_tries=self.a.intentos_giro)
        wait_stopped(self.robot)
        if self.robot.fault:
            self.robot.clear_fault()
        if g["recuperaciones"] or not g["result"].startswith("OK"):
            # sólo registro (para diagnosticar giros que se atascan); no cambia el comportamiento
            self.evento(f"giro {grados:+.0f}° costoso: {g['result']}, {g['angle_deg']:+.1f}° hechos, "
                        f"{g['tries']} intentos, {g['recuperaciones']} recuperaciones, {time.monotonic() - t0:.1f} s")
        return g["result"].startswith("OK")

    def max_avance_dentro(self, dist_mm):
        """Recorta un avance para que el centro del robot no salga del margen de la arena."""
        x, y = self.centro()
        th = self.odo.pose()[2]
        m = self.a.margen_mm
        lim = dist_mm
        for p, c, size in ((x, math.cos(th), self.arena[0]), (y, math.sin(th), self.arena[1])):
            if c > 1e-6:
                lim = min(lim, (size - m - p) / c)
            elif c < -1e-6:
                lim = min(lim, (m - p) / c)
        return max(lim, 0.0)

    # ------------------------------------------------------------------ bucles de movimiento
    def recta_vigilada(self, dist_mm, deadline):
        """Avanza recto `dist_mm` REALES (corrigiendo el rumbo) parando si hay obstáculo delante."""
        if dist_mm < 20:
            return "OK"
        ctrl = StraightController(self.enc(dist_mm), self.enc(min(self.a.vel, 150.0)),
                                  v_min=self.cfg.control.v_min_mm_s)
        mpc = self.cfg.mm_per_count
        e = self.robot.encoders
        c0 = (e[0].count, e[1].count)
        self.filt.reset()
        self.sharps.reset()
        per = 1.0 / self.cfg.control.rate_hz
        t_prev = time.monotonic()
        self.roce.reset(t_prev)
        res = "OK"
        while True:
            now = time.monotonic()
            dt, t_prev = now - t_prev, now
            sL, sR = (e[0].count - c0[0]) * mpc, (e[1].count - c0[1]) * mpc
            cms = self.leer_sharps()
            conf, _ = self.filt.confirmed(self.a.parada_cm)
            vL, vR, done = ctrl.update(sL, sR, dt)
            if done:
                break
            if not math.isinf(conf):
                res = "OBSTACULO"
                break
            if self.robot.fault:
                res = "FALLO"
                break
            if self.comprobar_roce(now):
                res = "ROCE"
                break
            if time.monotonic() - self.t0 > deadline:
                res = "TIEMPO"
                break
            self.robot.set_wheel_speeds(vL, vR)
            self.reg.fila(self.t(), self.fase, self.odo.pose(), self.centro(), cms, (vL, vR))
            time.sleep(per)
        self.parar()
        if res == "ROCE":
            self.retroceder_roce()
            res = "FALLO"
        return res

    def ir_recto_a(self, goal, deadline, offset):
        ctrl = GoToController(goal, offset, v_max=self.a.vel, v_min=self.cfg.control.v_min_mm_s,
                              realign_deg=self.a.realinear, stop_cm=self.a.parada_cm, slow_cm=self.a.frenado_cm,
                              scale=self.escala)
        self.filt.reset()
        self.sharps.reset()
        per = 1.0 / self.cfg.control.rate_hz
        t_prev = time.monotonic()
        self.roce.reset(t_prev)
        while True:
            now = time.monotonic()
            dt, t_prev = now - t_prev, now
            cms = self.leer_sharps()
            conf, _ = self.filt.confirmed(self.a.parada_cm)
            vL, vR, estado = ctrl.update(self.odo.pose(), dt, self.filt.nearest(), conf, self.cfg.track_mm)
            if estado:
                break
            if self.robot.fault:
                estado = "FALLO"
                break
            if self.comprobar_roce(now):
                estado = "ROCE"
                break
            if time.monotonic() - self.t0 > deadline:
                estado = "TIEMPO"
                break
            self.robot.set_wheel_speeds(vL, vR)
            self.reg.fila(self.t(), self.fase, self.odo.pose(), self.centro(), cms, (vL, vR))
            time.sleep(per)
        self.parar()
        if estado == "ROCE":
            self.retroceder_roce()
            estado = "FALLO"            # en ir_a: intento fallido (cuenta para el plan B)
        return estado

    # ------------------------------------------------------------------ obstáculos
    def obstaculo(self, deadline):
        """Parado ante un obstáculo: espera a que se aparte; si no, lo rodea en caja. Devuelve
        "LIBRE", "ESQUIVADO", "BLOQUEADO" (no pudo rodearlo) o "TIEMPO"."""
        izq, der = self.filt.per_sensor()
        self.evento(f"obstáculo (izq {izq:.1f} cm, der {der:.1f} cm): espero {self.a.espera:.1f} s")
        self.filt.reset()
        self.sharps.reset()
        t_fin = time.monotonic() + self.a.espera
        libre_desde = None
        while time.monotonic() < t_fin:
            self.robot.stop()
            self.leer_sharps()
            conf, _ = self.filt.confirmed(self.a.parada_cm + 5.0)
            if math.isinf(conf):
                libre_desde = libre_desde or time.monotonic()
                if time.monotonic() - libre_desde >= self.a.libre_s:
                    self.evento("se ha apartado: sigo")
                    return "LIBRE"
            else:
                libre_desde = None
                izq, der = self.filt.per_sensor()
            time.sleep(0.02)
        a = self.a
        cerca_cm = min(izq, der)
        move_straight(self.robot, -self.enc(a.retroceso_mm), 100)
        wait_stopped(self.robot)
        self.limpiar_fallo()
        x0, y0, ref = self.odo.pose()
        m = self.medir(ref) if a.escaneo_caja > 0 else None
        trasera, margen = 40.0, a.margen_lateral_mm
        if m:
            def lateral_para(lado):
                lat = m["lat_izq"] if lado > 0 else m["lat_der"]
                visto = m["borde_izq"] if lado > 0 else m["borde_der"]
                return max(lat, 0.0) + a.medio_ancho_mm + margen + (0.0 if visto else 150.0), visto
            cara = m["cara"]
        else:
            cara = LENS_MM + (cerca_cm * 10.0 if not math.isinf(cerca_cm) else 140.0) + a.retroceso_mm

            def lateral_para(lado):
                return a.lateral_mm, False
        pasar = cara + a.fondo_obstaculo_mm + trasera + margen
        # Lado: el que pide menos desplazamiento y cabe en la arena (el que falló antes, el último)
        opciones = []
        for lado in (1, -1):
            lat, visto = lateral_para(lado)
            cabe = self.avance_dentro(x0, y0, ref + lado * math.pi / 2, lat) >= lat - 20.0
            opciones.append((not cabe, lado == self.lado_fallido, lat, lado, visto))
        opciones.sort()
        if opciones[0][0]:
            self.evento("no cabe por ningún lado sin salirse de la arena")
            self.lado_fallido = None
            return "BLOQUEADO"
        _, _, lateral, lado, visto = opciones[0]
        nombre = "izquierda" if lado > 0 else "derecha"
        medida = (f"obstáculo medido: llega a {m['lat_izq'] / 10:.0f} cm a la izq. y {m['lat_der'] / 10:.0f} cm "
                  f"a la dcha., cara a {m['cara'] / 10:.0f} cm" if m else "sin medir")
        self.evento(f"sigue ahí ({medida}): lo rodeo por la {nombre}, apartándome {lateral / 10:.0f} cm"
                    f"{'' if visto else ' (borde no visto: con margen extra)'} y avanzando {pasar / 10:.0f} cm")
        if not self.girar_a(ref + lado * math.pi / 2):
            self.lado_fallido = lado
            return "BLOQUEADO"
        r = self.recta_vigilada(lateral, deadline)
        if r == "TIEMPO":
            return r
        if r != "OK":
            self.evento(f"lateral por la {nombre}: {r}. Probaré el otro lado")
            self.lado_fallido = lado
            self.limpiar_fallo()
            return "BLOQUEADO"
        salida = math.radians(a.giro_salida_caja)
        if not self.girar_a(ref + lado * (math.pi / 2 - salida)):
            self.lado_fallido = lado
            return "BLOQUEADO"
        r = self.recta_vigilada(self.max_avance_dentro(pasar / max(math.sin(salida), 0.5)), deadline)
        self.limpiar_fallo()
        self.lado_fallido = None
        if r == "TIEMPO":
            return r
        self.evento(f"rodeado ({r})")
        return "ESQUIVADO" if r == "OK" else "PARCIAL"     # PARCIAL: se lo ha vuelto a encontrar

    def medir(self, ref):
        """Barre ±--escaneo-caja grados alrededor de `ref` (parado, sobre el eje) y mide el
        obstáculo. None si no se ha podido barrir lo suficiente (21:22, 183 s: el giro se clavó,
        barrió 2° y "midió" un obstáculo de 1 cm por lado): la caja usa entonces sus valores
        por defecto en vez de medidas inventadas."""
        muestras, ok = self.barrer(ref, self.a.escaneo_caja, "medir")
        if not ok:
            self.evento("no he podido barrer lo suficiente para medir el obstáculo: uso la caja por defecto")
            return None
        x, y, _ = self.odo.pose()
        return medir_obstaculo(muestras, (x, y), ref, libre_cm=40.0)

    def barrer(self, centro, semi_deg, fase, minimo=0.7):
        """Gira hasta centro - semi_deg y barre hasta centro + semi_deg leyendo los Sharp en cada
        ciclo. Comprueba lo barrido DE VERDAD (los giros se clavan): si cubre menos de `minimo`
        de los 2·semi_deg, completa una vez la parte que falte. Devuelve (muestras, ok)."""
        a = self.a
        muestras = []
        fase0, self.fase = self.fase, fase

        def tick(*_):
            cms = self.leer_sharps()
            muestras.append((self.odo.pose()[2], min(cms)))
            self.reg.fila(self.t(), self.fase, self.odo.pose(), self.centro(), cms)

        def girar_hasta(rumbo):
            falta = math.degrees(wrap(rumbo - self.odo.pose()[2]))
            if abs(falta) >= 3.0:
                turn(self.robot, falta, a.vel_giro, on_tick=tick, max_tries=1, tol_deg=a.tol_giro)
                wait_stopped(self.robot)
                self.robot.clear_fault()

        def cubierto():
            rel = [math.degrees(wrap(h - centro)) for h, _ in muestras]
            dentro = [r for r in rel if -semi_deg <= r <= semi_deg]
            if not dentro:
                return 0.0, 0.0, 0.0
            lo, hi = min(dentro), max(dentro)
            return hi - lo, lo, hi

        self.filt.reset()
        self.sharps.reset()
        semi = math.radians(semi_deg)
        girar_hasta(centro - semi)
        girar_hasta(centro + semi)
        span, lo, hi = cubierto()
        if span < minimo * 2 * semi_deg:
            self.evento(f"barrido incompleto ({lo:+.0f}° a {hi:+.0f}° de ±{semi_deg:.0f}°): completo lo que falta")
            if hi < semi_deg - 5.0:
                girar_hasta(centro + semi)
            if lo > -semi_deg + 5.0:
                girar_hasta(centro - semi)
            span, lo, hi = cubierto()
        self.fase = fase0
        ok = span >= minimo * 2 * semi_deg
        if not ok:
            self.evento(f"barrido incompleto: sólo {lo:+.0f}° a {hi:+.0f}° de ±{semi_deg:.0f}°")
        return muestras, ok

    def girar_a(self, rumbo, tol_deg=15.0):
        """Gira hasta el rumbo absoluto `rumbo` y COMPRUEBA que lo ha conseguido: si se queda a más
        de tol_deg (se clava, roza), retrocede 10 cm y completa el giro una vez. Devuelve False
        si no lo consigue: quien llama no debe avanzar en una dirección equivocada (prueba del
        2026-12-08 21:05: giro de 90° clavado a 37° y avanzó igualmente hacia el obstáculo)."""
        for intento in range(2):
            falta = math.degrees(wrap(rumbo - self.odo.pose()[2]))
            if abs(falta) <= tol_deg:
                return True
            if intento:
                self.evento(f"giro incompleto (faltan {falta:+.0f}°): retrocedo 10 cm y lo completo")
                move_straight(self.robot, -self.enc(100), 100)
                wait_stopped(self.robot)
                self.robot.clear_fault()
            self.girar(falta)
        falta = math.degrees(wrap(rumbo - self.odo.pose()[2]))
        if abs(falta) > tol_deg:
            self.evento(f"no he podido girar (faltan {falta:+.0f}°): no avanzo en esa dirección")
            return False
        return True

    def avance_dentro(self, x_eje, y_eje, rumbo, dist_mm):
        """Cuánto se puede avanzar desde el eje (x, y) en `rumbo` sin que el centro del robot se
        salga del margen de la arena."""
        m = self.a.margen_mm
        c, s_ = math.cos(rumbo), math.sin(rumbo)
        x, y = x_eje + self.a.centro_mm * c, y_eje + self.a.centro_mm * s_
        lim = dist_mm
        for p, d, size in ((x, c, self.arena[0]), (y, s_, self.arena[1])):
            if d > 1e-6:
                lim = min(lim, (size - m - p) / d)
            elif d < -1e-6:
                lim = min(lim, (m - p) / d)
        return max(lim, 0.0)

    def buscar_hueco(self, goal, deadline):
        """Plan B tras varias cajas sin éxito: retrocede, barre girando leyendo los Sharp, elige
        el hueco más cercano a la meta (elegir_hueco), gira hacia él y avanza --paso-hueco-mm.
        Devuelve "OK", "OBSTACULO", "FALLO" o "TIEMPO"."""
        a = self.a
        move_straight(self.robot, -self.enc(100), 100)
        wait_stopped(self.robot)
        self.robot.clear_fault()
        x, y, th = self.odo.pose()
        prev = self.ultimo_barrido
        if (prev and prev["reusos"] < 2
                and math.hypot(x - prev["pos"][0], y - prev["pos"][1]) < a.reusar_barrido_mm):
            # Cerca del último barrido: reutilizarlo (girar menos) sin las direcciones ya probadas,
            # pero sólo si todavía queda un hueco de verdad y como mucho 2 veces (si no, los datos
            # se quedan viejos y acaba yendo y viniendo hacia "lo más despejado")
            muestras = [(h, 0.0 if any(abs(math.degrees(wrap(h - p))) < 20.0 for p in prev["probados"]) else d)
                        for h, d in prev["muestras"]]
            rumbo_meta = math.atan2(goal[1] - y, goal[0] - x)
            if elegir_hueco(muestras, rumbo_meta, a.libre_cm, a.ancho_hueco)[1] == "hueco":
                prev["reusos"] += 1
                self.evento(f"{self.cajas['fallidas']} intentos sin éxito: reutilizo el barrido de hace "
                            f"{math.hypot(x - prev['pos'][0], y - prev['pos'][1]) / 10:.0f} cm "
                            f"(descarto {len(prev['probados'])} dirección(es) ya probada(s))")
                return self._ir_por_hueco(goal, deadline, muestras, prev)
        rumbo_meta = math.atan2(goal[1] - y, goal[0] - x)
        self.evento(f"{self.cajas['fallidas']} intentos sin éxito: busco un hueco barriendo "
                    f"±{a.barrido:.0f}° alrededor de la meta ({math.degrees(rumbo_meta):.0f}°)")
        # Centrado en la META (no en hacia donde mira): si no, la meta podía quedar fuera del
        # barrido (21:22: barrió -74..30° con la meta a 46°)
        muestras, _ = self.barrer(rumbo_meta, a.barrido, "hueco")
        self.ultimo_barrido = {"pos": (x, y), "muestras": muestras, "probados": [], "reusos": 0}
        return self._ir_por_hueco(goal, deadline, muestras, self.ultimo_barrido)

    def _ir_por_hueco(self, goal, deadline, muestras, barrido):
        a = self.a
        x, y, th = self.odo.pose()
        rumbo_meta = math.atan2(goal[1] - y, goal[0] - x)
        destino, como = elegir_hueco(muestras, rumbo_meta, a.libre_cm, a.ancho_hueco)
        if destino is None:
            return "FALLO"
        barrido["probados"].append(destino)
        self.evento(f"{como}: voy hacia {math.degrees(destino):.0f}° (la meta está a "
                    f"{math.degrees(rumbo_meta):.0f}°; {len(muestras)} lecturas)")
        self.girar(math.degrees(wrap(destino - th)))
        r = self.recta_vigilada(self.max_avance_dentro(a.paso_hueco_mm), deadline)
        self.limpiar_fallo()
        return r

    # ------------------------------------------------------------------ ir a una meta
    def ir_a(self, goal, deadline, nombre, offset=None):
        """Lleva a `goal` (mm) el punto `offset` mm por delante del eje (por defecto el centro del
        robot; 0 = el eje). Devuelve "LLEGADO", "TIEMPO" o "BLOQUEADO"."""
        offset = self.a.centro_mm if offset is None else offset
        esquivas = fallos = correcciones = 0
        self.lado_fallido = None
        self.evento(f"voy a {nombre} ({goal[0] / 10:.0f}, {goal[1] / 10:.0f}) cm")
        while True:
            if time.monotonic() - self.t0 > deadline:
                return "TIEMPO"
            cx, cy = self.odo.point(offset)
            err = math.hypot(goal[0] - cx, goal[1] - cy)
            alpha, dist = heading_to(self.odo.pose(), goal)
            if err <= self.a.tol_mm and correcciones > 0:
                return "LLEGADO"
            # Pivotar sólo si hace falta mucho giro; si no, la curva en marcha. Cerca de la meta el
            # avance ya no corrige el rumbo (GoToController.hold_mm): ahí sí pivota.
            cerca = dist <= offset + 200.0
            if dist > offset + 30.0 and (abs(math.degrees(alpha)) >= self.a.arco_max or cerca):
                self.girar(math.degrees(alpha))
            estado = self.ir_recto_a(goal, deadline, offset)
            if estado == "LLEGADO":
                cx, cy = self.odo.point(offset)
                err = math.hypot(goal[0] - cx, goal[1] - cy)
                correcciones += 1
                if err <= self.a.tol_mm or correcciones >= 3:
                    self.evento(f"en {nombre}: error según odometría {err / 10:.1f} cm")
                    return "LLEGADO"
                self.evento(f"me quedo a {err / 10:.1f} cm: corrijo")
                if offset > 0 and math.hypot(goal[0] - self.odo.pose()[0], goal[1] - self.odo.pose()[1]) < offset + 30:
                    move_straight(self.robot, -self.enc(100), 100)   # demasiado cerca para girar sobre el eje
                    wait_stopped(self.robot)
            elif estado == "REORIENTAR":
                self.evento(f"rumbo desviado {math.degrees(heading_to(self.odo.pose(), goal)[0]):+.0f}°: reoriento")
            elif estado == "OBSTACULO":
                c = self.cajas
                cx, cy = self.odo.point(offset)
                d_meta = math.hypot(goal[0] - cx, goal[1] - cy)
                if c["meta"] != goal:                       # meta nueva: cuenta desde cero
                    c.update(meta=goal, fallidas=0, dist=None)
                if c["dist"] is not None and d_meta < c["dist"] - 250.0:
                    c.update(fallidas=0, dist=None)         # se ha acercado: las cajas sí servían
                if c["fallidas"] >= self.a.cajas_antes_hueco:
                    # modo hueco hasta que se acerque 25 cm a la meta (no vuelve a la caja antes)
                    r = self.buscar_hueco(goal, deadline)
                else:
                    r = self.obstaculo(deadline)
                    # Una caja "terminada" no es un éxito si no acerca a la meta (con la salida en
                    # diagonal puede acabar más lejos): cuenta como intento; el contador sólo se
                    # reinicia al acercarse 25 cm de verdad (arriba)
                    if r in ("PARCIAL", "BLOQUEADO", "ESQUIVADO"):
                        if c["fallidas"] == 0:
                            c["dist"] = d_meta
                        c["fallidas"] += 1
                if r == "TIEMPO":
                    return r
                if r != "LIBRE":
                    esquivas += 1
                    if esquivas > self.a.max_esquivas:
                        self.evento("demasiadas esquivas")
                        return "BLOQUEADO"
            elif estado == "FALLO":
                fallos += 1
                self.limpiar_fallo()
                # Un atasco también es un intento fallido (roza algo que los Sharp no ven); en
                # modo hueco, busca hueco en vez de repetir lo mismo
                c = self.cajas
                cx, cy = self.odo.point(offset)
                d_meta = math.hypot(goal[0] - cx, goal[1] - cy)
                if c["meta"] != goal:
                    c.update(meta=goal, fallidas=0, dist=None)
                if c["dist"] is not None and d_meta < c["dist"] - 250.0:
                    c.update(fallidas=0, dist=None)         # se ha acercado desde el último fallo
                if c["fallidas"] == 0:
                    c["dist"] = d_meta
                c["fallidas"] += 1
                if c["fallidas"] > self.a.cajas_antes_hueco:
                    if self.buscar_hueco(goal, deadline) == "TIEMPO":
                        return "TIEMPO"
                if fallos > 5:
                    return "BLOQUEADO"
            elif estado == "TIEMPO":
                return "TIEMPO"

    def entrar_en_casa(self, destino, theta, deadline):
        """Deja el centro del robot en `destino` mirando a `theta` sin girar dentro de la casa:
        punto de entrada a --entrada-mm, giro allí y recta (de frente o marcha atrás)."""
        a = self.a
        eje = axle_from_reference(*destino, theta, a.centro_mm)[:2]
        u = (math.cos(theta), math.sin(theta))
        L = a.entrada_mm
        m = GIRO_RADIO_MM + 30.0              # el EJE lejos de las paredes: el giro barre ~17 cm

        def cabe(p):
            return m <= p[0] <= self.arena[0] - m and m <= p[1] <= self.arena[1] - m

        opciones = [(1, (eje[0] - L * u[0], eje[1] - L * u[1])),     # de frente
                    (-1, (eje[0] + L * u[0], eje[1] + L * u[1]))]    # marcha atrás
        sentido, entrada = next(((s, p) for s, p in opciones if cabe(p)), (0, None))
        if not sentido:
            self.evento(f"no hay sitio para girar a {math.degrees(theta):.0f}° sin rozar las paredes: "
                        "llego sin orientarme")
            return self.ir_a(destino, deadline, "CASA DESTINO")
        modo = "de frente" if sentido > 0 else "marcha atrás"
        res = self.ir_a(entrada, deadline, f"entrada a casa ({modo})", offset=0.0)
        if res != "LLEGADO":
            return res
        giro = math.degrees(wrap(theta - self.odo.pose()[2]))
        self.evento(f"oriento a {math.degrees(theta):.0f}° (giro {giro:+.0f}°) y entro {modo}")
        self.girar(giro)
        if sentido > 0:
            return self.ir_a(destino, deadline, "CASA DESTINO")
        x, y, _ = self.odo.pose()
        falta = (x - eje[0]) * u[0] + (y - eje[1]) * u[1]
        if falta > 10.0:
            move_straight(self.robot, -self.enc(falta), 100)
            wait_stopped(self.robot)
            self.robot.clear_fault()
        cx, cy = self.centro()
        self.evento(f"en CASA DESTINO: error según odometría {math.hypot(destino[0] - cx, destino[1] - cy) / 10:.1f} cm")
        return "LLEGADO"

    # ------------------------------------------------------------------ salida
    def esperar_salida(self):
        a = self.a
        if a.arranque == "boton":
            from gpiozero import Button
            b = Button(a.pin_boton)
            print(f"Esperando el pulsador (B{a.pin_boton})...", flush=True)
            b.wait_for_press()
            self.leds.l1.on()
            b.wait_for_release()
            b.close()
        elif a.arranque == "mano":
            print("Pon la mano delante de un Sharp (< 10 cm): se enciende L1. Al retirarla, arranca.", flush=True)
            desde = None
            while True:                                   # 1) mano puesta 0,5 s
                self.leer_sharps()
                conf, _ = self.filt.confirmed(10.0)
                desde = (desde or time.monotonic()) if not math.isinf(conf) else None
                if desde and time.monotonic() - desde >= 0.5:
                    break
                time.sleep(0.02)
            self.leds.l1.on()
            desde = None
            while True:                                   # 2) mano retirada 0,15 s
                self.leer_sharps()
                lejos = self.filt.nearest() > 20.0
                desde = (desde or time.monotonic()) if lejos else None
                if desde and time.monotonic() - desde >= 0.15:
                    break
                time.sleep(0.02)
        self.leds.off()
        self.leds.cuenta_atras(a.cuenta_atras)
        self.filt.reset()
        self.sharps.reset()
        # Lo que se haya movido el robot mientras esperaba no cuenta: la pose de salida es la casa.
        self.odo.set_pose(*self.pose0)
        self.t0 = time.monotonic()

    # ------------------------------------------------------------------ misión
    def insistir(self, intento, deadline):
        """Repite `intento` (ir a una meta) hasta LLEGADO, salvo que se acabe el tiempo
        (--t-max / --t-tesoro-max; sin límite por defecto)."""
        while True:
            res = intento()
            if res in ("LLEGADO", "TIEMPO") or time.monotonic() - self.t0 > deadline:
                return res
            self.evento(f"intento acabado ({res}): vuelvo a intentarlo")

    def run(self):
        a, plan = self.a, self.plan
        tesoro, destino = plan.tesoro, plan.destino
        self.esperar_salida()
        self.evento("¡SALIDA!")
        # Fase 1: ida al tesoro (insiste hasta llegar, salvo --t-tesoro-max / --t-max)
        self.fase = "ida"
        lim1 = min(a.t_tesoro_max, a.t_max)
        for i, p in enumerate(a.via):
            self.ir_a(p, lim1, f"paso {i + 1}")
        res = self.insistir(lambda: self.ir_a(tesoro, lim1, "TESORO"), lim1)
        resultado = {"tesoro": res, "t_tesoro": self.t()}
        if res == "LLEGADO":
            self.fase = "tesoro"
            self.evento(f"¡TESORO! L1 fijo {a.fijo_tesoro:.1f} s y celebración")
            self.robot.stop()
            self.leds.celebrar_tesoro(a.fijo_tesoro)
        else:
            self.evento(f"tesoro abandonado ({res}): voy a casa")
        # Fase 3: travesía a la casa destino
        self.fase = "vuelta"
        for i, p in enumerate(a.via_casa):
            self.ir_a(p, a.t_max, f"paso casa {i + 1}")
        if plan.destino_th is None:
            res = self.insistir(lambda: self.ir_a(destino, a.t_max, "CASA DESTINO"), a.t_max)
        else:
            res = self.insistir(lambda: self.entrar_en_casa(destino, plan.destino_th, a.t_max), a.t_max)
        resultado.update(casa=res, t_casa=self.t())
        self.fase = "fin"
        self.parar()
        self.evento(f"FIN ({res}): parado, L2 fijo")
        return resultado


def main(argv=None):
    a, plan = argumentos(argv)
    if plan.suelo:
        os.environ["WACLI_SUELO"] = plan.suelo
    cfg = default_config()
    if plan.suelo and cfg.floor != plan.suelo:
        sys.exit(f"El suelo '{plan.suelo}' no está en suelos.json")
    if a.escala_distancia:
        cfg.distance_scale = a.escala_distancia
    # Más potencia en los giros sobre sí mismo (sólo en este programa: el sigue líneas no cambia)
    cfg.control.pivot_u_kinetic = a.pwm_giro
    cfg.control.pivot_v_min_mm_s = a.vel_min_giro
    salida_ref, destino = plan.salida, plan.destino
    x0, y0, th0 = axle_from_reference(*salida_ref, a.centro_mm)

    from wacli.core.drive import Drive
    from wacli.hal.pi_leds import Leds
    from wacli.hal.pi_sharp import SharpPair

    os.makedirs(os.path.join(RAIZ, "logs"), exist_ok=True)
    ruta = os.path.abspath(os.path.join(RAIZ, "logs", time.strftime("tesoro_%Y%m%d_%H%M%S.csv")))
    fin_th = "" if plan.destino_th is None else f", θ {math.degrees(plan.destino_th):.0f}°"
    print(f"tesoro.py versión {version()}", flush=True)
    print(f"Modo {plan.nombre}. Arena {plan.arena[0] / 10:g} x {plan.arena[1] / 10:g} cm. "
          f"Salida ({salida_ref[0] / 10:g}, {salida_ref[1] / 10:g}) cm, θ {math.degrees(salida_ref[2]):.0f}° -> "
          f"tesoro ({plan.tesoro[0] / 10:g}, {plan.tesoro[1] / 10:g}) -> destino ({destino[0] / 10:g}, "
          f"{destino[1] / 10:g}){fin_th}. Suelo '{cfg.floor}', escala de distancia {cfg.distance_scale:.3f}. CSV: {ruta}")

    def sigterm(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, sigterm)

    leds = Leds()
    sharps = SharpPair()                  # los dos Sharp, equivalentes
    reg = Registro(ruta)
    robot = Drive(cfg).start()
    odo = Odometry(cfg, x0, y0, th0).attach(robot)
    mis = Tesoro(a, plan, robot, odo, sharps, leds, reg)
    terminado = False
    try:
        r = mis.run()
        terminado = True
        robot.close()                          # parado definitivamente (motores sueltos)
        leds.celebrar_meta()
        cx, cy = mis.centro()
        print(f"\nTesoro: {r['tesoro']} a los {r['t_tesoro']:.1f} s | Casa: {r['casa']} a los {r['t_casa']:.1f} s")
        print(f"Centro según odometría: ({cx / 10:.1f}, {cy / 10:.1f}) cm, θ {math.degrees(odo.pose()[2]):.0f}°; "
              f"destino ({destino[0] / 10:g}, {destino[1] / 10:g}) -> error estimado "
              f"{math.hypot(destino[0] - cx, destino[1] - cy) / 10:.1f} cm")
        print("L2 encendido." + (" Ctrl+C para terminar." if a.l2_segundos <= 0 else ""), flush=True)
        t_fin = time.monotonic() + a.l2_segundos
        while a.l2_segundos <= 0 or time.monotonic() < t_fin:
            time.sleep(0.2)
    except KeyboardInterrupt:
        if not terminado:
            robot.emergency_stop()
            print("\nParado.")
    finally:
        if not terminado:
            time.sleep(0.2)
            robot.close()
        reg.close()
        sharps.close()
        leds.off()
        leds.close()
        print(f"CSV: {ruta}")


if __name__ == "__main__":
    main()
