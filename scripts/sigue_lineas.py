#!/usr/bin/env python3
"""Sigue líneas con PID: línea NEGRA sobre fondo BLANCO, con los dos CNY70 del suelo.

Montaje supuesto: la línea va ENTRE los dos CNY (A1 = derecho, A2 = izquierdo), así que en
recto los dos ven blanco. Cada lectura se normaliza con la calibración de cny_umbrales.json:

    n = (lectura - negro) / (blanco - negro)      1 = blanco, 0 = negro (recortado a 0..1)
    error = n_der - n_izq                          > 0: el izquierdo pisa la línea -> girar a la izquierda

El PID convierte el error en una diferencia de velocidades entre ruedas (mm/s):

    u = (Kp·e + Ki·∫e + Kd·de/dt) · v_base/vel     rueda izq = v - u,  rueda der = v + u
    v = v_base · (1 - frenar·|e|)                   (más despacio al corregir)

Velocidad base según el tramo (--vel en curvas, --vel-recta en rectas):
    dif = |media de (rueda der - rueda izq) en los últimos ~--t-curva s|
    curva = (dif - --dif-recta) / (--dif-curva - --dif-recta), recortado a 0..1
    v_base = vel_recta - (vel_recta - vel) · curva
En recta el zigzag se compensa (la media de la diferencia es ~0) y acelera, sin pasar de
--accel-recta mm/s²; en una curva la diferencia se mantiene hacia un lado y frena al momento
hasta --vel. La corrección se escala con v_base/vel: a más velocidad, más diferencia entre
ruedas para la misma curvatura (las ganancias se ajustaron a --vel y siguen valiendo).

Las ruedas NUNCA van hacia atrás mientras sigue la línea: la interior como mucho se para.
Una velocidad de rueda entre 0 y --v-min-rueda (por debajo del mínimo que el lazo de la
rueda controla) se redondea a 0 o a ese mínimo. (Prueba 2 del 2026-12-03: el 57 % del tiempo
una rueda iba hacia atrás, el robot pivotaba en zigzag a ~36 mm/s y se atascaba.)

Estados:
  - CENTRO: los dos ven BLANCO. Con la línea entre los sensores es lo normal en una recta:
    sigue recto. Sólo si recorre así más de --blanco-mm pasa a PERDIDA.
    EXCEPCIÓN (curva cerrada): si hace menos de --t-fuerte s un sensor veía la línea de lleno
    (n < --n-fuerte), los dos en blanco significan que la línea se ha escapado por ese lado:
    pasa a PERDIDA al momento, sin seguir recto.
  - PERDIDA: gira SOBRE SÍ MISMO a --giro-busqueda °/s hacia el lado en que un sensor vio
    NEGRO por última vez, hasta que un sensor vuelva a ver la línea.
    (Prueba del 2026-12-03 20:24, 20 pérdidas en 120 s: tras una curva cerrada seguía 4 cm
    recto, buscaba girando sobre una rueda, que también avanza, tardaba 1-4 s y la recuperaba
    por un atajo; 7 de los 14 atascos fueron con una rueda parada y la otra a PWM 1,0. Además
    el último lado se actualizaba con cualquier |e| > 0,1 y en 28,2 s buscó hacia el lado
    contrario: pico e +0,96 (izquierda) y justo antes de perderla e -0,20 -> buscó a la derecha.)
  - CRUCE: los dos ven NEGRO: sigue recto, pero sólo --t-cruce segundos. Si siguen en negro
    más tiempo NO es un cruce (se ha salido de la plataforma: el suelo también lee oscuro):
    estado FUERA, busca como en PERDIDA.
  - FALLO (atasco de una rueda): retrocede --retroceso-mm y sigue, en vez de repetir la orden.

Giros calibrados por suelo (suelos.json, scripts/calibrar_giro.py): se usa la vía efectiva de
cada lado del suelo elegido (--suelo, o el ACTUAL del json; por defecto suelo_linea, la
plataforma de madera: izquierda 106 mm, derecha 107,2 mm):
  - Búsqueda: rueda = ±ω·vía_lado/2, con ω = --giro-busqueda, así gira a la misma velocidad
    angular hacia los dos lados y la vía calibrada compensa el derrape de ese lado.
  - PID: la corrección u está ajustada para una vía de referencia de 106 mm; se multiplica por
    vía_lado/106 según hacia dónde corrija (u > 0 izquierda, u < 0 derecha), para que la misma
    corrección dé el mismo giro real a los dos lados.
  La vía se calibró pivotando; en los arcos del seguimiento el derrape es menor, así que el
  efecto en el PID es una aproximación (aquí sólo cambia un ~1 % a la derecha).

La rampa de aceleración de las ruedas se sube a --accel (por defecto 500 mm/s², demasiado
lenta para corregir: en la primera prueba pedía 184 mm/s a una rueda y medía 43).

NO se para solo: sigue hasta que lo pares con Ctrl+C (o `pkill -f sigue_lineas`).
Todo se guarda en ~/WaCLI/logs/sigue_lineas_FECHA.csv: lecturas, error, términos del PID,
velocidades mandadas a cada rueda y las medidas por los encoders.

Uso (en la Raspberry, robot sobre la línea):
    python3 ~/WaCLI/scripts/sigue_lineas.py
    python3 ~/WaCLI/scripts/sigue_lineas.py --vel-recta 220 --vel 100 --kp 90 --ki 0 --kd 10
"""
import argparse
import csv
import json
import math
import os
import signal
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
import spidev  # noqa: E402
from wacli.config import default_config  # noqa: E402
from wacli.core.drive import Drive  # noqa: E402

RAIZ = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
CH_DER, CH_IZQ = 1, 2
VIA_REF = 106.0          # vía con la que se ajustaron Kp/Kd (mm)
# Calibración oficial del 2026-12-03 (si existe cny_umbrales.json, se usa la de ahí)
CAL = {"der": (692.0, 69.0), "izq": (710.0, 76.0)}     # (blanco, negro)


def cargar_calibracion():
    ruta = os.path.join(RAIZ, "cny_umbrales.json")
    if not os.path.exists(ruta):
        return CAL, "valores por defecto del 2026-12-03"
    with open(ruta, encoding="utf-8") as f:
        m = json.load(f)
    cal = {lado: (float(m["medidas"]["blanco"][lado]["mediana"]), float(m["medidas"]["negro"][lado]["mediana"]))
           for lado in ("der", "izq")}
    return cal, f"cny_umbrales.json ({m.get('fecha', '?')})"


class CNY:
    def __init__(self, muestras=2):
        self.spi = spidev.SpiDev()
        self.spi.open(0, 0)
        self.spi.max_speed_hz = 1_000_000
        self.muestras = muestras

    def _leer(self, ch):
        total = 0
        for _ in range(self.muestras):
            r = self.spi.xfer2([1, (8 + ch) << 4, 0])
            total += ((r[1] & 3) << 8) | r[2]
        return total / self.muestras

    def leer(self):
        return self._leer(CH_DER), self._leer(CH_IZQ)

    def close(self):
        self.spi.close()


def normalizar(v, blanco, negro):
    return min(1.0, max(0.0, (v - negro) / (blanco - negro)))


class PID:
    def __init__(self, kp, ki, kd, i_max, d_filtro):
        self.kp, self.ki, self.kd, self.i_max, self.a = kp, ki, kd, i_max, d_filtro
        self.reset()

    def reset(self):
        self.i = 0.0
        self.d = 0.0
        self.e_prev = None

    def update(self, e, dt):
        if self.e_prev is not None and dt > 0:
            d_bruta = (e - self.e_prev) / dt
            self.d = self.a * self.d + (1 - self.a) * d_bruta        # derivada filtrada
        self.e_prev = e
        self.i = max(-self.i_max, min(self.i_max, self.i + e * dt))
        p, i, d = self.kp * e, self.ki * self.i, self.kd * self.d
        return p + i + d, p, i, d


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--vel", type=float, default=100.0, help="velocidad base en curvas (mm/s)")
    ap.add_argument("--vel-recta", type=float, default=140.0, help="velocidad base máxima en rectas (mm/s)")
    ap.add_argument("--accel-recta", type=float, default=300.0, help="mm/s² al acelerar en recta")
    ap.add_argument("--t-curva", type=float, default=0.3, help="s de la media que detecta las curvas")
    ap.add_argument("--dif-recta", type=float, default=20.0,
                    help="diferencia media entre ruedas (mm/s) por debajo de la cual es recta y va a --vel-recta")
    ap.add_argument("--dif-curva", type=float, default=70.0,
                    help="diferencia media entre ruedas (mm/s) a partir de la cual es curva y va a --vel")
    ap.add_argument("--kp", type=float, default=90.0, help="mm/s de diferencia por unidad de error")
    ap.add_argument("--ki", type=float, default=0.0)
    ap.add_argument("--kd", type=float, default=10.0)
    ap.add_argument("--i-max", type=float, default=0.5, help="tope de la integral del error (error·s)")
    ap.add_argument("--d-filtro", type=float, default=0.5, help="0 = derivada sin filtrar, 0.9 = muy filtrada")
    ap.add_argument("--u-max", type=float, default=120.0, help="corrección máxima (mm/s)")
    ap.add_argument("--frenar", type=float, default=0.3, help="0 = no frena en curvas, 1 = se para con error máximo")
    ap.add_argument("--v-min-rueda", type=float, default=50.0, help="mm/s mínimos de una rueda que se mueve")
    ap.add_argument("--giro-busqueda", type=float, default=65.0,
                    help="°/s al girar sobre sí mismo buscando la línea (65 ≈ 60 mm/s por rueda)")
    ap.add_argument("--suelo", default=None, help="perfil de suelos.json (por defecto el ACTUAL)")
    ap.add_argument("--n-fuerte", type=float, default=0.3, help="n por debajo del cual un sensor está de lleno en la línea")
    ap.add_argument("--t-fuerte", type=float, default=0.3,
                    help="s tras ver la línea de lleno en que los dos en blanco = curva cerrada (buscar ya)")
    ap.add_argument("--blanco-mm", type=float, default=40.0,
                    help="mm en recto con los dos en blanco antes de buscar (40 = 0,4 s a 100 mm/s)")
    ap.add_argument("--t-cruce", type=float, default=0.3, help="s máximos en recto con los dos en negro")
    ap.add_argument("--retroceso-mm", type=float, default=30.0, help="cuánto retrocede tras un atasco")
    ap.add_argument("--accel", type=float, default=1500.0, help="rampa de aceleración de las ruedas (mm/s²)")
    ap.add_argument("--hz", type=float, default=100.0, help="frecuencia del lazo")
    a = ap.parse_args()

    cal, origen = cargar_calibracion()
    print(f"Calibración CNY: {origen}. der blanco {cal['der'][0]:.0f} / negro {cal['der'][1]:.0f}, "
          f"izq blanco {cal['izq'][0]:.0f} / negro {cal['izq'][1]:.0f}")
    os.makedirs(os.path.join(RAIZ, "logs"), exist_ok=True)
    ruta = os.path.abspath(os.path.join(RAIZ, "logs", time.strftime("sigue_lineas_%Y%m%d_%H%M%S.csv")))
    f = open(ruta, "w", newline="", encoding="utf-8")
    w = csv.writer(f)
    w.writerow(["t_s", "cny_der", "cny_izq", "n_der", "n_izq", "estado", "error", "p", "i", "d", "u",
                "v", "v_tramo", "curva", "ref_izq_mm_s", "ref_der_mm_s", "v_izq_mm_s", "v_der_mm_s", "pwm_izq", "pwm_der",
                "fallo"])
    if a.suelo:
        os.environ["WACLI_SUELO"] = a.suelo
    cfg = default_config()
    if a.suelo and cfg.floor != a.suelo:
        sys.exit(f"El suelo '{a.suelo}' no está en suelos.json (calíbralo con scripts/calibrar_giro.py)")
    cfg.control.accel_mm_s2 = a.accel
    via_izq, via_der = cfg.track_for(90), cfg.track_for(-90)
    print(f"Suelo '{cfg.floor}': vía izquierda {via_izq:.1f} mm, derecha {via_der:.1f} mm")
    with open(ruta[:-4] + "_parametros.json", "w", encoding="utf-8") as fp:
        json.dump({"args": vars(a), "calibracion": cal, "suelo": cfg.floor,
                   "via_izq_mm": via_izq, "via_der_mm": via_der}, fp, indent=2)

    parar = {"si": False}
    signal.signal(signal.SIGTERM, lambda *_: parar.update(si=True))
    cny = CNY()
    pid = PID(a.kp, a.ki, a.kd, a.i_max, a.d_filtro)
    ultimo_lado = 1          # +1 = el último sensor que vio NEGRO fue el izquierdo, -1 = el derecho
    t_fuerte = -1e9          # última vez que un sensor vio la línea de lleno
    periodo = 1.0 / a.hz
    print(f"Siguiendo la línea a {a.vel:.0f} mm/s (Kp {a.kp}, Ki {a.ki}, Kd {a.kd}). Ctrl+C para parar.")
    print(f"CSV: {ruta}")
    robot = Drive(cfg).start()
    t0 = t_prev = time.monotonic()
    t_negro = None           # desde cuándo ven negro los dos
    t_blanco = None          # desde cuándo ven blanco los dos
    mm_blanco = 0.0          # mm recorridos en CENTRO
    dif_media = 0.0          # media móvil de (rueda der - rueda izq): curva si se mantiene
    v_base = a.vel           # velocidad base actual (sube en rectas, baja en curvas)

    def rueda(ref):
        """Nunca hacia atrás y nunca entre 0 y el mínimo controlable."""
        if ref < a.v_min_rueda / 2:
            return 0.0
        return max(ref, a.v_min_rueda)

    def buscar():
        # gira sobre sí mismo hacia el último lado en que se vio la línea (sin avanzar)
        via = via_izq if ultimo_lado > 0 else via_der
        rueda_mm_s = math.radians(a.giro_busqueda) * via / 2
        return (-ultimo_lado * rueda_mm_s, ultimo_lado * rueda_mm_s)

    estado_prev = ""
    nxt = t0
    filas = 0
    try:
        while not parar["si"]:
            now = time.monotonic()
            dt = now - t_prev
            t_prev = now
            raw_der, raw_izq = cny.leer()
            n_der = normalizar(raw_der, *cal["der"])
            n_izq = normalizar(raw_izq, *cal["izq"])
            negro_der, negro_izq = n_der < 0.5, n_izq < 0.5
            e = n_der - n_izq
            u = p = i = d = 0.0
            # lado de la línea: sólo con un sensor en NEGRO (antes: cualquier |e| > 0,1)
            if negro_izq != negro_der:
                ultimo_lado = 1 if negro_izq else -1
            if min(n_der, n_izq) < a.n_fuerte and not (negro_der and negro_izq):
                t_fuerte = now
            curva_cerrada = now - t_fuerte <= a.t_fuerte
            ambos_negro = negro_der and negro_izq
            ambos_blanco = min(n_der, n_izq) > 0.85
            if not ambos_negro:
                t_negro = None
            elif t_negro is None:
                t_negro = now
            if not ambos_blanco:
                t_blanco = None
                mm_blanco = 0.0
            elif t_blanco is None:
                t_blanco = now
            else:
                mm_blanco += max(v_base, 0.0) * dt
            # velocidad base: rápida en rectas, --vel en curvas (curva = diferencia mantenida)
            curva = min(1.0, max(0.0, abs(dif_media) - a.dif_recta) / (a.dif_curva - a.dif_recta))
            v_obj = a.vel_recta - (a.vel_recta - a.vel) * curva
            v_base = v_obj if v_obj < v_base else min(v_obj, v_base + a.accel_recta * dt)
            escala = v_base / a.vel
            if ambos_negro and now - t_negro <= a.t_cruce:
                estado = "CRUCE"                    # los dos ven negro un momento: recto
                pid.reset()
                v = v_base
                ref_izq = ref_der = v
            elif ambos_blanco and mm_blanco <= a.blanco_mm and not (curva_cerrada or estado_prev == "PERDIDA"):
                estado = "CENTRO"                   # línea entre los sensores: recto
                pid.reset()
                v = v_base
                ref_izq = ref_der = v
            elif ambos_negro or ambos_blanco:
                # FUERA: negro demasiado tiempo (fuera de la plataforma); PERDIDA: blanco demasiado tiempo
                estado = "FUERA" if ambos_negro else "PERDIDA"
                pid.reset()
                ref_izq, ref_der = buscar()
                v = 0.0
                v_base = a.vel                      # tras buscar, arranca despacio
            else:
                estado = "LINEA"
                u, p, i, d = pid.update(e, dt)
                u = max(-a.u_max * escala, min(a.u_max * escala, u * escala))
                u *= (via_izq if u > 0 else via_der) / VIA_REF     # vía calibrada del lado del giro
                v = v_base * (1 - a.frenar * min(1.0, abs(e)))
                ref_izq, ref_der = rueda(v - u), rueda(v + u)
            robot.set_wheel_speeds(ref_izq, ref_der)
            estado_prev = estado
            k = min(1.0, dt / a.t_curva)
            dif_media += k * ((ref_der - ref_izq) - dif_media)

            st = robot.status()
            if robot.fault:
                print(f"\n  FALLO {robot.fault} a los {now - t0:.1f} s: retrocedo {a.retroceso_mm:.0f} mm y sigo")
                w.writerow([f"{now - t0:.3f}", raw_der, raw_izq, "", "", "FALLO", "", "", "", "", "", "", "", "", "", "",
                            "", "", "", "", robot.fault])
                robot.clear_fault()
                v_atras = 80.0
                t_fin = time.monotonic() + a.retroceso_mm / v_atras + 0.15     # + arranque
                while time.monotonic() < t_fin and not parar["si"]:
                    robot.set_wheel_speeds(-v_atras, -v_atras)
                    time.sleep(0.05)
                if robot.fault:
                    robot.clear_fault()
                robot.set_wheel_speeds(0.0, 0.0)
                time.sleep(0.15)
                w.writerow([f"{time.monotonic() - t0:.3f}", "", "", "", "", "RETROCESO", "", "", "", "", "", "", "", "",
                            -v_atras, -v_atras, "", "", "", "", ""])
                pid.reset()
                t_blanco = t_negro = None
                mm_blanco = dif_media = 0.0
                v_base = a.vel
                t_prev = nxt = time.monotonic()
                continue
            w.writerow([f"{now - t0:.3f}", f"{raw_der:.1f}", f"{raw_izq:.1f}", f"{n_der:.3f}", f"{n_izq:.3f}",
                        estado, f"{e:.3f}", f"{p:.1f}", f"{i:.1f}", f"{d:.1f}", f"{u:.1f}", f"{v:.1f}", f"{v_base:.1f}", f"{curva:.2f}",
                        f"{ref_izq:.1f}", f"{ref_der:.1f}", f"{st['izq']['v']:.1f}", f"{st['der']['v']:.1f}",
                        f"{st['izq']['u']:.3f}", f"{st['der']['u']:.3f}", st["fault"] or ""])
            filas += 1
            if filas % 50 == 0:
                f.flush()
                print(f"\r t {now - t0:6.1f} s  der {raw_der:4.0f} izq {raw_izq:4.0f}  e {e:+.2f}  "
                      f"{estado:7s}  ruedas {ref_izq:+5.0f} {ref_der:+5.0f} mm/s", end="", flush=True)
            nxt += periodo
            espera = nxt - time.monotonic()
            if espera > 0:
                time.sleep(espera)
            else:
                nxt = time.monotonic()
    except KeyboardInterrupt:
        pass
    finally:
        robot.brake(0.2)
        time.sleep(0.3)
        robot.close()
        cny.close()
        f.close()
        print(f"\nParado tras {time.monotonic() - t0:.1f} s y {filas} filas. CSV: {ruta}")


if __name__ == "__main__":
    main()
