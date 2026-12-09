#!/usr/bin/env python3
"""Pruebas del control de velocidad en el robot real.

    python3 prueba_velocidad.py sentido                 # 1. ¿motor y encoder van en el mismo sentido?
    python3 prueba_velocidad.py identificar             # 2. mide el rozamiento y la pendiente de cada rueda
    python3 prueba_velocidad.py escalones               # 3. lazo cerrado: serie de velocidades
    python3 prueba_velocidad.py velocidad 120           # 3b. velocidad fija (mm/s), Ctrl+C para parar
    python3 prueba_velocidad.py velocidad 100 200       #     izquierda 100, derecha 200

Las pruebas 1 y 2 son con las RUEDAS EN EL AIRE (robot sobre un soporte).
La 3 se puede hacer en el aire o en el suelo (--suelo solo cambia el aviso).
Ctrl+C para en cualquier momento; al salir, los motores quedan sin tensión.
"""
import argparse
import csv
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))

from wacli.config import default_config  # noqa: E402

CFG = default_config()
WHEELS = (("izq", CFG.left), ("der", CFG.right))


def hardware():
    from wacli.hal.pi_encoders import QuadratureEncoder
    from wacli.hal.pi_motors import Motor
    motors = [Motor(w.motor, CFG.pwm_freq_hz) for _, w in WHEELS]
    encs = [QuadratureEncoder(w.encoder) for _, w in WHEELS]
    return motors, encs


def close_all(motors, encs):
    for m in motors:
        m.close()
    for e in encs:
        e.close()


def confirmar(texto, si=False):
    if si:
        print(texto, "-> sí (-y)")
        return
    r = input(texto + " [s/N] ").strip().lower()
    if r not in ("s", "si", "sí", "y"):
        print("Cancelado.")
        sys.exit(0)


def velocidad_media(enc, segundos):
    c0, t0 = enc.count, time.monotonic()
    time.sleep(segundos)
    return (enc.count - c0) * CFG.mm_per_count / (time.monotonic() - t0)


# ---------------------------------------------------------------- 0. encoders
def cmd_encoders(a):
    """Gira las ruedas A MANO. Compara dos lecturas a la vez:
    - bruto: hilo que lee los pines sin parar (no usa interrupciones)
    - lector: QuadratureEncoder, el que usa el control (interrupciones de lgpio)"""
    import threading
    import lgpio
    from wacli.hal.pi_encoders import QuadratureEncoder
    encs = [QuadratureEncoder(w.encoder) for _, w in WHEELS]
    raw = [0, 0]
    stop = threading.Event()

    def sondeo():
        prev = [None, None]
        while not stop.is_set():
            for i, ((_, w), e) in enumerate(zip(WHEELS, encs)):
                v = (lgpio.gpio_read(e._h, w.encoder.pin_a) << 1) | lgpio.gpio_read(e._h, w.encoder.pin_b)
                if prev[i] is not None and v != prev[i]:
                    raw[i] += 1
                prev[i] = v
    hilo = threading.Thread(target=sondeo, daemon=True)
    hilo.start()
    print(f"Gira cada rueda a mano durante {a.segundos:.0f} s (Ctrl+C para terminar antes).\n")
    t0 = time.monotonic()
    try:
        while time.monotonic() - t0 < a.segundos:
            print("\r" + " | ".join(
                f"{n}: bruto {raw[i]:6d} cambios, lector {e.count:+7d} cuentas ({e.invalid} inval)"
                for i, ((n, _), e) in enumerate(zip(WHEELS, encs))), end="", flush=True)
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    stop.set()
    hilo.join()
    print("\n")
    for i, ((n, _), e) in enumerate(zip(WHEELS, encs)):
        if raw[i] == 0:
            print(f"{n}: los pines NO cambian -> no llega señal del encoder (3,3 V, GND, cables C1/C2)")
        elif e.count == 0:
            print(f"{n}: los pines cambian pero el lector no cuenta -> fallo del lector (pi_encoders.py)")
        else:
            print(f"{n}: OK, el lector cuenta ({e.count:+d})")
    for e in encs:
        e.close()


# ---------------------------------------------------------------- 1. sentido
def cmd_sentido(a):
    confirmar("Ruedas EN EL AIRE. Cada rueda girará 0,5 s hacia delante. ¿Seguir?", a.y)
    motors, encs = hardware()
    ok = True
    try:
        for (nombre, _), m, e in zip(WHEELS, motors, encs):
            print(f"\nRueda {nombre}: mira si gira HACIA DELANTE (como si el robot avanzara)...")
            time.sleep(1.0)
            c0 = e.count
            m.set(a.pwm)
            time.sleep(0.5)
            m.coast()
            time.sleep(0.3)
            dc = e.count - c0
            if dc > 20:
                print(f"  encoder {dc:+d} cuentas -> encoder y motor coinciden")
            elif dc < -20:
                ok = False
                print(f"  encoder {dc:+d} cuentas -> AL REVÉS: cambia 'invert' del encoder {nombre} en config.py")
            else:
                ok = False
                print(f"  encoder {dc:+d} cuentas -> la rueda no se ha movido o el encoder no lee (sube --pwm)")
        print("\nSi alguna rueda ha girado hacia ATRÁS, cambia 'invert' de su MOTOR y de su ENCODER en config.py.")
        print("Resultado:", "OK" if ok else "REVISAR")
    finally:
        close_all(motors, encs)


# ---------------------------------------------------------------- 2. identificar
def barrido(grupo, signo, pwms, hold, umbral):
    """grupo: lista de (nombre, motor, encoder) que se mueven A LA VEZ.
    Devuelve {nombre: [(pwm, velocidad), ...]}."""
    filas = {n: [] for n, _, _ in grupo}
    try:
        for u in pwms:
            for _, m, _ in grupo:
                m.set(signo * u)
            time.sleep(hold / 2)                    # que se estabilice
            c0 = [e.count for _, _, e in grupo]
            t0 = time.monotonic()
            time.sleep(hold / 2)
            dt = time.monotonic() - t0
            txt = []
            for (n, _, e), c in zip(grupo, c0):
                v = signo * (e.count - c) * CFG.mm_per_count / dt
                filas[n].append((u, v))
                txt.append(f"{n} {v:7.1f} mm/s")
                if v < -umbral:
                    raise RuntimeError(f"{n} gira al revés de lo mandado: revisa 'invert' en config.py")
            print(f"    PWM {u:5.3f} -> " + " | ".join(txt))
    finally:
        for _, m, _ in grupo:
            m.coast()
    time.sleep(0.8)
    return filas


def ajustar(sube, baja, umbral):
    """Rozamiento estático/dinámico y pendiente a partir de un barrido de subida y otro de bajada."""
    u_static = next((u for u, v in sube if v > umbral), None)
    u_kinetic = min((u for u, v in baja if v > umbral), default=None)
    if u_static is None or u_kinetic is None:
        return None
    # Pendiente v(u) con los puntos en marcha de la bajada; kv = PWM por mm/s
    pts = [(u, v) for u, v in baja if v > umbral and u >= u_kinetic]
    kv = None
    if len(pts) >= 3:
        n = len(pts)
        mu = sum(u for u, _ in pts) / n
        mv = sum(v for _, v in pts) / n
        s = sum((u - mu) * (v - mv) for u, v in pts) / sum((u - mu) ** 2 for u, _ in pts)
        kv = 1.0 / s if s > 0 else None
    # u_kinetic efectivo para el feedforward: corte de la recta con v = 0 si está por encima
    u0 = u_kinetic
    if kv:
        mu = sum(u for u, _ in pts) / len(pts)
        mv = sum(v for _, v in pts) / len(pts)
        u0 = max(0.0, mu - mv * kv)
    v_max = max(v for _, v in sube)
    return u_static, u_kinetic, u0, kv, v_max


def ensayo_marcha(grupo, pasos, kick, t_kick, hold, csv_path):
    """Robot en el suelo. Para cada PWM u: empujón (kick) para despegar, luego u fijo durante
    `hold` s; después lo mismo marcha atrás para volver al sitio. Mide la velocidad de
    régimen en el último 40 % de cada tramo y guarda la serie completa a 100 Hz."""
    filas = []
    t0 = time.monotonic()
    res = {n: [] for n, _, _ in grupo}

    def tramo(u_kick, u, dur_total):
        t_ini = time.monotonic()
        while True:
            dt = time.monotonic() - t_ini
            if dt >= dur_total:
                break
            uu = u_kick if dt < t_kick else u
            for _, m, _ in grupo:
                m.set(uu)
            filas.append([round(time.monotonic() - t0, 4), uu] + [e.count for _, _, e in grupo])
            time.sleep(0.01)

    try:
        for u in pasos:
            txt = []
            for signo in (1, -1):
                n0 = len(filas)
                tramo(signo * kick, signo * u, t_kick + hold)
                for _, m, _ in grupo:
                    m.coast()
                seg = filas[n0:]
                k = int(len(seg) * 0.6)
                ta, tb = seg[k][0], seg[-1][0]
                for i, (n, _, _) in enumerate(grupo):
                    v = signo * (seg[-1][2 + i] - seg[k][2 + i]) * CFG.mm_per_count / (tb - ta)
                    res[n].append((signo, u, v))
                    txt.append(f"{n}{'+' if signo > 0 else '-'} {v:6.0f}")
                time.sleep(0.6)
            print(f"    PWM {u:4.2f} -> " + " | ".join(txt) + " mm/s")
    finally:
        for _, m, _ in grupo:
            m.coast()
        os.makedirs(os.path.dirname(csv_path), exist_ok=True)
        with open(csv_path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "u"] + [f"count_{n}" for n, _, _ in grupo])
            w.writerows(filas)
        print(f"Serie guardada en {csv_path}")
    return res


def cmd_marcha(a):
    confirmar(f"Robot EN EL SUELO: va y vuelve en cada escalón (hasta ~{a.hold * 300 / 1000 + 0.05:.2f} m). ¿Sitio libre?", a.y)
    motors, encs = hardware()
    grupo = [(n, m, e) for (n, _), m, e in zip(WHEELS, motors, encs)]
    pasos = [round(a.max - 0.05 * i, 2) for i in range(int(round((a.max - a.min) / 0.05)) + 1)]
    try:
        res = ensayo_marcha(grupo, pasos, a.kick, a.t_kick, a.hold, csv_por_defecto("marcha"))
    except KeyboardInterrupt:
        print("\nInterrumpido.")
        return
    finally:
        close_all(motors, encs)
    umbral = CFG.control.moving_mm_s
    print("\n================ Régimen de marcha (en el suelo) ================")
    for n, datos in res.items():
        for signo, nombre in ((1, "forward"), (-1, "backward")):
            pts = [(u, v) for s_, u, v in datos if s_ == signo and v > umbral]
            parado = [u for s_, u, v in datos if s_ == signo and v <= umbral]
            if len(pts) < 2:
                print(f"{n} {nombre}: pocos puntos en marcha")
                continue
            k = len(pts)
            mu = sum(u for u, _ in pts) / k
            mv = sum(v for _, v in pts) / k
            sl = sum((u - mu) * (v - mv) for u, v in pts) / sum((u - mu) ** 2 for u, _ in pts)
            kv = 1 / sl if sl > 0 else float("nan")
            u0 = mu - mv * kv
            print(f"{n} {nombre:8s}: u_kinetic(recta) {u0:.3f} | kv {kv:.5f} | se para con PWM <= "
                  f"{max(parado) if parado else '-'}")


def cmd_identificar(a):
    if a.suelo:
        confirmar(f"Robot EN EL SUELO: avanzará (PWM {a.min:.2f}-{a.max:.2f}) y luego retrocederá. ¿Hay sitio libre?", a.y)
        pasos = [round(a.min + 0.025 * i, 3) for i in range(int(round((a.max - a.min) / 0.025)) + 1)]
    else:
        confirmar("Ruedas EN EL AIRE. Cada rueda acelerará hasta el 100 % en los dos sentidos (~1 min). ¿Seguir?", a.y)
        pasos = [round(0.10 + 0.05 * i, 2) for i in range(19)]    # 0.10 ... 1.00
    motors, encs = hardware()
    umbral = CFG.control.moving_mm_s
    todas = [(n, m, e) for (n, _), m, e in zip(WHEELS, motors, encs)]
    grupos = [todas] if a.suelo else [[r] for r in todas]
    resultado = {}
    try:
        for grupo in grupos:
            nombres = "+".join(n for n, _, _ in grupo)
            for signo, sentido in ((1, "forward"), (-1, "backward")):
                print(f"\n{nombres}, {sentido}: subiendo PWM")
                sube = barrido(grupo, signo, pasos, a.hold, umbral)
                print(f"  {nombres}, {sentido}: bajando PWM")
                baja = barrido(grupo, signo, list(reversed(pasos)), a.hold, umbral)
                for n, _, _ in grupo:
                    r = ajustar(sube[n], baja[n], umbral)
                    if r is None:
                        print(f"  {n}: no se ha movido en este sentido.")
                    else:
                        resultado[(n, sentido)] = r
    except KeyboardInterrupt:
        print("\nInterrumpido.")
    except RuntimeError as err:
        print("\nPARADO:", err)
    finally:
        close_all(motors, encs)

    if not resultado:
        return
    donde = "en el suelo" if a.suelo else "en el aire"
    print(f"\n================ Resultado ({donde}) ================")
    for (n, sentido), (us, uk, u0, kv, vmax) in resultado.items():
        kv_txt = f"{kv:.5f}" if kv else "?"
        print(f"{n} {sentido:8s}: arranca {us:.2f} | se para por debajo de {uk:.2f} | "
              f"recta corta v=0 en {u0:.2f} | kv {kv_txt} | v_max {vmax:.0f} mm/s")
    print("\nPara config.py:")
    for (n, sentido), (us, uk, u0, kv, _) in resultado.items():
        print(f"  {n}.{sentido} = FrictionConfig(u_static={us:.2f}, u_kinetic={u0:.2f}, kv={(kv or 0.00125):.5f})")


# ---------------------------------------------------------------- 3. lazo cerrado
def lazo(objetivos, suelo, csv_path, si=False):
    """objetivos: lista de (izq_mm_s, der_mm_s, segundos)."""
    from wacli.core.drive import Drive
    if suelo:
        dist = sum(abs(l + r) / 2 * s for l, r, s in objetivos) / 1000
        confirmar(f"Robot EN EL SUELO: recorrerá hasta ~{dist:.1f} m. ¿Hay sitio libre delante y detrás?", si)
    else:
        confirmar("Ruedas EN EL AIRE. ¿Seguir?", si)
    filas = []
    t0 = time.monotonic()

    def registrar(st):
        filas.append([round(time.monotonic() - t0, 3)] + [
            x for k in ("izq", "der")
            for x in (round(st[k]["v_ref"], 1), round(st[k]["v"], 1), round(st[k]["u"], 3), st[k]["state"])])

    print(f"{'t':>5} | {'IZQ ref':>7} {'v':>6} {'PWM':>5} {'estado':8} | {'DER ref':>7} {'v':>6} {'PWM':>5} {'estado':8}")
    with Drive(CFG) as robot:
        robot.on_cycle = registrar
        try:
            for izq, der, seg in objetivos:
                fin = time.monotonic() + seg
                while time.monotonic() < fin:
                    robot.set_wheel_speeds(izq, der)          # refrescar < 0,5 s (watchdog)
                    st = robot.status()
                    L, R = st["izq"], st["der"]
                    aviso = "  (mín.)" if (L["limited"] or R["limited"]) else ""
                    print(f"{time.monotonic() - t0:5.1f} | {L['v_ref']:7.0f} {L['v']:6.0f} {L['u']:5.2f} {L['state']:8} | "
                          f"{R['v_ref']:7.0f} {R['v']:6.0f} {R['u']:5.2f} {R['state']:8}{aviso}")
                    if st["fault"]:
                        print(f"\nFALLO: {st['fault']} -> motores parados.")
                        if st["fault"] == "DIRECCION":
                            print("Una rueda gira al revés de lo mandado: ejecuta 'sentido'.")
                        else:
                            print("Una rueda no se mueve con PWM alto: ¿bloqueada, sin pilas o cable suelto?")
                        return
                    time.sleep(0.1)
            robot.stop()
            time.sleep(1.0)
        except KeyboardInterrupt:
            robot.emergency_stop()
            print("\nParado.")
        finally:
            if csv_path:
                os.makedirs(os.path.dirname(csv_path), exist_ok=True)
                with open(csv_path, "w", newline="") as f:
                    w = csv.writer(f)
                    w.writerow(["t", "izq_ref", "izq_v", "izq_u", "izq_estado",
                                "der_ref", "der_v", "der_u", "der_estado"])
                    w.writerows(filas)
                print(f"\nTelemetría a {CFG.control.rate_hz:.0f} Hz guardada en {csv_path}")


def _movimiento(a, que):
    from wacli.core.drive import Drive
    from wacli.core.motion import move_straight, turn
    confirmar("Robot EN EL SUELO con sitio libre. ¿Seguir?", a.y)
    ultimo = [-1.0]

    def tick(t, sL, sR, vL, vR, ctrl):
        if t - ultimo[0] >= 0.1:
            ultimo[0] = t
            rumbo = (sR - sL) / CFG.track_mm * 57.2958
            print(f"{t:5.1f} | izq {sL:7.1f} mm ({vL:6.0f}) | der {sR:7.1f} mm ({vR:6.0f}) | "
                  f"avance {(sL + sR) / 2:7.1f} mm | ángulo {rumbo:+6.1f}°")

    with Drive(CFG) as robot:
        try:
            if que == "recto":
                # Por defecto, distancia y velocidad REALES: se pasan a mm de encoder con la escala
                # medida con cinta (cfg.distance_scale). Con --encoder, sin escalar (para recalibrarla:
                # si no, se compararía la escala consigo misma).
                k = 1.0 if a.encoder else (a.escala or CFG.distance_scale)
                if k != 1.0:
                    print(f"Escala de distancia {k:.3f}: {a.mm:.0f} mm reales = {a.mm / k:.0f} mm de encoder, "
                          f"{a.vel:.0f} mm/s reales = {a.vel / k:.0f} de encoder")
                r = move_straight(robot, a.mm / k, a.vel / k, on_tick=tick)
                print(f"\nResultado {r['result']}: avance {r['distance_mm']:.0f} mm de encoder"
                      + (f" = {r['distance_mm'] * k:.0f} mm reales estimados (pedido {a.mm:.0f})" if k != 1.0
                         else f" de {a.mm:.0f}")
                      + f" | izq {r['left_mm']:.0f} der {r['right_mm']:.0f} | desvío de rumbo {r['heading_deg']:+.1f}°")
                if k != 1.0:
                    print(f"Mide con cinta lo recorrido. Si no es {a.mm:.0f} mm, la escala correcta es "
                          f"{k:.3f} × medido / {a.mm:.0f}")
            else:
                r = turn(robot, a.grados, a.vel, on_tick=tick)
                print(f"\nResultado {r['result']}: girado {r['angle_deg']:+.1f}° de {a.grados:+.1f}° "
                      f"(error {r['error_deg']:+.1f}°, intentos {r['steps']})")
        except KeyboardInterrupt:
            robot.emergency_stop()
            print("\nParado.")


def cmd_recto(a):
    _movimiento(a, "recto")


def cmd_girar(a):
    _movimiento(a, "girar")


def _acercar_una(robot, sharps, a, n=None):
    from wacli.core.motion import approach
    ultimo = [-1.0]

    def tick(t, sL, sR, vL, vR, ctrl):
        if t - ultimo[0] >= 0.2:
            ultimo[0] = t
            print(f"    {t:4.1f} s | obstáculo {ctrl.d_cm:5.1f} cm | avance {(sL + sR) / 2:6.1f} mm | "
                  f"vel {(vL + vR) / 2:5.0f} mm/s")
    izq, der = sharps.read_cm()
    print(f"  Sharp al empezar: izq {izq:.1f} cm, der {der:.1f} cm")
    r = approach(robot, sharps, a.objetivo, a.vel, a.max, on_tick=tick,
                 valid_cm=getattr(a, "valido", None))
    print(f"  -> {r['result']}: queda a {r['final_cm']:.1f} cm (izq {r['final_izq_cm']:.1f}, "
          f"der {r['final_der_cm']:.1f}) | avanzó {r['distance_mm']:.0f} mm | rumbo {r['heading_deg']:+.1f}°")
    return r


def cmd_acercar(a):
    from wacli.core.drive import Drive
    from wacli.hal.pi_sharp import SharpPair
    confirmar(f"Robot EN EL SUELO: avanzará hasta {a.objetivo} cm de un obstáculo (máx. {a.max:.0f} mm). ¿Seguir?", a.y)
    sharps = SharpLog(SharpPair(), csv_por_defecto("acercar"))
    if a.ambos:
        sharps.s.enabled = (True, True)
    try:
        with Drive(CFG) as robot:
            sharps.robot = robot
            try:
                _acercar_una(robot, sharps, a)
                sharps.resumen("acercamiento")
            except KeyboardInterrupt:
                robot.emergency_stop()
                print("\nParado.")
    finally:
        sharps.close()


def cmd_lanzadera(a):
    """Ciclo: acercarse a `objetivo` cm -> vuelta de 360° -> media vuelta de 180° -> repetir."""
    import math
    from wacli.core.drive import Drive
    from wacli.core.motion import turn
    from wacli.hal.pi_sharp import SharpPair
    confirmar(f"Robot EN EL SUELO entre dos obstáculos: {a.ciclos} ciclos de acercarse a {a.objetivo} cm, "
              f"girar 360° y 180°. ¿Seguir?", a.y)
    sharps = SharpPair()
    filas = []
    try:
        with Drive(CFG) as robot:
            try:
                for n in range(1, a.ciclos + 1):
                    print(f"\n===== Ciclo {n} =====")
                    r = _acercar_una(robot, sharps, a)
                    if r["result"] not in ("OBJETIVO",):
                        print("  No ha llegado a un obstáculo: paro la secuencia.")
                        filas.append((n, r, None, None))
                        break
                    time.sleep(0.5)
                    g1 = turn(robot, 360, a.vel_giro)
                    print(f"  Giro 360: {g1['result']} {g1['angle_deg']:+.1f}° (intentos {g1['steps']})")
                    if not g1["result"].startswith("OK"):
                        filas.append((n, r, g1, None))
                        break
                    izq, der = sharps.read_cm()
                    print(f"  Tras 360, Sharp: izq {izq:.1f} der {der:.1f} cm (debería ser ~{a.objetivo})")
                    time.sleep(0.3)
                    g2 = turn(robot, 180, a.vel_giro)
                    print(f"  Giro 180: {g2['result']} {g2['angle_deg']:+.1f}° (intentos {g2['steps']})")
                    filas.append((n, r, g1, g2))
                    if not g2["result"].startswith("OK"):
                        break
                    time.sleep(0.5)
            except KeyboardInterrupt:
                robot.emergency_stop()
                print("\nParado.")
    finally:
        sharps.close()

    print("\n================ Resumen ================")
    print(f"{'ciclo':>5} | {'llegada':>9} | {'queda a':>8} | {'rumbo':>6} | {'giro 360':>9} | {'giro 180':>9}")
    for n, r, g1, g2 in filas:
        f = lambda g: f"{g['angle_deg']:+8.1f}°" if g else "      -  "
        print(f"{n:5d} | {r['result']:>9} | {r['final_cm']:6.1f} cm | {r['heading_deg']:+5.1f}° | {f(g1)} | {f(g2)}")
    ok = [r for _, r, _, _ in filas if r["result"] == "OBJETIVO" and not math.isinf(r["final_cm"])]
    if ok:
        errs = [r["final_cm"] - a.objetivo for r in ok]
        print(f"Distancia final: error medio {sum(errs) / len(errs):+.1f} cm, máximo {max(errs, key=abs):+.1f} cm")


def cmd_frenada(a):
    """Mide cuánto avanza el robot desde que se ordena frenar hasta que se para."""
    from wacli.core.drive import Drive
    confirmar("Robot EN EL SUELO: ida y vuelta a 80, 120 y 160 mm/s (~30 cm por tramo). ¿Seguir?", a.y)
    mpc = CFG.mm_per_count
    res = []
    with Drive(CFG) as robot:
        try:
            for v in (80, 120, 160):
                for signo in (1, -1):
                    t0 = time.monotonic()
                    while time.monotonic() - t0 < 1.6:
                        robot.set_wheel_speeds(signo * v, signo * v)
                        time.sleep(0.02)
                    st = robot.status()
                    v_real = (st["izq"]["v"] + st["der"]["v"]) / 2
                    c0 = (robot.encoders[0].count + robot.encoders[1].count) / 2
                    robot.brake(0.15)
                    time.sleep(0.8)
                    dist = abs((robot.encoders[0].count + robot.encoders[1].count) / 2 - c0) * mpc
                    dec = v_real ** 2 / (2 * dist) if dist > 0 else float("inf")
                    res.append((signo * v, v_real, dist, dec))
                    print(f"  pedido {signo * v:+4d} mm/s | real {v_real:+6.0f} mm/s | "
                          f"avanza {dist:5.1f} mm al frenar | deceleración {dec:5.0f} mm/s²")
                    time.sleep(0.4)
        except KeyboardInterrupt:
            robot.emergency_stop()
            print("\nParado.")
            return
    decs = [d for *_, d in res if d != float("inf")]
    if decs:
        print(f"\nDeceleración media de frenada: {sum(decs) / len(decs):.0f} mm/s² "
              f"(ApproachController supone 340)")


def cmd_explorar(a):
    """Avanza hasta un obstáculo, se para del todo, gira 90° a la izquierda y sigue."""
    from wacli.core.drive import Drive
    from wacli.core.motion import explore
    from wacli.hal.pi_sharp import SharpPair
    confirmar(f"Robot EN EL SUELO: avanza hasta {a.objetivo} cm de cada obstáculo y gira "
              f"{a.giro:+.0f}° ({a.obstaculos} obstáculos, máx. {a.max:.0f} mm por tramo). ¿Seguir?", a.y)

    sharps = SharpLog(SharpPair(), csv_por_defecto("explorar"))
    if a.ambos:
        sharps.s.enabled = (True, True)

    def ev(e):
        if e["tipo"] == "avance":
            print(f"[{e['n']}] avance: {e['result']} | queda a {e['final_cm']:.1f} cm "
                  f"(izq {e['final_izq_cm']:.1f}, der {e['final_der_cm']:.1f}) | "
                  f"{e['distance_mm']:.0f} mm | rumbo {e['heading_deg']:+.1f}° | "
                  f"ruedas quietas: {'sí' if e['quieto'] else 'NO'}")
            if e["result"] == "OBJETIVO":
                print(f"      comprobación parado: {e['estatico_vistos']}/10 lecturas ven algo, "
                      f"mediana {e['estatico_cm']:.1f} cm -> "
                      f"{'OBSTÁCULO REAL, giro' if e['confirmado'] else 'FALSA ALARMA, sigo avanzando'}")
            sharps.resumen(f"tramo {e['n']}")
        else:
            print(f"[{e['n']}] giro:   {e['result']} | {e['angle_deg']:+.1f}° "
                  f"(error {e['error_deg']:+.1f}°, intentos {e['tries']}) | "
                  f"ruedas quietas: {'sí' if e['quieto'] else 'NO'}")
            sharps.resumen(None)          # descarta lo leído durante el giro

    try:
        with Drive(CFG) as robot:
            sharps.robot = robot
            try:
                if a.retroceder:
                    from wacli.core.motion import move_straight, wait_stopped
                    move_straight(robot, -a.retroceder, 100.0)
                    wait_stopped(robot)
                explore(robot, sharps, a.objetivo, a.vel, a.giro, a.vel_giro, a.max,
                        a.obstaculos, on_event=ev, valid_cm=a.valido)
            except KeyboardInterrupt:
                robot.emergency_stop()
                print("\nParado.")
    finally:
        sharps.close()
        print(f"Lecturas de los Sharp en {sharps.path}")


class SharpLog:
    """Envuelve SharpPair: cada lectura se guarda en CSV (ADC y cm de los dos sensores +
    avance) y se imprime cada 0,2 s, para ver cuándo lee cada sensor y cuándo no."""

    def __init__(self, sharps, path):
        from wacli.hal.pi_sharp import adc_to_cm
        self.s, self.path, self.conv = sharps, path, adc_to_cm
        os.makedirs(os.path.dirname(path), exist_ok=True)
        self.f = open(path, "w", newline="")
        self.w = csv.writer(self.f)
        self.w.writerow(["t", "avance_mm", "bruto_izq", "bruto_der", "adc_izq", "adc_der",
                         "cm_izq", "cm_der"])
        self.t0, self.t_print, self.robot, self.rows = time.monotonic(), -1.0, None, []

    def reset(self):
        self.s.reset()

    def _avance(self):
        if not self.robot:
            return 0.0
        e = self.robot.encoders
        return (e[0].count + e[1].count) / 2 * CFG.mm_per_count

    def read_cm(self):
        bi, bd = self.s.read_raw()
        ai, ad = self.s.filter((bi, bd))
        ci, cd = self.conv(ai, self.s.tables[0]), self.conv(ad, self.s.tables[1])
        t, av = time.monotonic() - self.t0, self._avance()
        self.w.writerow([f"{t:.3f}", f"{av:.1f}", bi, bd, ai, ad, f"{ci:.1f}", f"{cd:.1f}"])
        self.rows.append((av, ai, ad, ci, cd, bi, bd))
        if t - self.t_print >= 0.2:
            self.t_print = t
            print(f"      {t:5.1f} s | izq bruto {bi:4.0f} filtr {ai:4.0f} {ci:5.1f} cm | "
                  f"der bruto {bd:4.0f} filtr {ad:4.0f} {cd:5.1f} cm")
        return self.s.mask((ci, cd))      # el robot sólo usa los sensores activados

    def resumen(self, titulo):
        rows, self.rows = self.rows, []
        if not titulo or not rows:
            return
        n = len(rows)
        print(f"   Sharp {titulo}: {n} lecturas")
        for nombre, k in (("izq", 3), ("der", 4)):
            ve = [r for r in rows if r[k] != float("inf")]
            primero = f"primera detección a {ve[0][k]:.1f} cm (avance {ve[0][0]:.0f} mm)" if ve else "no vio nada"
            brutos = [r[k + 2] for r in rows]
            caidas = sum(b < 25 for b in brutos)
            print(f"     {nombre}: ve algo el {100 * len(ve) / n:3.0f} % | {primero} | "
                  f"bruto mín {min(brutos):.0f} máx {max(brutos):.0f} | caídas {100 * caidas / n:.0f} %")

    def close(self):
        self.f.close()
        self.s.close()


def csv_por_defecto(nombre):
    base = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "logs")
    return os.path.abspath(os.path.join(base, time.strftime(f"{nombre}_%Y%m%d_%H%M%S.csv")))


def cmd_escalones(a):
    if a.suelo:
        # Ida y vuelta: el robot no se aleja más de ~30 cm del punto de partida
        seq = [(100, 100, 2.0), (0, 0, 1.0), (-100, -100, 2.0), (0, 0, 1.0),
               (200, 200, 1.5), (0, 0, 1.0), (-200, -200, 1.5), (0, 0, 1.0),
               (60, 60, 2.0), (0, 0, 1.0), (-60, -60, 2.0), (0, 0, 1.0)]
    else:
        seq = [(100, 100, 2.5), (200, 200, 2.5), (60, 60, 2.5), (0, 0, 1.5),
               (-120, -120, 2.5), (0, 0, 1.5), (80, 160, 2.5), (0, 0, 1.5)]
    lazo(seq, a.suelo, csv_por_defecto("escalones"), a.y)


def cmd_velocidad(a):
    der = a.izq if a.der is None else a.der
    lazo([(a.izq, der, a.segundos)], a.suelo, csv_por_defecto("velocidad"), a.y)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("encoders", help="diagnóstico: girar las ruedas a mano (no mueve motores)")
    s.add_argument("--segundos", type=float, default=20)
    s.set_defaults(fn=cmd_encoders)
    s = sub.add_parser("sentido", help="comprueba que motor y encoder van en el mismo sentido")
    s.add_argument("--pwm", type=float, default=0.6)
    s.set_defaults(fn=cmd_sentido)
    s = sub.add_parser("identificar", help="mide rozamiento estático/dinámico y pendiente (ruedas en el aire)")
    s.add_argument("--hold", type=float, default=0.6, help="segundos en cada escalón de PWM")
    s.add_argument("--suelo", action="store_true", help="robot en el suelo: mueve las dos ruedas a la vez")
    s.add_argument("--min", type=float, default=0.55, help="PWM inicial en el suelo")
    s.add_argument("--max", type=float, default=0.85, help="PWM máximo en el suelo (limita el recorrido)")
    s.set_defaults(fn=cmd_identificar)
    s = sub.add_parser("recto", help="avanza MM milímetros REALES en línea recta (negativo = atrás)")
    s.add_argument("mm", type=float, help="mm reales (con la escala de distancia de config/suelos.json)")
    s.add_argument("vel", type=float, nargs="?", default=120.0, help="mm/s reales (por defecto 120)")
    s.add_argument("--encoder", action="store_true",
                   help="MM en mm de encoder, sin escala (para volver a medir la escala con cinta)")
    s.add_argument("--escala", type=float, default=None,
                   help="escala de distancia a usar (por defecto la configurada en config.py)")
    s.set_defaults(fn=cmd_recto)
    s = sub.add_parser("girar", help="gira GRADOS sobre sí mismo (+ = izquierda)")
    s.add_argument("grados", type=float)
    s.add_argument("vel", type=float, nargs="?", default=90.0, help="°/s (por defecto 90)")
    s.set_defaults(fn=cmd_girar)
    s = sub.add_parser("frenada", help="mide la distancia de frenado real a 80/120/160 mm/s")
    s.set_defaults(fn=cmd_frenada)
    s = sub.add_parser("acercar", help="avanza recto hasta tener un obstáculo a OBJETIVO cm")
    s.add_argument("--objetivo", type=float, default=8.0)
    s.add_argument("--vel", type=float, default=120.0)
    s.add_argument("--max", type=float, default=450.0, help="mm máximos sin ver nada")
    s.add_argument("--valido", type=float, default=None,
                   help="sólo parar si un sensor confirma el obstáculo a < VALIDO cm (3 lecturas)")
    s.add_argument("--ambos", action="store_true", help="usar también el Sharp derecho")
    s.set_defaults(fn=cmd_acercar)
    s = sub.add_parser("lanzadera", help="acercarse -> girar 360 -> girar 180 -> repetir")
    s.add_argument("--objetivo", type=float, default=8.0)
    s.add_argument("--vel", type=float, default=120.0)
    s.add_argument("--vel-giro", dest="vel_giro", type=float, default=90.0)
    s.add_argument("--max", type=float, default=450.0, help="mm máximos sin ver nada")
    s.add_argument("--ciclos", type=int, default=4)
    s.set_defaults(fn=cmd_lanzadera)
    s = sub.add_parser("explorar", help="avanza hasta un obstáculo, gira 90° a la izquierda y sigue")
    s.add_argument("--objetivo", type=float, default=8.0)
    s.add_argument("--vel", type=float, default=250.0, help="mm/s sin obstáculo")
    s.add_argument("--giro", type=float, default=90.0, help="grados (+ = izquierda)")
    s.add_argument("--vel-giro", dest="vel_giro", type=float, default=60.0)
    s.add_argument("--max", type=float, default=1500.0, help="mm máximos sin ver nada")
    s.add_argument("--obstaculos", type=int, default=4)
    s.add_argument("--retroceder", type=float, default=0.0, help="mm hacia atrás antes de empezar")
    s.add_argument("--valido", type=float, default=None,
                   help="sólo parar si un sensor confirma el obstáculo a < VALIDO cm (3 lecturas)")
    s.add_argument("--ambos", action="store_true", help="usar también el Sharp derecho")
    s.set_defaults(fn=cmd_explorar)
    s = sub.add_parser("marcha", help="suelo: rozamiento en marcha (empujón + PWM fijo, ida y vuelta)")
    s.add_argument("--min", type=float, default=0.35)
    s.add_argument("--max", type=float, default=0.75)
    s.add_argument("--kick", type=float, default=0.85, help="PWM del empujón para despegar")
    s.add_argument("--t-kick", dest="t_kick", type=float, default=0.25)
    s.add_argument("--hold", type=float, default=1.2, help="segundos con el PWM fijo")
    s.set_defaults(fn=cmd_marcha)
    s = sub.add_parser("escalones", help="lazo cerrado: serie de velocidades")
    s.add_argument("--suelo", action="store_true")
    s.set_defaults(fn=cmd_escalones)
    s = sub.add_parser("velocidad", help="lazo cerrado: velocidad fija en mm/s")
    s.add_argument("izq", type=float)
    s.add_argument("der", type=float, nargs="?")
    s.add_argument("--segundos", type=float, default=3600)
    s.add_argument("--suelo", action="store_true")
    s.set_defaults(fn=cmd_velocidad)
    for sp in sub.choices.values():
        sp.add_argument("-y", action="store_true", help="no pedir confirmación")
    a = p.parse_args()
    a.fn(a)


if __name__ == "__main__":
    main()
