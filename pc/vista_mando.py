"""Pantalla del control con mando (sólo dibujo; no lee el mando ni habla con el robot).

pantalla(es, entrada, orden, estado, conectado, ...) -> lista de líneas para redibujar la terminal
entera ~10 veces por segundo (cursor arriba + líneas; sin parpadeo).
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
from wacli.estilo import ajustar  # noqa: E402
from wacli.mando import NIVELES  # noqa: E402

ANCHO = 74


def _boton(es, simbolo, pulsado, tono):
    """Un botón del mando: encendido (color inverso) si está pulsado."""
    if not es.color:                                      # sin color: corchetes = pulsado
        return f"[{simbolo}]" if pulsado else f" {simbolo} "
    return es(f" {simbolo} ", tono, "negrita", "inverso") if pulsado else es(f" {simbolo} ", "gris")


def _gatillo(es, nombre, valor, tono):
    pct = f"{valor * 100:3.0f} %"
    return f"{es(nombre, 'negrita', tono) if valor > 0.04 else es(nombre, 'gris')} {es.barra(valor, 10, tono)} {pct}"


def _stick(es, lx, activo):
    """Pista del stick: punto en su posición (de -1 a +1)."""
    n = 21
    k = round((max(-1.0, min(1.0, lx)) + 1) / 2 * (n - 1))
    pista = "".join("●" if i == k else ("┼" if i == n // 2 else "─") for i in range(n))
    tono = "cian" if abs(lx) > 0.10 else "gris"
    return es("◄", "gris") + es(pista, tono, "negrita" if activo else "tenue") + es("►", "gris") + f" {lx:+.2f}"


def dibujo_mando(es, e, crudo):
    """Dibujo del mando con lo que se está tocando. crudo: (r2, l2, lx, l1, r1, triangulo, opciones, cruz)."""
    r2, l2, lx, l1, r1, tri, opt, cruz = crudo
    sang = "   "
    lin = []
    lin.append(sang + "  " + ajustar(_gatillo(es, "L2", l2, "amarillo"), 34) + _gatillo(es, "R2", r2, "verde"))
    lin.append(sang + "  " + ajustar(_boton(es, "L1", l1, "cian"), 34) + _boton(es, "R1", r1, "cian"))
    marco = lambda t: es(t, "gris")                       # noqa: E731
    lin.append(sang + marco("╭" + "─" * 62 + "╮"))
    fila = lambda izq, der: sang + marco("│") + "  " + ajustar(izq, 34) + ajustar(der, 26) + marco("│")  # noqa: E731
    lin.append(fila(es("stick izquierdo", "gris"), "         " + _boton(es, "△", tri, "verde")))
    lin.append(fila(_stick(es, lx, True), "    " + _boton(es, "□", e.cuadrado, "magenta")
                    + "       " + _boton(es, "○", e.circulo, "rojo")))
    lin.append(fila("", "         " + _boton(es, "×", cruz, "azul")))
    lin.append(fila("", "  " + _boton(es, "OPTIONS", opt, "blanco")))
    lin.append(sang + marco("╰" + "─" * 18 + "╮" + " " * 24 + "╭" + "─" * 18 + "╯"))
    lin.append(sang + marco(" " * 19 + "╰" + "─" * 24 + "╯"))
    return lin


def _rueda(es, nombre, v, vmax):
    """Rueda: velocidad con signo y barra centrada (adelante a la derecha, atrás a la izquierda)."""
    return f"    {nombre:10s} {v / 10:+6.1f} cm/s   {es.barra_signo(v / vmax if vmax else 0, 12)}"


def _sharp(es, nombre, cm, parada):
    if cm is None:
        return f"{nombre} {es('  nada cerca', 'gris')}"
    tono = "rojo" if cm < parada else ("amarillo" if cm < 2.5 * parada else "verde")
    cerca = max(0.0, min(1.0, 1 - (cm - 4) / 36))          # 4 cm = lleno, 40 cm = vacío
    return f"{nombre} {es(f'{cm:5.1f} cm', tono, 'negrita')} {es.barra(cerca, 8, tono)}"


def _cny(es, nombre, valor, umbral):
    if valor is None:
        return f"{nombre} {es('  -', 'gris')}"
    if valor < 10:
        txt, tono = "SIN SEÑAL", "rojo"
    elif umbral is not None and valor < umbral:
        txt, tono = "NEGRO", "magenta"
    else:
        txt, tono = "BLANCO", "blanco"
    return f"{nombre} {valor:5.0f}  {es(txt, tono, 'negrita')}"


def pantalla(es, e, orden, estado, conectado, crudo, robot_nombre, parada_cm=12.0, con_robot=True):
    """Todas las líneas de la pantalla del control con mando (con_robot=False: sólo el mando,
    para probarlo en el PC sin la Raspberry)."""
    vmax = NIVELES[e.nivel]
    lin = [""]
    if con_robot:
        luz = es("● conectado", "verde", "negrita") if conectado else es("● sin respuesta", "rojo", "negrita")
    else:
        luz = es("prueba del mando (sin robot)", "amarillo", "negrita")
    lin.append("   " + es("WaCLI", "cian", "negrita") + es("  ·  control con mando", "gris") + " " * 22 + luz)
    lin.append("   " + es("─" * (ANCHO - 6), "gris"))
    lin.append("")
    lin += dibujo_mando(es, e, crudo)
    lin.append("")

    # ---------------------------------------------------------------- orden
    tonos = {"PARADA": "rojo", "giro": "magenta", "curva": "cian", "recto": "verde", "parado": "gris"}
    lin.append("   " + es("ORDEN ENVIADA", "negrita"))
    lin.append(f"    {'modo':10s} {es(orden.texto, tonos.get(orden.modo, 'blanco'), 'negrita')}")
    lin.append(_rueda(es, "rueda izq", orden.izq, vmax))
    lin.append(_rueda(es, "rueda der", orden.der, vmax))
    lin.append(f"    {'nivel':10s} {es(str(e.nivel), 'amarillo', 'negrita')} de 5  "
               + es("■" * e.nivel, "amarillo") + es("■" * (5 - e.nivel), "gris")
               + f"   máx {vmax / 10:.0f} cm/s      freno por obstáculo "
               + (es("sí", "verde", "negrita") if e.freno else es("NO", "rojo", "negrita")))
    lin.append("")

    # ---------------------------------------------------------------- robot
    if con_robot:
        lin.append("   " + es("ROBOT", "negrita") + es(f"  {robot_nombre}", "gris"))
    if not con_robot:
        lin.append("    " + es("Así se vería la orden que recibe el robot. Para conducirlo: python pc/mando_robot.py",
                               "gris"))
    elif not conectado or not estado:
        lin.append("    " + es("sin respuesta: ¿está lanzado control_mando.py en el robot (cliente, menú 8)?", "rojo"))
        lin.append("    " + es("¿el PC y el robot están en la misma wifi?", "gris"))
        lin += ["", "", ""]
    else:
        txt = estado.get("texto", "")
        tono = "rojo" if ("OBSTÁCULO" in txt or "ATASCO" in txt or "SIN MANDO" in txt) else "blanco"
        lin.append(f"    {'estado':10s} {es(txt, tono, 'negrita')}")
        lin.append(f"    {'posición':10s} x {estado.get('x', 0):+7.1f} cm    y {estado.get('y', 0):+7.1f} cm    "
                   f"θ {estado.get('th', 0):+6.1f}°   " + _brujula(es, estado.get("th", 0)))
        lin.append(f"    {'Sharp':10s} " + ajustar(_sharp(es, "izq", estado.get("izq"), parada_cm), 30)
                   + _sharp(es, "der", estado.get("der"), parada_cm))
        cny, u = estado.get("cny"), estado.get("cny_u") or [None, None]
        if cny:
            lin.append(f"    {'CNY70':10s} " + ajustar(_cny(es, "izq", cny[0], u[0]), 30) + _cny(es, "der", cny[1], u[1]))
        else:
            lin.append(f"    {'CNY70':10s} " + es("el robot no los envía (versión anterior de control_mando.py)", "gris"))
    lin.append("")
    lin.append("   " + es("─" * (ANCHO - 6), "gris"))
    lin.append("   " + es("R2", "verde", "negrita") + " acelerar   " + es("L2", "amarillo", "negrita") + " atrás   "
               + es("stick", "cian", "negrita") + " curva   " + es("□", "magenta", "negrita") + " girar en el sitio   "
               + es("○", "rojo", "negrita") + " parar")
    lin.append("   " + es("L1/R1", "cian", "negrita") + " nivel   " + es("△", "verde", "negrita") + " freno por obstáculo   "
               + es("OPTIONS", "negrita") + " salir")
    return lin


def _brujula(es, th_deg):
    """Flecha hacia donde mira el robot (respecto a como salió: → = rumbo inicial)."""
    flechas = ["→", "↗", "↑", "↖", "←", "↙", "↓", "↘"]
    return es(flechas[round((th_deg % 360) / 45) % 8], "cian", "negrita")


def redibujar(lineas):
    """Texto para pintar la pantalla de una vez desde arriba (cada línea borra su resto)."""
    return "\x1b[H" + "".join(l + "\x1b[K\n" for l in lineas) + "\x1b[J"


def _demo():                                                  # vista previa: python pc/vista_mando.py
    from wacli.estilo import Estilo, color_por_defecto
    from wacli.mando import Entrada, ordenar
    es = Estilo(color_por_defecto())
    e = Entrada(r2=0.62, lx=0.45, nivel=3)
    estado = {"texto": "curva derecha  39 %", "x": 42.3, "y": -7.9, "th": -12.4, "izq": 31.5, "der": None,
              "cny": [612, 74], "cny_u": [393.0, 380.0]}
    print("\n".join(pantalla(es, e, ordenar(e), estado, True, (0.62, 0.0, 0.45, False, True, False, False, False),
                             "raspberrypi.local (192.168.1.82)")))


if __name__ == "__main__":
    _demo()
