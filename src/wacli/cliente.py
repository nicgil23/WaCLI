"""Cliente del robot: un único programa con menú en terminal y botones físicos.

    python3 ~/WaCLI/scripts/cliente.py

Lanza los programas de siempre (scripts/*.py) como SUBPROCESOS, de uno en uno:

    SW1 (B24)  sigue líneas: pregunta perfil y suelo
    SW2 (B4)   tesoro con la normativa: pregunta perfil, suelo, casa y tesoro
    SW3 (B6)   PARA lo que esté en marcha, cancela una pregunta o DESARMA, y vuelve al menú

SALIDA ARMADA (normativa: la salida se da con un pulsador de la Bee o retirando la mano): el
sigue líneas y los tesoros preguntan sus datos por consola (perfil -> suelo -> casa/posiciones;
cada dato recibido = destello de los tres LEDs) y, con el último, el robot queda ARMADO (tres
destellos y LEDs apagados). Sólo SW1 o SW2 dan la salida, AL INSTANTE (da igual cuál: ya
sabe qué va a hacer); la terminal no puede darla. SW3 desarma.

Parar = SIGINT al proceso (lo mismo que Ctrl+C): cada programa suelta los motores al salir.
Además, cuando termina cualquier programa, el cliente pone los motores en rueda libre (red de
seguridad). Ctrl+C en el cliente también para el programa en marcha; en el menú, sale.

LEDs (L1 B19, L2 B25, L3 B18), ver pi_leds.Leds.aviso_*:
    latido de L3            en el menú, esperando
    destello corto          botón registrado (L1/L2/L3 según el botón)
    los tres, una vez       dato recibido
    los tres, tres veces    ARMADO (después, apagados hasta SW1/SW2)
    cuenta atrás            va a empezar algo que NO mueve el robot
    sirena (L2 + L1/L3)     ¡el robot se va a MOVER!
    tres parpadeos          se ha parado un proceso (botón 3)
    carrera L3 -> L1        un proceso ha terminado solo
Mientras corre un programa que usa los LEDs (el tesoro), el cliente los suelta.

Las respuestas (casa, tesoro, suelo...) se guardan en ~/WaCLI/cliente.json y se ofrecen la
siguiente vez (Enter = repetir), para no reescribirlas entre mangas.

Este módulo no toca el hardware directamente: botones, LEDs, terminal y lanzamiento de
procesos se le pasan desde scripts/cliente.py (y en los tests, sustitutos).
"""
import json
import os
import queue
import shlex
import signal
import sys
import threading
import time
from dataclasses import dataclass, field

from wacli.estilo import Estilo

BOTONES = {1: 24, 2: 4, 3: 6}          # nº de botón -> pin BCM (activos a nivel bajo, pull-up externo)
FIN_ENTRADA = "\x04"                   # la terminal se ha cerrado (Ctrl+D, fin de un pipe)
CASAS = (1, 2, 3, 4)


# ---------------------------------------------------------------------- definición del menú
@dataclass
class Pregunta:
    clave: str
    texto: str
    convertir: object                   # str -> valor (lanza ValueError si no vale)
    defecto: object = None              # cfg -> valor por defecto (None = sin defecto)
    mostrar: object = str               # valor -> texto
    opciones: object = None             # () -> [nombres]: SELECTOR (se lee cada vez que se pregunta)
    nuevo: bool = False                 # con selector: admite también un nombre que no esté
    detalle: object = None              # con selector: nombre -> descripción (una opción por línea)


@dataclass
class Accion:
    titulo: str
    comando: object = None              # (resp, cfg) -> [args] de un script, o None
    interna: object = None              # (cliente, resp) -> None: acción del propio cliente
    mueve: bool = False                 # el robot (o sus ruedas) se va a mover
    usa_leds: bool = False              # el programa usa los LEDs: el cliente los suelta
    interactivo: bool = False           # el programa pregunta por teclado
    preguntas: list = field(default_factory=list)
    guardar: object = None              # (resp, cfg) -> None: recordar respuestas
    nota: str = ""                      # aviso que se muestra antes de empezar
    armada: bool = False                # SALIDA ARMADA: tras los datos espera a SW1/SW2 para salir
    al_terminar: object = None          # (cliente) -> None: p. ej. el resumen del recorrido


@dataclass
class Menu:
    titulo: str
    opciones: list                      # [(tecla, texto, Accion | Menu)]


def _casa(txt):
    v = int(txt)
    if v not in CASAS:
        raise ValueError("la casa es 1, 2, 3 o 4")
    return v


def _xy(txt):
    partes = txt.replace(",", " ").split()
    if len(partes) != 2:
        raise ValueError("escribe X e Y en cm, p. ej. 150 165")
    x, y = (float(p) for p in partes)
    if not (0 <= x <= 300 and 0 <= y <= 300):
        raise ValueError("fuera de la arena de 300 x 300 cm")
    return [x, y]


def _texto(txt):
    return txt.strip()


def _sin_suelo(args):
    """Quita '--suelo X' de unos argumentos (el suelo se elige con el selector)."""
    out, i = [], 0
    while i < len(args):
        if args[i] == "--suelo":
            i += 2
            continue
        if args[i].startswith("--suelo="):
            i += 1
            continue
        out.append(args[i])
        i += 1
    return out


# La salida la da el cliente (armada): el tesoro arranca nada más lanzarse. Va AL FINAL para
# mandar sobre unos "argumentos extra" con --arranque boton, que intentaría reservar un pulsador
# que ya tiene el cliente (GPIO busy).
ARRANQUE = ["--arranque", "ya"]


def _numero(txt):
    return float(txt.replace(",", "."))




def construir_menu(py, scripts, leer_suelos, leer_perfiles=None, guardar_perfiles=None, logs=None):
    """Árbol de menús.

    py = intérprete; scripts = carpeta de scripts; leer_suelos() = nombres de suelos.json y
    leer_perfiles() = contenido de perfiles.json, leídos EN EL MOMENTO de preguntar (lo recién
    calibrado o editado aparece sin reiniciar); guardar_perfiles(datos) los escribe; logs =
    carpeta de los CSV (para el resumen del último recorrido).

    Orden de las preguntas: PERFIL -> SUELO -> datos (casa, tesoro...). El sigue líneas y los
    tesoros quedan ARMADOS al final: salen sólo con SW1 o SW2."""
    leer_perfiles = leer_perfiles or (lambda: {})

    def s(nombre, *args):
        return [py, "-u", os.path.join(scripts, nombre), *args]

    def extra(cfg, clave):
        return shlex.split(cfg.get(clave, "") or "")

    # ------------------------------------------------------------------ perfiles
    def perfiles(prog):
        return leer_perfiles().get(prog, {}).get("perfiles", {})

    def parametros(prog):
        return leer_perfiles().get(prog, {}).get("parametros", {})

    def fmt(v):
        return f"{v:g}" if isinstance(v, (int, float)) else str(v)

    def args_perfil(prog, nombre):
        a = perfiles(prog).get(nombre, {}).get("args", {})
        return [x for k, v in a.items() for x in (k, fmt(v))]

    def detalle_perfil(prog):
        def detalle(nombre):
            p = perfiles(prog).get(nombre, {})
            valores = " ".join(f"{k.lstrip('-')} {fmt(v)}" for k, v in p.get("args", {}).items())
            return f"{p.get('desc', '')}\n{'':19s}{valores}"
        return detalle

    def pregunta_perfil(prog):
        return Pregunta("perfil", "Perfil: número o nombre", _texto, lambda c: c.get(f"perfil_{prog}"),
                        opciones=lambda: sorted(perfiles(prog)), detalle=detalle_perfil(prog))

    def pregunta_suelo(nuevo=False):
        texto = ("Suelo: número de la lista o un nombre NUEVO para calibrarlo" if nuevo
                 else "Suelo: número o nombre de la lista")
        return Pregunta("suelo", texto, _texto, lambda c: c.get("suelo"), opciones=leer_suelos, nuevo=nuevo)

    def resumen(cli):
        if logs:
            from wacli.resumen import resumir, ultimo_csv
            cli.salida(resumir(ultimo_csv(logs)))

    def guardar_comun(prog):
        def guardar(resp, cfg):
            cfg[f"perfil_{prog}"] = resp["perfil"]
            cfg["suelo"] = resp["suelo"]
            for clave in ("casa", "tesoro"):
                if clave in resp:
                    cfg[clave] = resp[clave]
            if "args" in resp:
                cfg["libre"] = " ".join(_sin_suelo(shlex.split(resp["args"])))
        return guardar

    # ------------------------------------------------------------------ programas (armados)
    sigue = Accion(
        "Sigue líneas",
        comando=lambda r, c: (s("sigue_lineas.py", "--suelo", r["suelo"]) + args_perfil("sigue_lineas", r["perfil"])
                              + extra(c, "extra_sigue")),
        mueve=True, armada=True,
        preguntas=[pregunta_perfil("sigue_lineas"), pregunta_suelo()],
        guardar=guardar_comun("sigue_lineas"),
        nota="Robot con los sensores centrados sobre la línea de salida. Para: SW3.")
    tesoro_normativa = Accion(
        "Tesoro (normativa: arena 300 x 300, casas de la profe)",
        comando=lambda r, c: (s("tesoro.py", "normativa", str(r["casa"]), r["suelo"],
                                f"{r['tesoro'][0]:g}", f"{r['tesoro'][1]:g}")
                              + args_perfil("tesoro", r["perfil"]) + _sin_suelo(extra(c, "extra_tesoro")) + ARRANQUE),
        mueve=True, usa_leds=True, armada=True,
        preguntas=[pregunta_perfil("tesoro"), pregunta_suelo(),
                   Pregunta("casa", "Casa de salida (1-4)", _casa, lambda c: c.get("casa")),
                   Pregunta("tesoro", "Tesoro X Y (cm)", _xy, lambda c: c.get("tesoro"),
                            mostrar=lambda v: f"{v[0]:g} {v[1]:g}")],
        guardar=guardar_comun("tesoro"), al_terminar=resumen,
        nota="El robot debe estar colocado en su casa (centro del robot en el centro de la casa).")
    tesoro_libre = Accion(
        "Tesoro (libre: todo a mano)",
        # perfil antes que lo escrito a mano: lo escrito manda (argparse se queda con el último)
        comando=lambda r, c: (s("tesoro.py", "libre", *args_perfil("tesoro", r["perfil"]),
                                *_sin_suelo(shlex.split(r["args"])), "--suelo", r["suelo"])
                              + _sin_suelo(extra(c, "extra_tesoro")) + ARRANQUE),
        mueve=True, usa_leds=True, armada=True,
        preguntas=[pregunta_perfil("tesoro"), pregunta_suelo(),
                   Pregunta("args", "Arena, salida, tesoro y destino (p. ej. --arena 187,187 --salida 18,18,0 "
                            "--tesoro 121,99 --destino 169,169)", _texto, lambda c: c.get("libre"))],
        guardar=guardar_comun("tesoro"), al_terminar=resumen)

    # ------------------------------------------------------------------ calibración
    calibrar = Menu("Calibración", [
        ("1", "Giros: vía efectiva de un suelo (4 giros de 90° a cada lado)",
         Accion("Calibrar giros", comando=lambda r, c: s("calibrar_giro.py", "--suelo", r["suelo"]),
                mueve=True, interactivo=True,
                preguntas=[pregunta_suelo(nuevo=True)],
                guardar=lambda r, c: c.update(suelo=r["suelo"]),
                nota="Robot en el suelo con ~30 cm libres alrededor. Tras cada vuelta te pregunta los "
                     "GRADOS: + si se pasa, - si se queda corto. Deja ese suelo como ACTUAL en suelos.json.")),
        ("2", "Distancia en recta: avanza 1 m, mides con cinta y guarda la escala del suelo",
         Accion("Calibrar distancia", comando=lambda r, c: s("calibrar_distancia.py", "--suelo", r["suelo"]),
                mueve=True, interactivo=True,
                preguntas=[pregunta_suelo()],
                guardar=lambda r, c: c.update(suelo=r["suelo"]),
                nota="Necesita ~1,2 m libres delante. Marca un punto fijo del robot antes de salir.")),
        ("3", "CNY70: blanco, negro y umbral (no mueve; pregunta por teclado)",
         Accion("Calibrar CNY70", comando=lambda r, c: s("calibrar_cny.py"), interactivo=True)),
        ("4", "Sharp: tabla de distancias (no mueve; pregunta por teclado)",
         Accion("Calibrar Sharp", comando=lambda r, c: s("calibrar_sharp.py"), interactivo=True)),
        ("5", "Pilas NUEVAS: referencia del suelo (sólo justo tras cambiar las pilas)",
         Accion("Referencia de pilas nuevas", comando=lambda r, c: s("test_pilas.py", "--referencia", "--suelo", r["suelo"]),
                mueve=True, preguntas=[pregunta_suelo()],
                guardar=lambda r, c: c.update(suelo=r["suelo"]),
                nota="Robot en el suelo con ~30 cm libres delante y detrás. Mide 2 veces y guarda en ese "
                     "suelo la fuerza y la velocidad máxima con pilas nuevas: la prueba de pilas compara con ella.")),
    ])

    # ------------------------------------------------------------------ pruebas
    pruebas = Menu("Pruebas y sensores", [
        ("1", "Chequeo rápido: ¿se ha caído algo? (no mueve)", Accion("Chequeo rápido", comando=lambda r, c: s("chequeo.py"))),
        ("2", "Resumen del último recorrido del tesoro", Accion("Resumen", interna=lambda cli, r: resumen(cli))),
        ("3", "Pilas: ¿están bien? (compara con las pilas nuevas de ese suelo; ~30 cm)",
         Accion("Test de pilas", comando=lambda r, c: s("test_pilas.py", "--suelo", r["suelo"]), mueve=True,
                preguntas=[pregunta_suelo()], guardar=lambda r, c: c.update(suelo=r["suelo"]))),
        ("4", "Ver CNY70 en directo (SW3 para salir)", Accion("Ver CNY70", comando=lambda r, c: s("ver_cny.py"))),
        ("5", "Sharp parados, 20 s (no mueve)", Accion("Sharp parado", comando=lambda r, c: s("sharp_parado.py"))),
        ("6", "Sharp en marcha: avanza ~60 cm sin frenar",
         Accion("Sharp avanzando", comando=lambda r, c: s("sharp_avanzando.py", "--mm", "400"),
                mueve=True, nota="Camino libre y una pared a ~1 m delante.")),
        ("7", "Encoders: gira las ruedas a mano (no mueve)",
         Accion("Encoders", comando=lambda r, c: s("prueba_velocidad.py", "encoders", "-y"))),
        ("8", "Sentido de motores (ruedas EN EL AIRE)",
         Accion("Sentido de motores", comando=lambda r, c: s("prueba_velocidad.py", "sentido", "-y"),
                mueve=True, nota="Levanta el robot: las ruedas girarán.")),
        ("9", "Girar 360° sobre sí mismo",
         Accion("Girar 360", comando=lambda r, c: s("prueba_velocidad.py", "girar", "360", "-y"), mueve=True)),
        ("10", "Botones y LEDs (prueba del cliente)", Accion("Botones y LEDs", interna=lambda cli, r: cli.probar_botones())),
    ])

    # ------------------------------------------------------------------ ajustes
    def editor(prog):
        def aplicar(cli, r):
            datos = leer_perfiles()
            args = datos[prog]["perfiles"][r["perfil"]].setdefault("args", {})
            antes = args.get(r["param"])
            args[r["param"]] = r["valor"]
            if guardar_perfiles:
                guardar_perfiles(datos)
            cli.salida(f"  Perfil '{r['perfil']}': {r['param']} {fmt(antes) if antes is not None else '-'} "
                       f"-> {fmt(r['valor'])} (guardado en perfiles.json)")
        return Accion(f"Editar perfil ({prog})", interna=aplicar, preguntas=[
            pregunta_perfil(prog),
            Pregunta("param", "Parámetro: número o nombre", _texto, None,
                     opciones=lambda: list(parametros(prog)), detalle=lambda n: parametros(prog).get(n, "")),
            Pregunta("valor", "Valor nuevo", _numero)])

    ajustes = Menu("Ajustes", [
        ("1", "Editar un valor de un perfil del sigue líneas", editor("sigue_lineas")),
        ("2", "Editar un valor de un perfil del tesoro", editor("tesoro")),
        ("3", "Argumentos extra del tesoro (se añaden siempre; p. ej. --t-max 85)",
         Accion("Extra tesoro", interna=lambda cli, r: cli.cfg.update(extra_tesoro=r["extra"]),
                preguntas=[Pregunta("extra", "Argumentos extra (vacío = ninguno; '-' = borrar)", _texto,
                                    lambda c: c.get("extra_tesoro"))])),
        ("4", "Argumentos extra del sigue líneas (se añaden siempre)",
         Accion("Extra sigue líneas", interna=lambda cli, r: cli.cfg.update(extra_sigue=r["extra"]),
                preguntas=[Pregunta("extra", "Argumentos extra (vacío = ninguno; '-' = borrar)", _texto,
                                    lambda c: c.get("extra_sigue"))])),
    ])
    principal = Menu("WaCLI", [
        ("1", "Sigue líneas  [SW1]", sigue),
        ("2", "Tesoro con la normativa  [SW2]", tesoro_normativa),
        ("3", "Tesoro libre (arena y posiciones a mano)", tesoro_libre),
        ("4", "Calibración", calibrar),
        ("5", "Pruebas y sensores", pruebas),
        ("6", "Ajustes", ajustes),
        ("7", "Control libre con las flechas del teclado",
         Accion("Control libre", comando=lambda r, c: s("control_libre.py"), mueve=True, interactivo=True,
                nota="Flechas = mover (mientras las mantienes), 1-5 = velocidad, espacio = parar, X = salir "
                     "(también SW3).")),
        ("8", "Control con el mando de PS5 (desde el PC por wifi)",
         Accion("Control con mando", comando=lambda r, c: s("control_mando.py"), mueve=True,
                nota="En el PC, con el mando por USB: python pc/mando_robot.py   (SW3 = terminar aquí)")),
    ])
    return principal, {1: sigue, 2: tesoro_normativa}


# ---------------------------------------------------------------------- el cliente
class Cliente:
    """Bucle de eventos: botones (cola), líneas de la terminal y el proceso en marcha.

    entrada(timeout) -> línea | None; lanzar(cmd, interactivo) -> objeto tipo Popen;
    leds: pi_leds.Leds o None; abrir_leds() -> Leds nuevos (tras soltarlos para un programa);
    parar_motores() -> None (red de seguridad al acabar un proceso)."""

    def __init__(self, menu, por_boton, entrada, lanzar, leds=None, abrir_leds=None,
                 parar_motores=None, cfg_ruta=None, salida=print, reloj=time.monotonic,
                 estilo=None, info=None):
        """estilo: wacli.estilo.Estilo (colores; por defecto sin color); info() -> texto de estado
        que se enseña bajo el nombre (suelo, versión...)."""
        self.menu_raiz, self.por_boton = menu, por_boton
        self.es = estilo or Estilo(False)
        self.info = info
        self.entrada, self.lanzar = entrada, lanzar
        self.leds, self.abrir_leds = leds, abrir_leds
        self.parar_motores = parar_motores or (lambda: None)
        self.cfg_ruta, self.salida, self.reloj = cfg_ruta, salida, reloj
        self.cfg = self._cargar()
        self.eventos = queue.Queue()
        self.pila = [menu]
        self.pregunta = None            # (accion, respuestas, índice) mientras se pregunta
        self._lista = []                # opciones del selector que se está preguntando
        self.proceso = None             # (accion, Popen)
        self.armado = None              # (accion, respuestas): esperando SW1/SW2 para salir
        self.terminado = False
        self.parado_por_boton = False
        self._leds_lock = threading.Lock()
        self._ultimo_latido = 0.0

    # ------------------------------------------------------------------ configuración
    def _cargar(self):
        if self.cfg_ruta and os.path.exists(self.cfg_ruta):
            try:
                with open(self.cfg_ruta, encoding="utf-8") as f:
                    return json.load(f)
            except (OSError, ValueError):
                pass
        return {}

    def guardar_cfg(self):
        if self.cfg_ruta:
            with open(self.cfg_ruta, "w", encoding="utf-8") as f:
                json.dump(self.cfg, f, indent=2, ensure_ascii=False)

    # ------------------------------------------------------------------ LEDs
    def animar(self, nombre, *args):
        if self.leds is None:
            return
        with self._leds_lock:
            getattr(self.leds, nombre)(*args)

    def _latido(self):
        if self.leds is None or self.proceso or self.pregunta or self.armado:
            return                       # armado: LEDs apagados esperando el botón
        if self.reloj() - self._ultimo_latido >= 2.0 and self._leds_lock.acquire(blocking=False):
            try:
                self.leds.latido()
            finally:
                self._leds_lock.release()
            self._ultimo_latido = self.reloj()

    # ------------------------------------------------------------------ eventos
    def boton(self, n):
        """Llamado desde el hilo de los botones (gpiozero)."""
        self.eventos.put(("boton", n))

    def siguiente_evento(self, timeout=0.1):
        try:
            return self.eventos.get_nowait()
        except queue.Empty:
            pass
        if self.proceso:                 # con un programa en marcha la terminal es suya
            try:
                return self.eventos.get(timeout=timeout)
            except queue.Empty:
                return None
        linea = self.entrada(timeout)
        if linea is not None:
            return ("linea", linea)
        try:
            return self.eventos.get_nowait()
        except queue.Empty:
            return None

    def paso(self, timeout=0.1):
        """Un ciclo del bucle principal (público para los tests)."""
        if self.proceso:
            self._vigilar()
        ev = self.siguiente_evento(timeout)
        if ev is None:
            self._latido()
            return
        tipo, valor = ev
        if tipo == "boton":
            self._boton(valor)
        elif tipo == "linea":
            self._linea(valor)

    def ejecutar(self):
        self.mostrar_menu()
        while not self.terminado:
            self.paso()

    # ------------------------------------------------------------------ botones
    def _boton(self, n):
        if self.armado:
            accion, resp = self.armado
            self.armado = None
            if n == 3:
                self.animar("aviso_parada")
                self.salida("\n  " + self.es("(SW3) desarmado: no sale.", "amarillo", "negrita"))
                self.mostrar_menu()
            else:
                # ¡SALIDA! Al instante, sin animación: a la señal del juez (salida simultánea)
                self.salida("\n  " + self.es(f"(SW{n}) ¡SALIDA!", "verde", "negrita", "inverso")
                            + "  " + self.es(accion.titulo, "negrita"))
                self._lanzar(accion, resp, aviso=False)
            return
        self.animar("aviso_boton", n)
        if n == 3:
            if self.proceso:
                self.parar_proceso(por_boton=True)
            elif self.pregunta:
                self.salida("\n  " + self.es("(botón 3) cancelado.", "amarillo"))
                self.pregunta = None
                self.mostrar_menu()
            else:
                self.salida("(botón 3) no hay nada en marcha.")
            return
        if self.proceso or self.pregunta:
            self.salida(f"(botón {n}) ya hay algo en marcha: botón 3 para pararlo.")
            return
        accion = self.por_boton.get(n)
        if accion:
            self.salida(f"\n  {self.es(f'(botón {n})', 'cian')} {self.es(accion.titulo, 'negrita')}")
            self.empezar(accion)

    # ------------------------------------------------------------------ terminal
    def _linea(self, linea):
        if linea == FIN_ENTRADA:        # sin terminal: cancelar lo pendiente y salir (sin bucles)
            if self.pregunta:
                self.salida("\n(fin de la entrada) pregunta cancelada.")
                self.pregunta = None
            self.terminado = True
            return
        linea = linea.strip()
        if self.armado:                 # la terminal NO da la salida: sólo SW1/SW2 (o SW3 cancela)
            self.salida("  " + self.es("ARMADO: la salida sólo se da con SW1 o SW2; SW3 desarma.", "verde"))
            return
        if self.pregunta:
            self._responder(linea)
            return
        menu = self.pila[-1]
        if linea in ("0", "q"):
            if len(self.pila) > 1:
                self.pila.pop()
                self.mostrar_menu()
            else:
                self.terminado = True
            return
        if linea == "":
            self.mostrar_menu()
            return
        for tecla, _, destino in menu.opciones:
            if linea == tecla:
                if isinstance(destino, Menu):
                    self.pila.append(destino)
                    self.mostrar_menu()
                else:
                    self.empezar(destino)
                return
        self.salida("  " + self.es(f"Opción '{linea}' no válida.", "rojo"))
        self.mostrar_menu()

    def mostrar_menu(self):
        es = self.es
        menu = self.pila[-1]
        principal = len(self.pila) == 1
        lineas = [""]
        if principal:
            lineas += [""] + es.nombre() + [""]
            sub = "robot de competición · Raspberry Pi + Bee 2.0"
            if self.info:
                try:
                    sub += " · " + self.info()
                except Exception:        # el estado es sólo informativo
                    pass
            lineas.append("    " + es(sub, "gris"))
            lineas.append("")
        ruta = es(" › ", "gris").join(es(m.titulo, "negrita", "cian") if k == len(self.pila) - 1
                                      else es(m.titulo, "cian") for k, m in enumerate(self.pila))
        lineas += [es.linea(), "   " + ruta, es.linea(), ""]
        for tecla, texto, _ in menu.opciones:
            lineas.append(f"     {es(tecla.rjust(2), 'amarillo', 'negrita')}   {texto}")
            lineas.append("")
        lineas.append(f"     {es(' 0', 'amarillo', 'negrita')}   " + es("Volver" if not principal else "Salir", "gris"))
        lineas.append("")
        lineas.append(es.linea())
        lineas.append("   " + "     ".join(f"{es(b, 'inverso', 'negrita')} {t}" for b, t in
                                           (("SW1", "sigue líneas"), ("SW2", "tesoro"), ("SW3", "parar / cancelar"))))
        lineas.append("")
        self.salida("\n".join(lineas))
        self._prompt("  " + es("›", "cian", "negrita") + " ")

    def _prompt(self, texto):
        self.salida(texto, end="", flush=True) if self.salida is print else self.salida(texto)

    # ------------------------------------------------------------------ preguntas
    def empezar(self, accion):
        if accion.preguntas:
            self.pregunta = (accion, {}, 0)
            self._preguntar()
        else:
            self._lanzar(accion, {})

    def _preguntar(self):
        accion, resp, i = self.pregunta
        p = accion.preguntas[i]
        d = p.defecto(self.cfg) if p.defecto else None
        if p.opciones:
            # Selector: la lista se lee AHORA (p. ej. suelos.json tras una calibración)
            self._lista = list(p.opciones())
            if d not in self._lista and not p.nuevo:
                d = None
            self.salida("")
            if self._lista and p.detalle:
                for k, n in enumerate(self._lista, 1):
                    det = p.detalle(n).split("\n")
                    self.salida(f"  {self.es(f'{k}.', 'amarillo', 'negrita')} {self.es(f'{n:14s}', 'negrita')} {det[0]}"
                                + "".join("\n" + self.es(x, "gris") for x in det[1:]))
            elif self._lista:
                self.salida("  " + "   ".join(f"{self.es(f'{k}.', 'amarillo', 'negrita')} {n}"
                                              for k, n in enumerate(self._lista, 1)))
            else:
                self.salida("  " + self.es("(la lista está vacía)", "gris"))
        extra = f" [{self.es(str(p.mostrar(d)), 'verde')}]" if d not in (None, "") else ""
        self._prompt(f"\n  {self.es(p.texto, 'negrita')}{extra} {self.es('(botón 3 = cancelar)', 'gris')}: ")

    def _responder(self, linea):
        accion, resp, i = self.pregunta
        p = accion.preguntas[i]
        d = p.defecto(self.cfg) if p.defecto else None
        if p.opciones:
            valor = self._elegir(p, linea.strip(), d)
            if valor is None:
                self._preguntar()
                return
        elif linea == "" and d not in (None, ""):
            valor = d
        elif linea == "-" and p.convertir is _texto:
            valor = ""
        else:
            try:
                valor = p.convertir(linea)
            except ValueError as e:
                self.salida("  " + self.es(f"No vale: {e}.", "rojo"))
                self._preguntar()
                return
        resp[p.clave] = valor
        self.animar("aviso_dato")       # dato recibido: los tres LEDs se encienden y se apagan
        if i + 1 < len(accion.preguntas):
            self.pregunta = (accion, resp, i + 1)
            self._preguntar()
            return
        self.pregunta = None
        if accion.armada:
            self._armar(accion, resp)
        else:
            self._lanzar(accion, resp)

    def _armar(self, accion, resp):
        """Todos los datos: queda ARMADO. La salida sólo la dan SW1 o SW2 (da igual cuál)."""
        if accion.guardar:
            accion.guardar(resp, self.cfg)
            self.guardar_cfg()
        self.armado = (accion, resp)
        cmd = accion.comando(resp, self.cfg)
        es = self.es
        caja = [es("ARMADO", "verde", "negrita", "inverso") + "  " + es(accion.titulo, "negrita"), "",
                es(" ".join([os.path.basename(cmd[2])] + list(cmd[3:])), "gris")]
        if accion.nota:
            caja += ["", accion.nota]
        caja += ["", es("Esperando la SALIDA: SW1 o SW2", "verde", "negrita") + "      " + es("SW3 desarma", "amarillo")]
        self.salida("\n" + "\n".join(es.caja(caja)) + "\n")
        self.animar("aviso_armado")     # pum, pum, pum y apagados

    def _elegir(self, p, txt, defecto):
        """Respuesta a un selector: número de la lista, nombre de la lista, Enter (= el de
        antes, si sigue en la lista) o, si p.nuevo, un nombre nuevo. None si no vale."""
        lista = self._lista
        if txt == "":
            if defecto in lista or (p.nuevo and defecto):
                return defecto
            if not lista and not p.nuevo:
                return ""                # lista vacía: nada que elegir
            self.salida("  " + self.es("Elige uno de la lista.", "amarillo"))
            return None
        if txt.isdigit() and 1 <= int(txt) <= len(lista):
            return lista[int(txt) - 1]
        if txt in lista:
            return txt
        if p.nuevo and txt.replace("_", "").replace("-", "").isalnum():
            return txt
        self.salida("  " + self.es(f"No vale: '{txt}' no está en la lista" + (
            " (para uno nuevo: letras, números, _ o -)." if p.nuevo else "."), "rojo"))
        return None

    # ------------------------------------------------------------------ procesos
    def _lanzar(self, accion, resp, aviso=True):
        """aviso=False: salida armada (sale al instante, sin animación previa)."""
        if accion.guardar and aviso:
            accion.guardar(resp, self.cfg)
            self.guardar_cfg()
        if accion.interna:
            self.animar("aviso_inicio")
            accion.interna(self, resp)
            self.guardar_cfg()
            self.mostrar_menu()
            return
        cmd = accion.comando(resp, self.cfg)
        if aviso:
            self.salida("")
            if accion.nota:
                self.salida(f"  {accion.nota}")
            mover = self.es("¡El robot se va a MOVER!", "rojo", "negrita") + "  " if accion.mueve else ""
            self.salida(f"  {mover}{self.es('Lanzo:', 'cian')} {self.es(' '.join(cmd[2:]), 'gris')}")
            self.salida(self.es.linea() + "\n")
            self.animar("aviso_movimiento" if accion.mueve else "aviso_inicio")
        if accion.usa_leds and self.leds is not None:
            with self._leds_lock:
                self.leds.close()
            self.leds = None
        self.parado_por_boton = False
        self.proceso = (accion, self.lanzar(cmd, accion.interactivo))

    def _vigilar(self):
        accion, p = self.proceso
        codigo = p.poll()
        if codigo is None:
            return
        self._terminado(accion, codigo)

    def parar_proceso(self, por_boton=False):
        accion, p = self.proceso
        self.salida("\n  " + self.es(f"(parando '{accion.titulo}'...)", "amarillo"))
        self.parado_por_boton = por_boton
        for sig, espera in ((signal.SIGINT, 4.0), (signal.SIGTERM, 2.0)):
            if p.poll() is not None:
                break
            try:
                p.send_signal(sig)
            except (ProcessLookupError, OSError):
                break
            try:
                p.wait(timeout=espera)
            except Exception:            # subprocess.TimeoutExpired
                continue
        if p.poll() is None:
            p.kill()
            p.wait()
        self._terminado(accion, p.poll())

    def _terminado(self, accion, codigo):
        self.proceso = None
        self.parar_motores()
        if accion.usa_leds and self.leds is None and self.abrir_leds:
            self.leds = self.abrir_leds()
        if self.parado_por_boton:
            self.animar("aviso_parada")
            self.salida("\n" + self.es.linea() + "\n  " + self.es(f"'{accion.titulo}' parado (botón 3).", "amarillo", "negrita"))
        else:
            self.animar("aviso_fin")
            estado = "terminado" if codigo == 0 else f"terminado con código {codigo}"
            self.salida("\n" + self.es.linea() + "\n  " + self.es(f"'{accion.titulo}' {estado}.",
                                                                    "verde" if codigo == 0 else "rojo", "negrita"))
        self.parado_por_boton = False
        if accion.al_terminar:
            try:
                accion.al_terminar(self)
            except Exception as e:      # un resumen que falla no debe tumbar el cliente
                self.salida(f"  (no he podido hacer el resumen: {e})")
        self.mostrar_menu()

    # ------------------------------------------------------------------ acciones internas
    def probar_botones(self, segundos=15.0):
        self.salida(f"Pulsa los botones durante {segundos:.0f} s (se ven aquí y en los LEDs)...")
        fin = self.reloj() + segundos
        while self.reloj() < fin:
            try:
                tipo, n = self.eventos.get(timeout=0.1)
            except queue.Empty:
                continue
            if tipo == "boton":
                self.salida(f"  botón {n} (B{BOTONES[n]})")
                self.animar("aviso_boton", n)
        for nombre in ("aviso_inicio", "aviso_movimiento", "aviso_parada", "aviso_fin"):
            self.salida(f"  animación: {nombre}")
            self.animar(nombre)

    def estado_raspberry(self):
        import subprocess
        for args in (["vcgencmd", "get_throttled"], ["vcgencmd", "measure_temp"], ["vcgencmd", "measure_volts", "core"]):
            try:
                out = subprocess.run(args, capture_output=True, text=True, timeout=3).stdout.strip()
            except (OSError, subprocess.SubprocessError):
                out = "(no disponible)"
            self.salida(f"  {' '.join(args[1:])}: {out}")
        self.salida("  throttled=0x0 = nunca ha tenido baja tensión desde que se encendió.")


class LectorTerminal:
    """Lee líneas de un descriptor (la terminal) sin bloquear, con su PROPIO búfer.

    No se usa sys.stdin.readline(): si llegan varias líneas a la vez (pegar texto, un pipe),
    Python se queda las siguientes en su búfer interno y select() ya no avisa de ellas
    (2026-12-09: el "8" de "5 8" se quedó escondido y el botón 1 llegó a un menú normal).
    Devuelve una línea, None si no hay ninguna en `timeout` s, o FIN_ENTRADA una vez al
    cerrarse la entrada (después, siempre None)."""

    def __init__(self, fd=None):
        self.fd = sys.stdin.fileno() if fd is None else fd
        self.buf = b""
        self.lineas = []
        self.fin = False
        self.fin_avisado = False

    def __call__(self, timeout):
        import select
        if self.lineas:
            return self.lineas.pop(0)
        if self.fin:
            if not self.fin_avisado:
                self.fin_avisado = True
                return FIN_ENTRADA
            return None
        listo, _, _ = select.select([self.fd], [], [], timeout)
        if not listo:
            return None
        datos = os.read(self.fd, 4096)
        if not datos:
            self.fin = True
            if self.buf:
                self.lineas.append(self.buf.decode("utf-8", "replace"))
                self.buf = b""
            return self(0)
        self.buf += datos
        *completas, self.buf = self.buf.split(b"\n")
        self.lineas += [c.decode("utf-8", "replace") for c in completas]
        return self.lineas.pop(0) if self.lineas else None
