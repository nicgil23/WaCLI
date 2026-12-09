"""Estilo de la terminal: colores ANSI, cajas, barras y el nombre del robot en grande.

Sólo formato (no toca hardware). Con color=False todo sale como texto plano (tests, logs,
terminales sin color); los colores se desactivan también con la variable de entorno NO_COLOR.
"""
import os
import re
import sys
import textwrap

_CODIGOS = {
    "negrita": "1", "tenue": "2", "inverso": "7",
    "rojo": "31", "verde": "32", "amarillo": "33", "azul": "34", "magenta": "35", "cian": "36",
    "gris": "90", "blanco": "97",
}
_ANSI = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")

# Letras de 6 filas para el nombre (sólo las que hacen falta)
_LETRAS = {
    "W": ["█     █", "█     █", "█  █  █", "█ █ █ █", "██   ██", "█     █"],
    "a": ["      ", " ████ ", "     █", " █████", "█    █", " █████"],
    "C": [" █████", "█     ", "█     ", "█     ", "█     ", " █████"],
    "L": ["█     ", "█     ", "█     ", "█     ", "█     ", "██████"],
    "I": ["███", " █ ", " █ ", " █ ", " █ ", "███"],
}


def visible(texto):
    """Longitud en pantalla (sin los códigos de color)."""
    return len(_ANSI.sub("", texto))


def ajustar(texto, ancho):
    """Rellena con espacios hasta `ancho` columnas visibles."""
    return texto + " " * max(0, ancho - visible(texto))


def color_por_defecto(flujo=None):
    flujo = flujo or sys.stdout
    if os.environ.get("NO_COLOR"):
        return False
    try:
        tty = flujo.isatty()
    except (AttributeError, ValueError):
        return False
    if tty and os.name == "nt":
        os.system("")                   # activa las secuencias ANSI en la consola de Windows
    return tty


class Estilo:
    def __init__(self, color=False):
        self.color = color

    def __call__(self, texto, *estilos):
        if not self.color or not estilos:
            return texto
        return "\x1b[" + ";".join(_CODIGOS[e] for e in estilos) + "m" + texto + "\x1b[0m"

    # ------------------------------------------------------------------ piezas
    def nombre(self, texto="WaCLI", sangria=4):
        """El nombre en letras grandes (6 filas, cada "píxel" de dos columnas)."""
        filas = ["  ".join("".join(x * 2 for x in _LETRAS[c][k]) for c in texto) for k in range(6)]
        tonos = ("cian", "cian", "azul", "azul", "magenta", "magenta")
        return [" " * sangria + self(f, t, "negrita") for f, t in zip(filas, tonos)]

    def linea(self, ancho=64, sangria=2):
        return " " * sangria + self("─" * ancho, "gris")

    def caja(self, lineas, ancho=66, tono="verde", sangria=2):
        """Recuadro con las líneas dentro (se parten si son más largas que el recuadro)."""
        dentro = ancho - 4
        partidas = []
        for l in lineas:
            if visible(l) <= dentro:
                partidas.append(l)
            else:
                partidas.extend(textwrap.wrap(_ANSI.sub("", l), dentro) or [""])
        pre = " " * sangria
        out = [pre + self("╭" + "─" * (ancho - 2) + "╮", tono)]
        out += [pre + self("│", tono) + " " + ajustar(l, dentro) + " " + self("│", tono) for l in partidas]
        out.append(pre + self("╰" + "─" * (ancho - 2) + "╯", tono))
        return out

    def barra(self, frac, ancho=12, tono="cian"):
        """Barra de 0..1."""
        frac = max(0.0, min(1.0, frac))
        n = round(frac * ancho)
        return self("█" * n, tono) + self("░" * (ancho - n), "gris")

    def barra_signo(self, x, ancho=8, pos="verde", neg="amarillo"):
        """Barra de -1..1 centrada: hacia la izquierda los negativos, hacia la derecha los positivos."""
        x = max(-1.0, min(1.0, x))
        n = round(abs(x) * ancho)
        izq = self("░" * (ancho - n), "gris") + self("█" * n, neg) if x < 0 else self("░" * ancho, "gris")
        der = self("█" * n, pos) + self("░" * (ancho - n), "gris") if x > 0 else self("░" * ancho, "gris")
        return izq + self("│", "blanco") + der
