"""Mando de PS5: del estado del mando a la orden del robot (lo usan el PC y la Raspberry).

Controles (como un juego de coches):
    R2                  acelerar: la presión manda la velocidad (suave = lo más lento que puede
                        ir el robot, a fondo = el máximo del nivel)
    L2                  marcha atrás (igual, hasta el 60 % del máximo); R2 y L2 a la vez se restan
    stick izquierdo     girar MIENTRAS avanza (curva): cuanto más, más cerrada; sin acelerar no hace nada
    □ (cuadrado)        mantenido: GIRO EN EL SITIO. Ignora los gatillos; el stick manda el sentido y
                        la velocidad del giro (poco = lo más lento que gira sin atascarse)
    ○ (círculo)         PARADA con freno (mientras se mantiene)
    L1 / R1             nivel de velocidad máxima - / + (1..5)
    △ (triángulo)       activar / desactivar el freno por obstáculo (Sharp)
    OPTIONS             salir

Todas las velocidades de este módulo son REALES (mm/s medidos en el suelo); el robot las pasa
a mm de encoder con la escala de distancia del suelo.
"""
import math
from dataclasses import dataclass

PUERTO = 5005
MAGIA = "wacli-mando-1"

# Velocidad máxima de cada nivel (mm/s reales, rueda más rápida)
NIVELES = {1: 120.0, 2: 200.0, 3: 280.0, 4: 360.0, 5: 450.0}
NIVEL_INICIAL = 2
V_MIN = 75.0                # lo más lento que avanza bien (50 mm/s de encoder x 1,5)
ATRAS = 0.6                 # marcha atrás: hasta el 60 % del máximo (detrás no hay sensores)
CURVA_MAX = 0.6             # stick a tope avanzando: rueda de dentro al (1-0,6)/(1+0,6) = 25 % de la de fuera
GIRO_MIN = 135.0            # giro en el sitio: lo más lento sin atascarse (90 mm/s de encoder, calibrado)
GIRO_MAX = 330.0            # giro en el sitio con el stick a tope (por rueda)
ZONA_STICK = 0.10           # el stick nunca vuelve exactamente a 0
ZONA_GATILLO = 0.04


@dataclass
class Entrada:
    """Estado del mando (lo que el PC envía al robot)."""
    r2: float = 0.0            # 0..1
    l2: float = 0.0            # 0..1
    lx: float = 0.0            # -1 (izquierda) .. +1 (derecha)
    cuadrado: bool = False
    circulo: bool = False
    nivel: int = NIVEL_INICIAL
    freno: bool = True         # freno por obstáculo

    def a_dict(self):
        return {"r2": round(self.r2, 3), "l2": round(self.l2, 3), "lx": round(self.lx, 3),
                "cu": int(self.cuadrado), "ci": int(self.circulo), "n": self.nivel, "f": int(self.freno)}

    @classmethod
    def de_dict(cls, d):
        def lim(x, a, b):
            return max(a, min(b, float(x)))
        return cls(r2=lim(d.get("r2", 0), 0, 1), l2=lim(d.get("l2", 0), 0, 1), lx=lim(d.get("lx", 0), -1, 1),
                   cuadrado=bool(d.get("cu", 0)), circulo=bool(d.get("ci", 0)),
                   nivel=int(lim(d.get("n", NIVEL_INICIAL), 1, 5)), freno=bool(d.get("f", 1)))


@dataclass
class Orden:
    modo: str                  # "parado", "PARADA", "recto", "curva", "giro"
    izq: float                 # mm/s reales
    der: float
    texto: str


def zona(x, z):
    """Quita la zona muerta y reescala: |x| <= z -> 0; de z a 1 -> de 0 a 1 (sin salto)."""
    if abs(x) <= z:
        return 0.0
    return math.copysign((abs(x) - z) / (1 - z), x)


def escala(frac, minimo, maximo):
    """0 -> 0; un poco -> el mínimo útil; 1 -> el máximo (lineal entre medias)."""
    if frac == 0:
        return 0.0
    return math.copysign(minimo + (maximo - minimo) * min(abs(frac), 1.0), frac)


def ordenar(e: Entrada) -> Orden:
    if e.circulo:
        return Orden("PARADA", 0.0, 0.0, "PARADA (○)")
    s = zona(e.lx, ZONA_STICK)
    if e.cuadrado:
        if s == 0:
            return Orden("parado", 0.0, 0.0, "□ giro en el sitio: mueve el stick")
        w = escala(s, GIRO_MIN, GIRO_MAX)             # stick a la derecha -> gira a la derecha
        lado = "derecha" if s > 0 else "izquierda"
        return Orden("giro", w, -w, f"□ gira a la {lado} {abs(s) * 100:3.0f} %")
    vmax = NIVELES[e.nivel]
    acel = zona(e.r2, ZONA_GATILLO) - zona(e.l2, ZONA_GATILLO)
    if acel == 0:
        return Orden("parado", 0.0, 0.0, "parado")
    tope = vmax if acel > 0 else vmax * ATRAS
    v = escala(acel, min(V_MIN, tope), tope)
    if s == 0:
        return Orden("recto", v, v, f"{'adelante' if v > 0 else 'atrás'} {abs(acel) * 100:3.0f} %")
    izq, der = v * (1 + CURVA_MAX * s), v * (1 - CURVA_MAX * s)   # stick + = derecha
    k = max(abs(izq), abs(der)) / tope                              # ninguna rueda por encima del tope
    if k > 1:
        izq, der = izq / k, der / k
    return Orden("curva", izq, der, f"curva {'derecha' if s > 0 else 'izquierda'} {abs(s) * 100:3.0f} %")
