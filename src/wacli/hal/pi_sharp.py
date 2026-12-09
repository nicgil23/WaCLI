"""Los dos Sharp GP2Y0A41SK0F del frente, leídos por el MCP3008 (SPI /dev/spidev0.0).

Izquierdo en CH0 y derecho en CH3 (docs/conexiones_robot.md). Cada lectura toma varias
muestras seguidas y se queda con la mediana: elimina los picos sueltos de ~725 (lectura
falsa de 4 cm) que dan los dos sensores.

Distancias en cm medidas desde la lente. `inf` = no ve nada dentro del rango (más de 40 cm).
"""
import math
import statistics
import time

import spidev

# Calibración 2026-12-03 (scripts/calibrar_sharp.py): mediana de ~2 s de lecturas en bruto
# por punto, distancia desde la lente, robot quieto y sin pilas de motor. (ADC, cm).
# La tabla anterior (sólo del izquierdo, 6 puntos) se descartó: a 15 cm daba 194 y es 228.
TABLE_IZQ = [(726, 4.0), (665, 5.0), (444, 8.0), (352, 10.0), (289, 12.0), (228, 15.0),
             (167, 20.0), (138, 24.0), (120, 28.0), (96, 32.0), (83, 36.0), (71, 40.0)]
# El derecho da siempre más ADC que el izquierdo, y desde 15 cm tiene mucha dispersión
# SÓLO hacia arriba (desv. 23-26 cuentas; a 20 cm el 5 % de lecturas marcan ~15 cm o menos):
# más allá de ~15 cm sus lecturas sueltas no son fiables.
TABLE_DER = [(729, 4.0), (677, 5.0), (451, 8.0), (365, 10.0), (305, 12.0), (240, 15.0),
             (187, 20.0), (158, 24.0), (139, 28.0), (121, 32.0), (109, 36.0), (103, 40.0)]
TABLE = TABLE_IZQ


def adc_to_cm(adc, table=TABLE):
    if adc >= table[0][0]:
        return table[0][1]                  # por debajo de 4 cm la lectura no es fiable
    if adc <= table[-1][0]:
        return math.inf                     # fuera de rango: "lejos"
    for (a1, d1), (a2, d2) in zip(table, table[1:]):
        if a2 <= adc <= a1:
            return d1 + (adc - a1) * (d2 - d1) / (a2 - a1)


# Por debajo de esto la salida está casi a 0 V: el Sharp nunca da eso (lejos da ~0,15-0,3 V).
# Son caídas por mal contacto / alimentación, no medidas. Se tratan como lectura no válida.
ADC_DROPOUT = 25


class SharpPair:
    """Lectura filtrada: descarta caídas (ADC < ADC_DROPOUT) manteniendo el último valor
    bueno hasta `hold_s`, y aplica una mediana temporal de las `window` últimas lecturas
    (cada llamada es una lectura: a 50 Hz, window=3 son ~40 ms) para quitar picos sueltos."""

    # Los dos activados y equivalentes desde el 2026-12-09 (cable del derecho cambiado). Parado,
    # ante el mismo objeto a ~15 cm: izq 15,3 cm (desv. 6 ADC), der 14,4 cm (desv. 10 ADC), sin
    # caídas ni saturaciones en ninguno. Antes el derecho (A3) daba caídas y medidas falsas y
    # estaba desactivado. Desactivar un sensor = se sigue leyendo pero read_cm devuelve inf.
    ENABLED = (True, True)

    def __init__(self, channels=(0, 3), tables=(TABLE_IZQ, TABLE_DER), samples=3, window=3, hold_s=0.3,
                 enabled=ENABLED):
        self.channels, self.tables, self.samples = channels, tables, samples
        self.enabled = enabled
        self.window, self.hold_s = window, hold_s
        self._hist = [[] for _ in channels]
        self._last_ok = [(0.0, None) for _ in channels]   # (t, adc) última lectura válida
        self.dropouts = [0 for _ in channels]
        self._spi = spidev.SpiDev()
        self._spi.open(0, 0)
        self._spi.max_speed_hz = 1_000_000

    def _adc(self, ch):
        r = self._spi.xfer2([1, (8 + ch) << 4, 0])
        return ((r[1] & 3) << 8) | r[2]

    def reset(self):
        """Vacía el filtro. Llamar al empezar un movimiento nuevo (p. ej. tras un giro):
        si no, la mediana arrastra lecturas de lo que se veía antes."""
        self._hist = [[] for _ in self.channels]
        self._last_ok = [(0.0, None) for _ in self.channels]

    def read_raw(self):
        """Lectura instantánea (mediana de `samples` seguidas), sin filtro temporal."""
        return tuple(statistics.median(self._adc(ch) for _ in range(self.samples))
                     for ch in self.channels)

    def filter(self, raw, now=None):
        now = time.monotonic() if now is None else now
        out = []
        for i, a in enumerate(raw):
            if a < ADC_DROPOUT:
                self.dropouts[i] += 1
                t_ok, a_ok = self._last_ok[i]
                a = a_ok if a_ok is not None and now - t_ok <= self.hold_s else 0
            else:
                self._last_ok[i] = (now, a)
            h = self._hist[i]
            h.append(a)
            del h[:-self.window]
            out.append(statistics.median(h))
        return tuple(out)

    def read_adc(self):
        """(adc_izq, adc_der) filtrados."""
        return self.filter(self.read_raw())

    def read_cm(self):
        """(cm_izq, cm_der); inf = no ve nada."""
        return self.mask(adc_to_cm(a, t) for a, t in zip(self.read_adc(), self.tables))

    def mask(self, cms):
        """inf en los sensores desactivados."""
        return tuple(c if on else math.inf for c, on in zip(cms, self.enabled))

    def close(self):
        self._spi.close()
