"""Los dos Sharp GP2Y0A41SK0F del frente, leídos por el MCP3008 (SPI /dev/spidev0.0).

Izquierdo en CH0 y derecho en CH3 (docs/conexiones_robot.md). Cada lectura toma varias
muestras seguidas y se queda con la mediana: elimina los picos sueltos de ~725 (lectura
falsa de 4 cm) que dan los dos sensores.

Distancias en cm medidas desde la lente. `inf` = no ve nada dentro del rango (más de 25 cm).
"""
import math
import statistics

import spidev

# (ADC, cm) del Sharp izquierdo. El derecho usa la misma tabla hasta calibrarlo (marca algo
# más cerca que el izquierdo: el error va hacia el lado seguro).
TABLE = [(725, 4.0), (628, 5.0), (346, 10.0), (194, 15.0), (167, 20.0), (149, 25.0)]


def adc_to_cm(adc, table=TABLE):
    if adc >= table[0][0]:
        return table[0][1]                  # por debajo de 4 cm la lectura no es fiable
    if adc <= table[-1][0]:
        return math.inf                     # fuera de rango: "lejos"
    for (a1, d1), (a2, d2) in zip(table, table[1:]):
        if a2 <= adc <= a1:
            return d1 + (adc - a1) * (d2 - d1) / (a2 - a1)


class SharpPair:
    def __init__(self, channels=(0, 3), tables=(TABLE, TABLE), samples=5):
        self.channels, self.tables, self.samples = channels, tables, samples
        self._spi = spidev.SpiDev()
        self._spi.open(0, 0)
        self._spi.max_speed_hz = 1_000_000

    def _adc(self, ch):
        r = self._spi.xfer2([1, (8 + ch) << 4, 0])
        return ((r[1] & 3) << 8) | r[2]

    def read_adc(self):
        """Mediana de `samples` lecturas de cada sensor: (adc_izq, adc_der)."""
        return tuple(statistics.median(self._adc(ch) for _ in range(self.samples))
                     for ch in self.channels)

    def read_cm(self):
        """(cm_izq, cm_der); inf = no ve nada."""
        return tuple(adc_to_cm(a, t) for a, t in zip(self.read_adc(), self.tables))

    def close(self):
        self._spi.close()
