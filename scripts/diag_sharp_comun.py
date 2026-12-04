"""Parte común de sharp_parado.py y sharp_avanzando.py (diagnóstico de los Sharp).

Un hilo lee los dos Sharp EN BRUTO sin filtros (izquierdo CH0, derecho CH3) a ~1500 lecturas/s
por sensor y lo guarda todo en un CSV. Otro hilo enseña en directo, 5 veces por segundo, lo
que mide cada uno en la última ventana de 0,2 s. Al final, un resumen por sensor y fase.

Lectura BAJA = ADC < 25 (casi 0 V). Puede ser dos cosas muy distintas:
  - NADA: el sensor no tiene nada delante (techo, habitación vacía, > ~40 cm). Con 5 V de
    alimentación su salida baja casi a 0 V. Es una medida real ("lejos") y DURA: el Sharp
    actualiza su salida cada ~16-38 ms, así que nunca dura menos de eso.
  - CAÍDA: la señal o la alimentación se cortan un instante (contacto flojo). Dura MENOS de
    T_CAIDA (10 ms; 1-9 lecturas seguidas), rodeada de lecturas normales.
  (Análisis del 2026-12-03, 16 pruebas: con algo cerca delante las lecturas bajas eran el 0-3 %,
  apuntando al vacío el 32-100 %. El izquierdo tuvo 42 bajadas cortas y el derecho ~2700.)

Qué delata un cable suelto (comparando el derecho con el izquierdo, que va bien):
  - CAÍDAS (las cortas de arriba).
  - SATURACIÓN: ADC >= 1000 (más de ~3,2 V): pico eléctrico, o un objeto a menos de ~4 cm
    (a 5 V de alimentación el Sharp puede pasar de 3,3 V muy de cerca).
  - SALTOS: cambio de más de 100 cuentas entre dos lecturas normales seguidas (< 1 ms): ninguna
    distancia real cambia tan rápido. No cuenta la entrada y salida de una caída o de NADA.
"""
import csv
import math
import os
import statistics
import sys
import threading
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
import spidev  # noqa: E402

from wacli.hal.pi_sharp import TABLE_DER, TABLE_IZQ, adc_to_cm  # noqa: E402

RAIZ = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
SENSORES = (("izq", 0, TABLE_IZQ), ("der", 3, TABLE_DER))
VREF = 3.3
BAJA = 25
T_CAIDA = 0.010          # s: una racha baja más corta que esto es una caída (contacto)
SATURA = 1000
SALTO = 100


class Clasificador:
    """Etiqueta cada lectura de un sensor: ok / caida / nada / satura, sobre la marcha.

    Una racha de lecturas bajas no se decide hasta que acaba (vuelve una lectura normal: si
    duró < T_CAIDA, caída) o hasta que dura T_CAIDA (entonces es NADA). Mientras, está
    'pendiente'."""

    def __init__(self):
        self.racha = []          # índices de la racha baja en curso
        self.t_ini = None
        self.es_nada = False
        self.ultimo_ok = None    # último ADC normal (para los saltos)
        self.etiquetas = []
        self.saltos = []         # índices donde hay un salto

    def meter(self, t, adc):
        i = len(self.etiquetas)
        if adc < BAJA:
            if not self.racha:
                self.t_ini = t
                self.es_nada = False
            if not self.es_nada and t - self.t_ini >= T_CAIDA:
                self.es_nada = True
                for k in self.racha:
                    self.etiquetas[k] = "nada"
            self.racha.append(i)
            self.etiquetas.append("nada" if self.es_nada else "pendiente")
            if self.es_nada:
                self.ultimo_ok = None        # tras NADA, el primer valor no es un salto
            return
        if self.racha and not self.es_nada:
            for k in self.racha:
                self.etiquetas[k] = "caida"
        self.racha = []
        self.etiquetas.append("satura" if adc >= SATURA else "ok")
        if self.ultimo_ok is not None and abs(adc - self.ultimo_ok) > SALTO:
            self.saltos.append(i)
        self.ultimo_ok = adc

    def cerrar(self):
        """Al acabar: una racha baja que sigue abierta y es corta se queda como NADA dudosa."""
        for k in self.racha:
            if self.etiquetas[k] == "pendiente":
                self.etiquetas[k] = "nada"


class Muestreador(threading.Thread):
    def __init__(self, prefijo, avance=lambda: 0.0, pausa=0.0005):
        super().__init__(daemon=True)
        self.avance, self.pausa = avance, pausa
        self.fase = "quieto"
        self.filas = []
        self.clas = [Clasificador(), Clasificador()]
        self._seguir = True
        self.spi = spidev.SpiDev()
        self.spi.open(0, 0)
        self.spi.max_speed_hz = 1_000_000
        os.makedirs(os.path.join(RAIZ, "logs"), exist_ok=True)
        self.ruta = os.path.join(RAIZ, "logs", time.strftime(f"{prefijo}_%Y%m%d_%H%M%S.csv"))
        self.t0 = time.monotonic()

    def _leer(self, ch):
        r = self.spi.xfer2([1, (8 + ch) << 4, 0])
        return ((r[1] & 3) << 8) | r[2]

    def run(self):
        while self._seguir:
            izq, der = self._leer(0), self._leer(3)
            t = time.monotonic() - self.t0
            self.clas[0].meter(t, izq)
            self.clas[1].meter(t, der)
            self.filas.append((t, izq, der, self.avance(), self.fase))
            time.sleep(self.pausa)

    def parar(self):
        self._seguir = False
        self.join(timeout=1.0)
        self.spi.close()
        for c in self.clas:
            c.cerrar()
        n = min(len(self.filas), *(len(c.etiquetas) for c in self.clas))
        with open(self.ruta, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "adc_izq", "adc_der", "v_izq", "v_der", "cm_izq", "cm_der",
                        "estado_izq", "estado_der", "avance_mm", "fase"])
            for k, (t, i, d, mm, fase) in enumerate(self.filas[:n]):
                ei, ed = self.clas[0].etiquetas[k], self.clas[1].etiquetas[k]
                w.writerow([f"{t:.4f}", i, d, f"{i * VREF / 1023:.3f}", f"{d * VREF / 1023:.3f}",
                            _cm_txt(i, TABLE_IZQ, ei), _cm_txt(d, TABLE_DER, ed), ei, ed, f"{mm:.0f}", fase])
        return self.ruta


def _cm_txt(adc, tabla, etiqueta):
    if etiqueta == "caida":
        return "caida"
    if adc < BAJA:
        return "lejos"
    cm = adc_to_cm(adc, tabla)
    return "lejos" if math.isinf(cm) else f"{cm:.1f}"


def _contar(etiquetas, saltos, a, b):
    """Cuenta caídas, nada, saturaciones y saltos en el rango de lecturas [a, b)."""
    e = etiquetas[a:b]
    return {"caidas": e.count("caida"), "nada": e.count("nada"), "satura": e.count("satura"),
            "saltos": sum(1 for s in saltos if a <= s < b), "n": len(e)}


def _rachas_caida(etiquetas, a, b):
    n, k, dentro = 0, a, False
    while k < b:
        if etiquetas[k] == "caida" and not dentro:
            n += 1
        dentro = etiquetas[k] == "caida"
        k += 1
    return n


class Directo(threading.Thread):
    """Imprime cada 0,2 s lo que han medido los dos sensores en esa ventana. Las caídas se
    cuentan cuando se deciden (al acabar la racha), así que pueden salir 1 ventana tarde."""

    def __init__(self, m, periodo=0.2):
        super().__init__(daemon=True)
        self.m, self.periodo = m, periodo
        self._seguir = True

    def run(self):
        print("   t   fase      | IZQUIERDO: ADC med (min-max)   cm  caídas sat saltos "
              "| DERECHO: ADC med (min-max)   cm  caídas sat saltos")
        visto = [0, 0]                  # hasta dónde se ha informado (lecturas ya decididas)
        while self._seguir:
            time.sleep(self.periodo)
            n_filas = len(self.m.filas)
            if not n_filas:
                continue
            ini = min(visto)
            filas = self.m.filas[ini:n_filas]
            if not filas:
                continue
            partes = []
            for k, (_, _, tabla) in enumerate(SENSORES):
                c = self.m.clas[k]
                fin = len(c.etiquetas)
                while fin > visto[k] and c.etiquetas[fin - 1] == "pendiente":
                    fin -= 1                 # aún sin decidir: se cuenta en la próxima ventana
                s = _contar(c.etiquetas, c.saltos, visto[k], fin)
                visto[k] = fin
                adcs = [r[k + 1] for r in filas]
                normales = [v for v in adcs if v >= BAJA]
                if normales and len(normales) >= len(adcs) / 2:
                    med = statistics.median(normales)
                    cm = adc_to_cm(med, tabla)
                    cm_txt = " lejos" if math.isinf(cm) else f"{cm:5.1f}"
                else:
                    med, cm_txt = statistics.median(adcs), " NADA "    # no ve nada delante
                aviso = " <-- !" if (s["caidas"] or s["satura"] or s["saltos"]) else "      "
                partes.append(f"{med:4.0f} ({min(adcs):4d}-{max(adcs):4d}) {cm_txt}  "
                              f"{s['caidas']:4d} {s['satura']:3d} {s['saltos']:4d}{aviso}")
            print(f"{filas[-1][0]:5.1f} {filas[-1][4]:9s} | " + " | ".join(partes), flush=True)

    def parar(self):
        self._seguir = False
        self.join(timeout=1.0)


def resumen(m, ruta):
    fases = []
    for r in m.filas:
        if r[4] not in fases:
            fases.append(r[4])
    print("\n================ RESUMEN ================")
    print(f"(caída = lectura casi a 0 V durante < {T_CAIDA * 1000:.0f} ms: contacto flojo; "
          f"'no ve nada' = casi 0 V más tiempo: nada delante, no es un fallo)")
    for fase in fases:
        idx = [k for k, r in enumerate(m.filas) if r[4] == fase]
        if len(idx) < 10:
            continue
        a, b = idx[0], idx[-1] + 1
        filas = m.filas[a:b]
        dur = filas[-1][0] - filas[0][0]
        print(f"\n--- {fase}: {dur:.1f} s, {len(filas)} lecturas por sensor "
              f"({len(filas) / max(dur, 1e-6):.0f}/s), avance {filas[0][3]:.0f} -> {filas[-1][3]:.0f} mm")
        for k, (nombre, ch, tabla) in enumerate(SENSORES):
            c = m.clas[k]
            s = _contar(c.etiquetas, c.saltos, a, b)
            n = max(s["n"], 1)
            normales = [r[k + 1] for r in filas if r[k + 1] >= BAJA] or [0]
            med = statistics.median(normales)
            cm = adc_to_cm(med, tabla) if med >= BAJA else math.inf
            desv = statistics.pstdev(normales) if len(normales) > 1 else 0.0
            vs = sorted(normales)
            print(f"  {nombre} (CH{ch}): cuando ve algo, ADC mediana {med:.0f} ({med * VREF / 1023:.2f} V, "
                  f"{'lejos' if math.isinf(cm) else f'{cm:.1f} cm'}) | p1 {vs[len(vs) // 100]} "
                  f"p99 {vs[min(len(vs) - 1, 99 * len(vs) // 100)]} | desv {desv:.1f}")
            print(f"       no ve nada {100 * s['nada'] / n:.1f} % del tiempo (normal si apunta al vacío)")
            # Un sensor DESCONECTADO del todo también da "nada" continuo: sospechoso si el otro
            # ve algo cerca (ADC >= 200, < ~17 cm) a la vez.
            otro = 1 - k
            sosp = sum(1 for j in range(a, b) if c.etiquetas[j] == "nada" and m.filas[j][otro + 1] >= 200)
            if sosp > 0.05 * n:
                print(f"       ¡OJO! {100 * sosp / n:.0f} % del tiempo no ve nada mientras el otro ve algo cerca: "
                      f"si los dos apuntan a lo mismo, este sensor está DESCONECTADO")
            veredicto = "OK" if not (s["caidas"] or s["saltos"]) else "FALLO DE CONEXIÓN"
            print(f"       CAÍDAS {_rachas_caida(c.etiquetas, a, b)} ({s['caidas']} lecturas, "
                  f"{100 * s['caidas'] / n:.2f} %) | saturación {s['satura']} ({100 * s['satura'] / n:.2f} %) | "
                  f"saltos > {SALTO} {s['saltos']} ({100 * s['saltos'] / n:.2f} %)  ->  {veredicto}")
    print(f"\nCSV: {ruta}")
