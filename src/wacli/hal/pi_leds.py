"""LEDs de la placa Bee 2.0 y animaciones de celebración.

    L1 -> B19   (tesoro: encendido fijo >= 2 s con el robot parado, según la normativa)
    L2 -> B25   (casa destino: encendido FIJO al terminar)
    L3 -> B18   (sin significado oficial: sólo celebra)

Las animaciones se inspiran en ~/practicas/practica0/led.py: una "carrera" que enciende los
LEDs de uno en uno (0,1 s cada uno) y, cada tres vueltas, tres destellos de todos a la vez
(0,3 s encendidos, 0,2 s apagados).

`pins` admite None para un LED que no existe: así se puede probar sin hardware (FakeLed).
"""
import time

L1_PIN = 19
L2_PIN = 25
L3_PIN = 18


class FakeLed:
    """LED de mentira (simulación / LED no disponible)."""
    def __init__(self):
        self.is_lit = False

    def on(self):
        self.is_lit = True

    def off(self):
        self.is_lit = False

    def close(self):
        self.is_lit = False


class LgpioLed:
    """LED en un pin con lgpio directamente (no gpiozero): close() LIBERA el pin de verdad.

    Con gpiozero, LED.close() deja el pin reservado en su gestor de pines hasta que se cierra
    el gestor entero (2026-12-09: el cliente "soltaba" los LEDs y tesoro.py, lanzado desde él,
    fallaba con 'GPIO busy' en el pin 19)."""

    def __init__(self, handle, pin):
        import lgpio
        self._lg, self._h, self.pin = lgpio, handle, pin
        lgpio.gpio_claim_output(handle, pin, 0)
        self.is_lit = False

    def on(self):
        self._lg.gpio_write(self._h, self.pin, 1)
        self.is_lit = True

    def off(self):
        self._lg.gpio_write(self._h, self.pin, 0)
        self.is_lit = False

    def close(self):
        if self._h is None:
            return
        try:
            self.off()
            self._lg.gpio_free(self._h, self.pin)
        except Exception:
            pass
        self._h = None


class Leds:
    def __init__(self, pins=(L1_PIN, L2_PIN, L3_PIN), fake=False):
        self._chip = None
        if fake:
            self.leds = [FakeLed() for _ in pins]
        else:
            import lgpio
            self._chip = lgpio.gpiochip_open(0)         # acceso propio al chip, independiente
            self.leds = [LgpioLed(self._chip, p) if p is not None else FakeLed() for p in pins]
        self.l1, self.l2, self.l3 = (self.leds + [FakeLed()] * 3)[:3]

    def all(self, on):
        for led in self.leds:
            led.on() if on else led.off()

    def off(self):
        self.all(False)

    def close(self):
        for led in self.leds:
            led.close()
        if self._chip is not None:              # se puede llamar más de una vez
            import lgpio
            lgpio.gpiochip_close(self._chip)
            self._chip = None
            self._chip = None

    # ------------------------------------------------------------------ animaciones
    def carrera(self, leds=None, vueltas=1, paso=0.1):
        """Enciende los LEDs de uno en uno, como led.py."""
        leds = leds or self.leds
        for _ in range(vueltas):
            for led in leds:
                led.on()
                time.sleep(paso)
                led.off()

    def destellos(self, leds=None, veces=3, on_s=0.3, off_s=0.2):
        """Destellos de todos a la vez (el final de cada tres vueltas en led.py)."""
        leds = leds or self.leds
        for _ in range(veces):
            time.sleep(off_s)
            for led in leds:
                led.on()
            time.sleep(on_s)
            for led in leds:
                led.off()

    def cuenta_atras(self, segundos=1.5):
        """Señal de salida: los LEDs se van apagando y, al final, un destello corto."""
        if segundos <= 0:
            return
        self.all(True)
        paso = segundos / (len(self.leds) + 1)
        time.sleep(paso)
        for led in self.leds:
            led.off()
            time.sleep(paso)

    def celebrar_tesoro(self, fijo_s=2.5):
        """Validación del tesoro (robot ya PARADO).

        1. L1 FIJO `fijo_s` segundos: es la señal oficial (>= 2 s). Mientras, L3 parpadea al
           ritmo de led.py; L2 apagado, para que el juez no lo confunda con el fin del recorrido.
        2. Celebración (~1,9 s, sigue parado): dos carreras L1 -> L2 -> L3 y tres destellos.
        3. Todo apagado ("tras apagar L1, navegará hacia la casa destino")."""
        self.off()
        self.l1.on()
        t_fin = time.monotonic() + fijo_s
        while time.monotonic() < t_fin:
            self.l3.on()
            time.sleep(0.1)
            self.l3.off()
            time.sleep(max(0.0, min(0.2, t_fin - time.monotonic())))
        self.l1.off()
        self.carrera([self.l1, self.l2, self.l3], vueltas=2)
        self.destellos([self.l1, self.l2, self.l3], veces=3, on_s=0.15, off_s=0.1)
        self.off()

    def celebrar_meta(self, duracion_s=3.0):
        """Llegada a la casa destino (robot ya PARADO definitivamente).

        L2 se enciende FIJO al momento (señal oficial de fin) y ya no se apaga. La celebración
        la hacen L1 y L3 alrededor, como led.py: carrera L1 -> L3 y, cada tres vueltas, tres
        destellos de los dos. Al terminar L1 y L3 quedan apagados y L2 sigue encendido."""
        self.l2.on()
        otros = [self.l1, self.l3]
        t_fin = time.monotonic() + duracion_s
        n = 0
        while time.monotonic() < t_fin:
            self.carrera(otros, vueltas=2)
            if n % 3 == 2:
                self.destellos(otros, veces=3)
            n += 1
        for led in otros:
            led.off()
        self.l2.on()

    # ------------------------------------------------------------------ avisos del cliente
    # (scripts/cliente.py) Cada uno dura ~1-1,5 s y deja los LEDs apagados.
    def aviso_inicio(self):
        """Va a empezar un proceso que NO mueve el robot (o se va a actuar sobre él): los
        tres se encienden y se van apagando uno a uno (cuenta atrás) y un destello final."""
        self.all(True)
        time.sleep(0.3)
        for led in (self.l3, self.l2, self.l1):
            led.off()
            time.sleep(0.25)
        self.destellos(veces=1, on_s=0.15, off_s=0.05)
        self.off()

    def aviso_movimiento(self):
        """¡El robot se va a MOVER! L2 fijo y L1/L3 alternando deprisa (como una sirena),
        ~1,5 s: tiempo para apartar las manos."""
        self.off()
        self.l2.on()
        for _ in range(6):
            self.l1.on()
            self.l3.off()
            time.sleep(0.12)
            self.l1.off()
            self.l3.on()
            time.sleep(0.12)
        self.off()

    def aviso_parada(self):
        """Se ha parado un proceso (botón 3): los tres parpadean deprisa tres veces."""
        for _ in range(3):
            self.all(True)
            time.sleep(0.1)
            self.all(False)
            time.sleep(0.1)

    def aviso_fin(self):
        """Un proceso ha terminado solo: carrera de vuelta (L3 -> L1)."""
        self.off()
        self.carrera([self.l3, self.l2, self.l1], vueltas=1, paso=0.12)
        self.off()

    def aviso_boton(self, n):
        """Pulsación registrada: destello corto del LED del botón (1 = L1, 2 = L2, 3 = L3)."""
        led = (self.l1, self.l2, self.l3)[max(1, min(3, n)) - 1]
        led.on()
        time.sleep(0.08)
        led.off()

    def latido(self, encendido_s=0.06):
        """Un 'latido' de L3: el cliente está en el menú esperando."""
        self.l3.on()
        time.sleep(encendido_s)
        self.l3.off()

    # ------------------------------------------------------------------ salida armada
    def aviso_dato(self):
        """El robot ha recibido un dato (perfil, suelo, casa...): los tres se encienden y se
        apagan una vez."""
        self.all(True)
        time.sleep(0.15)
        self.all(False)

    def aviso_armado(self):
        """Ya tiene todos los datos y está ARMADO: los tres parpadean tres veces (pum, pum, pum)
        y se quedan apagados esperando SW1 o SW2."""
        for _ in range(3):
            self.all(True)
            time.sleep(0.2)
            self.all(False)
            time.sleep(0.2)
