# Robot: conexiones y calibraciones

Raspberry Pi + placa Bee 2.0 · L298N · 2 motores N20 con encoder · 2 CNY70 · 2 Sharp GP2Y0A41SK0F · MCP3008
Pines en numeración **BCM** (los terminales **Bxx** de la Bee).

---

## 1. Alimentación

| Desde | Hasta | Nota |
|---|---|---|
| Portapilas (4 pilas, ~6 V) **+** | Línea **+** de pilas (breadboard) → tornillo **+12V** de la L298N | |
| Portapilas **−** | Línea **−** de pilas → tornillo **GND** de la L298N | |
| **GND** de la Bee | Línea **−** de pilas | **Masa común obligatoria** |
| **3,3 V** de la Bee | Línea de **3,3 V** (otro lado de la breadboard) | Encoders y CNY70 |
| **5 V** de la Bee | Solo los dos **Sharp** (rojo) | |
| Power bank | Raspberry Pi | |

- Tornillo **+5V** de la L298N: **vacío**.
- Jumper del **regulador de 5 V** de la L298N: **puesto**.
- Jumpers de **ENA y ENB**: **quitados** (si no, meten 5 V en un GPIO de 3,3 V).
- Las dos líneas de la breadboard (pilas y 3,3 V) **nunca se unen**. Nada de la Raspberry va a la línea **+** de pilas.

---

## 2. Motores (L298N)

| Motor | Cables del motor | Salida L298N |
|---|---|---|
| Derecho (A) | M1 / M2 | OUT1 / OUT2 |
| Izquierdo (B) | M1 / M2 | OUT3 / OUT4 |

| Señal L298N | Pin Bee | Función |
|---|---|---|
| IN1 | **B17** | Sentido motor **der.** |
| IN2 | **B27** | Sentido motor **der.** |
| ENA | **B13** (PWM1) | Velocidad motor **der.** |
| IN3 | **B22** | Sentido motor **izq.** |
| IN4 | **B23** | Sentido motor **izq.** |
| ENB | **B12** (PWM0) | Velocidad motor **izq.** |

> **Comprobado en el suelo el 2026-12-01**: B17/B27/B13 mueve la rueda **derecha** y B22/B23/B12 la **izquierda** (antes estaba apuntado al revés). Con el emparejamiento anterior, cada controlador de velocidad leía el encoder de la otra rueda y el lazo se descompensaba.

| IN1 | IN2 | Resultado |
|---|---|---|
| 1 | 0 | Un sentido |
| 0 | 1 | Sentido contrario |
| 0 | 0 | Rueda libre |
| 1 | 1 | Freno |

> Los motores van en espejo: uno de los dos se invierte **por software**. Comprobado: para avanzar, el motor de **B17/B27** (derecho) va con IN1/IN2 intercambiados (`invert=True`) y el de **B22/B23** (izquierdo) sin invertir.
> Velocidad por **ENA/ENB** con `PWMOutputDevice`, no con `gpiozero.Motor` (ese hace el PWM en IN1/IN2).

---

## 3. Encoders

| Cable | Izquierdo | Derecho |
|---|---|---|
| VCC | 3,3 V | 3,3 V |
| GND | GND | GND |
| C1 (canal A) | **B26** | **B16** |
| C2 (canal B) | **B21** | **B20** |

- Siempre a **3,3 V**, nunca a las pilas.
- `DigitalInputDevice(pin, pull_up=None, active_state=True)`, decodificación **x4**.
- El **derecho cuenta al revés** (comprobado girando las ruedas a mano con `test_encoders.py`): al avanzar, sus cuentas bajan. Invertir su signo por software (`INVERTIR_ENC_DER = True`).
- El código de control (`src/wacli/hal/pi_encoders.py`) lee los flancos con `lgpio` directamente: entrega el nivel del pin en el instante del flanco y no pierde cuentas a velocidad alta.
- Solo un programa puede leer los encoders a la vez: cierra `test_encoders.py` (Ctrl+C) antes de lanzar otro.

---

## 4. Sensores analógicos (MCP3008 por SPI)

| Sensor | Canal MCP3008 | Alimentación |
|---|---|---|
| Sharp izquierdo (amarillo = Vo) | **A0 / CH0** | Rojo → **5 V**, negro → GND |
| CNY70 derecho | **A1 / CH1** | 3,3 V |
| CNY70 izquierdo | **A2 / CH2** | 3,3 V |
| Sharp derecho (amarillo = Vo) | **A3 / CH3** | Rojo → **5 V**, negro → GND |

- Jumpers del MCP3008: **J2, J11, J14, J18**. SPI activado.
- El Sharp **nunca** a un pin digital (Bxx): su salida es analógica (~0,5–2,3 V) y un GPIO la lee siempre como 0.
- SPI: `/dev/spidev0.0`, 1 MHz, Vref = 3,3 V.

### Cableado de cada CNY70 (red de resistencias de la Bee)

| Pata CNY70 | Derecho (A1) | Izquierdo (A2) |
|---|---|---|
| A (LED +) | 3,3 V | 3,3 V |
| C (colector) | 3,3 V | 3,3 V |
| B (LED −) | J15, fila de R8 (220 Ω) | J15, fila de R9 (220 Ω) |
| D (emisor) | J15, fila de R10 (10 kΩ) | J15, fila de R11 (10 kΩ) |
| Salida | Otro pin de la fila de R10 → **A1** | Otro pin de la fila de R11 → **A2** |

Interruptores de **U3**: **9, 7, 8 y 6 → GND**. El resto de U3 y U4 en el centro (abiertos).

---

## 5. Pines ocupados / reservados

| Uso | Pines |
|---|---|
| Motores | B17, B27, B13, B22, B23, B12 |
| Encoders | B26, B21, B16, B20 |
| SPI (MCP3008) | B8–B11 — **no usar** |
| MCP3008 (canales) | A0 Sharp izq., A1–A2 CNY70, A3 Sharp der. · A4–A7 libres |
| I2C | B2 / B3 — **no usar** |
| Zumbador | **Pendiente**: J3 no es su jumper (J3 = salida PWM0/PWM1). No unir PWM0 con el GND central de J3 |

---

## 6. Calibraciones

### Motores — PWM a 1 kHz

Periodo = 1.000.000 ns · `duty_cycle (ns) = % × 10.000`

| Motor | Sentido | Arranque | Parada | Máx. velocidad |
|---|---|---|---|---|
| Motor 1 (izq.) | Horario | 28 % (280.000 ns) | 16 % (160.000 ns) | 100 % (1.000.000 ns) |
| Motor 1 (izq.) | Antihorario | 30 % (300.000 ns) | 18 % (180.000 ns) | 100 % (1.000.000 ns) |
| Motor 2 (der.) | Horario | No medido | No medido | No medido |
| Motor 2 (der.) | Antihorario | No medido | No medido | No medido |

> Por debajo de ~30 % puede no arrancar desde parado.

**En el suelo, las dos ruedas a la vez** (medido el 2026-12-01, pilas cargadas):

| PWM | Rueda izq. | Rueda der. |
|---|---|---|
| 0,60 | 41 mm/s | 10 mm/s |
| 0,70 | 173 mm/s | 156 mm/s |
| 0,80 | 279 mm/s | 279 mm/s |
| 0,85 | 299 mm/s | 301 mm/s |

- Arranca entre el **55 % y el 75 %** según la tanda: en el suelo hace falta bastante más PWM que en el aire.
- **Una sola rueda no mueve el robot** (ni al 100 %): para probar en el suelo, mover siempre las dos.
- Con las **pilas gastadas**, ni el 95 % arranca el robot (el motor zumba pero no gira). El control lo detecta como `ATASCO`.

### Encoders

| Parámetro | Valor |
|---|---|
| CPR (cuentas por vuelta, x4) | **1200** (provisional). Al dar 1 vuelta real a mano, el contador marca algo **menos de 1,00 vuelta** → el CPR real es algo menor. Medir con 10 vueltas exactas |
| `INVERTIR_ENC_IZQ` | `False` (cuenta + al avanzar) |
| `INVERTIR_ENC_DER` | **`True`**: el derecho cuenta **al revés**. Al leerlo hay que cambiar el signo de sus cuentas y vueltas |

### Sharp: calibración (2026-12-03)

Medida con `scripts/calibrar_sharp.py`: distancia desde la **lente**, mismo obstáculo plano, robot quieto y sin pilas de motor. Unos 2 s de lecturas en bruto por punto (≈ 24 000), sin filtros. La calibración anterior (solo el izquierdo, 6 puntos) **se descartó**: tenía errores (a 15 cm decía ADC 194 y son 228). El derecho no se había calibrado nunca.

| Distancia | Izq. mediana | Izq. V | Izq. desv. | Der. mediana | Der. V | Der. desv. | Der. p95 |
|---|---|---|---|---|---|---|---|
| 4 cm | 726 | 2,342 | 1,8 | 729 | 2,352 | 2,6 | 729 |
| 5 cm | 665 | 2,145 | 1,4 | 677 | 2,184 | 5,9 | 694 |
| 8 cm | 444 | 1,432 | 1,2 | 451 | 1,455 | 5,7 | 474 |
| 10 cm | 352 | 1,135 | 1,8 | 365 | 1,177 | 6,0 | 388 |
| 12 cm | 289 | 0,932 | 2,8 | 305 | 0,984 | 6,7 | 322 |
| 15 cm | 228 | 0,736 | 2,5 | 240 | 0,774 | 11,0 | 265 |
| 20 cm | 167 | 0,539 | 3,0 | 187 | 0,603 | 23,8 | 246 |
| 24 cm | 138 | 0,445 | 4,3 | 158 | 0,510 | 25,6 | 222 |
| 28 cm | 120 | 0,387 | 6,0 | 139 | 0,448 | 22,8 | 199 |
| 32 cm | 96 | 0,310 | 8,2 | 121 | 0,390 | 24,2 | 186 |
| 36 cm | 83 | 0,268 | 9,5 | 109 | 0,352 | 24,7 | 175 |
| 40 cm | 71 | 0,229 | 9,9 | 103 | 0,332 | 23,2 | 163 |

- En código: una tabla por sensor (`TABLE_IZQ`, `TABLE_DER` en `src/wacli/hal/pi_sharp.py`) con interpolación lineal. Por debajo del ADC de 40 cm = "no hay nada"; por debajo de 4 cm no es fiable.
- **Izquierdo:** limpio en todo el rango (desviación ≤ 4 cuentas hasta 24 cm, ~10 a 36–40 cm). Distingue bien los puntos hasta ~32 cm; entre 36 y 40 cm ya se solapan.
- **Derecho:** bien hasta 12 cm. **Desde 15 cm la dispersión es grande (23–26 cuentas) y solo hacia arriba** (hacia "más cerca"): a 20 cm, el 5 % de lecturas marcan ≈ 15 cm o menos. Son detecciones falsas de algo más cercano. Hipótesis: recibe luz que no es de su obstáculo (el LED del izquierdo, a 3 cm, o algo lateral). **Desactivado en el código** (`SharpPair.ENABLED`) hasta resolverlo: se sigue leyendo para el registro.
- Interferencia entre sensores: en una medida de 5 s a 15 cm (`logs/ruido_sharp_15cm_20261203_151312.csv`) los picos de uno no coinciden en el tiempo con los del otro (correlación 0,04). Eso descarta una interferencia a pulsos, pero no una constante. Prueba pendiente: tapar el emisor de uno y ver si cambia la lectura del otro.
- Lecturas con ADC < 25 (casi 0 V) son **caídas** de mal contacto o de alimentación, no medidas: se descartan y se mantiene el último valor bueno (como mucho 0,3 s). Quieto y sin pilas de motor no aparecen nunca; con pilas y en marcha sí, en los dos sensores. Revisar los conectores y poner un condensador de ≥ 10 µF entre VCC y GND de cada Sharp.
- En marcha, el izquierdo puede marcar 18–24 cm de forma constante mientras el robot avanza: no es un obstáculo (no se acerca), probablemente ve el suelo. Comprobar que el sensor esté horizontal.
- Color del obstáculo: el Sharp mide por triangulación y depende poco del color, pero el negro mate se vuelve ruidoso lejos y las superficies brillantes dan lecturas falsas. Calibrar con blanco o gris mate y comprobar con los obstáculos reales.

### CNY70: calibración oficial (2026-12-03)

**Estos son los umbrales que se usan a partir de ahora.** Medidos con `scripts/calibrar_cny.py`: robot apoyado en sus ruedas (sensor a su altura real), luz normal de la habitación, 2 s por superficie (≈ 300 lecturas por sensor). Guardados en `cny_umbrales.json`; `scripts/ver_cny.py` los muestra en directo.

| Sensor | Blanco | Negro | Contraste | **Umbral** | Suelo de casa (madera) |
|---|---|---|---|---|---|
| Derecho (A1) | 692 (2,23 V) | 69 (0,22 V) | 623 | **380** | 330 → NEGRO |
| Izquierdo (A2) | 710 (2,29 V) | 76 (0,25 V) | 634 | **393** | 343 → NEGRO |

- **Por debajo del umbral = NEGRO (sobre la línea).** Umbral = punto medio entre blanco y negro, uno por sensor.
- Margen de unas 310 cuentas a cada lado: la dispersión de cada superficie es de ±1–2 cuentas, así que la clasificación es muy robusta.
- **< 10 = sin señal**: LED apagado o cable suelto, no una medida (pasó el 2026-12-03 con el izquierdo por un cable mal puesto).
- El suelo de madera de casa se ve como NEGRO: para probar el sigue líneas hace falta una superficie blanca.
- La calibración anterior (2026-12-01: 970/486 y 842/321) se descartó: tenía los sensores con los nombres cambiados y otro montaje.
- Calibrar siempre **con la misma luz con la que se va a usar** (la luz ambiente suma señal) y con el robot apoyado. La altura manda: a 2–3 mm del suelo rinde mucho más que a 5 mm. Recalibrar en la pista el día de la prueba.

**Objetivo del día de la prueba: sigue líneas de una línea negra sobre una plataforma blanca.** Los dos CNY70 (24 mm entre centros, 153 mm por delante del eje) son los sensores de ese modo.

---

## 7. Geometría

| Parámetro | Valor |
|---|---|
| Diámetro de rueda | 65 mm (R = 32,5 mm) |
| Ancho total con ruedas | ≈149 mm |
| Distancia entre ruedas (L) | **Por medir** (centro a centro de la banda de rodadura) |
| Vía efectiva para girar | **113 mm** (calibrada con una vuelta de 360°; ver `06_control_velocidad.md`) |
| Avance por cuenta | 2π·R / CPR ≈ 0,17 mm (con CPR = 1200) |

---

## 8. Checklist antes de encender

- [ ] GND de la Bee unido a la línea − de pilas
- [ ] Jumpers ENA/ENB quitados, jumper de 5 V de la L298N puesto
- [ ] Tornillo +5V de la L298N vacío
- [ ] Encoders y CNY70 a 3,3 V; los dos Sharp a 5 V
- [ ] Líneas de pilas y 3,3 V separadas
- [ ] Jumpers J2, J11, J14, J18 puestos y SPI activado
- [ ] Sin puntas peladas que se toquen

---

## Anexo: registro de cables por color (tal como lo anotaste)

| Cable | Conexión |
|---|---|
| Amarillo izquierda | GND |
| Negro derecha | PWM1 (ENA) |
| Amarillo derecha | IN1 → B17 |
| Azul derecha | IN2 → B27 |
| Verde derecha | IN3 → B22 |
| Negro derecha (más arriba) | PWM0 (ENB) |
| Verde derecha (más arriba) | IN4 → B23 |
| Azul derecha breadboard | 3,3 V |
| Verde derecha breadboard | GND Bee |
| Verde motor izquierdo | B26 |
| Amarillo motor izquierdo | B21 |
| Amarillo motor derecho | B20 |
| Naranja motor derecho | B16 |
| Naranja sensor izquierdo | J8 → A0 |
| Marrón breadboard derecho | J15 → 2.º desde el borde |
| Blanco breadboard derecho | J15 → 3.º desde el borde |
| Gris breadboard derecho | J15 → 4.º desde el borde |
| Morado breadboard derecho | J15 → 5.º desde el borde |
| Negro breadboard derecho | J12 → A1 |
| Azul breadboard derecho | J12 → A2 |
