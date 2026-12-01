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
| CNY70 izquierdo | **A1 / CH1** | 3,3 V |
| CNY70 derecho | **A2 / CH2** | 3,3 V |
| Sharp derecho (amarillo = Vo) | **A3 / CH3** | Rojo → **5 V**, negro → GND |

- Jumpers del MCP3008: **J2, J11, J14, J18**. SPI activado.
- El Sharp **nunca** a un pin digital (Bxx): su salida es analógica (~0,5–2,3 V) y un GPIO la lee siempre como 0.
- SPI: `/dev/spidev0.0`, 1 MHz, Vref = 3,3 V.

### Cableado de cada CNY70 (red de resistencias de la Bee)

| Pata CNY70 | Izquierdo | Derecho |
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

### Sharp izquierdo (A0)

| Distancia | Tensión media | ADC |
|---|---|---|
| 4 cm | 2,340 V | 725 |
| 5 cm | 2,025 V | 628 |
| 10 cm | 1,115 V | 346 |
| 15 cm | 0,625 V | 194 |
| 20 cm | 0,539 V | 167 |
| 25 cm | 0,482 V | 149 |

- Curva ajustada: **d = 10,41 · V^(−1,077)** (d en cm, V en voltios).
- En código: interpolación lineal sobre la tabla. Aviso de obstáculo a **< 10 cm**.
- No fiable por debajo de ~4 cm.

### Sharp derecho (A3)

**Pendiente de calibrar** (falta regla). Mientras tanto usa la tabla del izquierdo, y eso no es correcto.

| Mismo objeto delante | ADC izquierdo | ADC derecho | Diferencia |
|---|---|---|---|
| ~8 cm | 416 | 446 | +7 % |
| ~13 cm | 263 | 277 | +5 % |
| ~14 cm | 222 | 240 | +8 % |
| ~16 cm | 186 | 210 | +13 % |

- El derecho da siempre un ADC **más alto** que el izquierdo, y la diferencia crece con la distancia. Hay que hacerle **su propia tabla** (4, 5, 10, 15, 20, 25 cm), igual que la del izquierdo.
- Hasta ~15 cm los dos coinciden (< 1 cm de diferencia). **Por encima de ~16 cm no coinciden**: la curva es muy plana (de 15 a 25 cm solo cambian ~45 cuentas de ADC) y cada sensor da entre 4 y 6,5 cm distinto.
- Los dos sensores tienen **picos sueltos de ~725** (lectura de 4 cm) que no son reales. La mediana los filtra; no usar lecturas sueltas.
- Prueba: `python3 test_sharp.py` en la Raspberry (`--continuo` para medir sin parar).

### CNY70 (media de 100 lecturas, ADC 0–1023)

| Sensor | Blanco | Negro | Umbral |
|---|---|---|---|
| Izquierdo (A1) | 970,5 | 485,7 | **728,1** |
| Derecho (A2) | 841,9 | 320,5 | **581,2** |

- **Por debajo del umbral = sobre la línea negra.**
- Usar un umbral **distinto para cada sensor**.
- Cara del sensor a ~3 mm del suelo (rango útil 0–5 mm).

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
