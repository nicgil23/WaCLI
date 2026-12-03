# 6. Control de velocidad de las ruedas (base de la pirámide)

Primera primitiva de la Capa 2: **mandar una velocidad en mm/s a cada rueda y que se cumpla**, sea cual sea el peso, el rozamiento o la carga de las pilas. Todo lo demás (PID de rumbo, `move_distance`, seguir la línea) se construye encima mandando velocidades, nunca PWM.

| Archivo | Qué hace |
|---|---|
| `src/wacli/config.py` | Pines, inversiones, rozamiento de cada rueda y ganancias |
| `src/wacli/hal/pi_motors.py` | L298N: sentido por IN, velocidad por PWM en EN, freno activo |
| `src/wacli/hal/pi_encoders.py` | Encoders x4 por interrupciones (`lgpio`) |
| `src/wacli/core/wheel_speed.py` | Lazo de velocidad de una rueda (sin hardware) |
| `src/wacli/core/drive.py` | Las dos ruedas en un hilo a 50 Hz, watchdog, freno activo y fallos |
| `src/wacli/core/motion.py` | Avanzar recto una distancia y girar un ángulo, corrigiendo con los encoders |
| `scripts/prueba_velocidad.py` | Pruebas en el robot |
| `tests/test_wheel_speed.py` | Tests con un motor simulado con rozamiento |
| `tests/test_motion.py` | Tests de recto y giro con un robot simulado de ruedas desiguales |

---

## 1. Cómo funciona

```
u = feedforward(v_ref) + PI(v_ref − v_medida)
```

| Pieza | Para qué |
|---|---|
| **Rampa** (500 mm/s²) | La referencia sube poco a poco: sin picos de corriente en las pilas ni golpes en los engranajes |
| **Feedforward** `u_kinetic + kv·|v|` | Manda directamente el PWM que se pierde en rozamiento. El PI solo corrige lo que el modelo no sabe |
| **PI con anti-windup** | El integral compensa peso, pendiente y pilas bajando. No acumula si el PWM está saturado y tiene tope (`i_max`) |
| **Arranque** (rozamiento estático) | Ver abajo |
| **Velocidad mínima** (50 mm/s) | Por debajo el motor va a tirones. Una orden menor (no nula) se sube a 50 y se avisa (`limited`). Una orden 0 siempre para |
| **Watchdog** (0,5 s) | Si nadie repite la orden, las ruedas paran |

### Arranque: el "empujón" automático

Una rueda parada necesita más PWM para despegarse (`u_static`, rozamiento estático) que para seguir girando (`u_kinetic`, rozamiento dinámico). Cada rueda tiene tres estados:

| Estado | Cuándo | PWM |
|---|---|---|
| `PARADO` | Orden 0 | 0 |
| `ARRANQUE` | Hay que moverse y los encoders dicen que la rueda no se mueve | Empieza en `u_static` y sube 0,5/s hasta 0,95 |
| `MARCHA` | La rueda ha avanzado 3 cuentas | Feedforward + PI |

- Si en `MARCHA` la rueda se queda clavada más de 0,15 s (velocidad muy baja, una alfombra, un escalón), vuelve sola a `ARRANQUE`.
- El empujón depende de **lo que miden los encoders**, no de un temporizador: dura lo justo y se repite solo cuando hace falta.

### Fallos (paran las dos ruedas)

| Fallo | Cuándo | Qué revisar |
|---|---|---|
| `ATASCO` | PWM ≥ `u_kinetic` y ni una cuenta en 1 s | Rueda bloqueada, pilas, cable del motor |
| `DIRECCION` | La rueda gira al revés de lo mandado durante 0,3 s | Inversión de motor o encoder mal puesta (el lazo se volvería inestable) |

Tras un fallo el robot no se mueve hasta llamar a `clear_fault()`.

---

## 2. Uso desde código

```python
from wacli.core.drive import Drive

with Drive() as robot:
    robot.set_velocity(150, 0)       # 150 mm/s recto; omega en rad/s (+ = izquierda)
    robot.set_wheel_speeds(100, 200) # o cada rueda por separado
    # repetir la orden cada < 0,5 s; robot.status() da estado, v, PWM y fallo
    robot.stop()                     # con rampa; emergency_stop() frena en seco
```

Convenio: velocidad y PWM **positivos = hacia delante**.

---

## 3. Pruebas en el robot

En la Raspberry, desde `~/WaCLI/scripts`. Cerrar antes `test_encoders.py` (ocupa los pines de los encoders).

| Paso | Comando | Robot |
|---|---|---|
| 1. Sentidos | `python3 prueba_velocidad.py sentido` | Ruedas en el aire |
| 2. Rozamiento | `python3 prueba_velocidad.py identificar` | Ruedas en el aire |
| 3. Lazo cerrado | `python3 prueba_velocidad.py escalones` | En el aire, o en el suelo con `--suelo` |
| 3b. Velocidad fija | `python3 prueba_velocidad.py velocidad 120` | Ídem |

- `sentido`: gira cada rueda 0,5 s hacia delante. Si la rueda va hacia atrás, cambiar `invert` de su **motor y encoder**. Si solo el encoder cuenta al revés, cambiar `invert` del **encoder**.
- `identificar`: sube y baja el PWM en escalones y escribe los valores de `FrictionConfig` para pegar en `config.py`.
- `escalones` y `velocidad` guardan la telemetría a 50 Hz en `~/WaCLI/logs/*.csv`.
- Tests sin robot (en el PC): `python -m unittest discover -s tests -v`.

---

## 4. Estado y valores actuales

| Parámetro | Valor | Origen |
|---|---|---|
| Emparejamiento motor ↔ encoder | Izq.: motor B22/B23/B12 + encoder B26/B21 · Der.: motor B17/B27/B13 + encoder B16/B20 | Comprobado en el suelo, 2026-12-01 |
| Inversión de motores | Derecho (B17/B27) invertido | Comprobado: con esto el robot avanza |
| Inversión de encoders | Derecho invertido | Prueba manual y en marcha, 2026-12-01 |
| `u_static` (despegar) | 0,62 (el arranque automático sube hasta 0,95) | Suelo: despega con 0,62–0,68 |
| `u_kinetic` izq. delante / atrás | 0,36 / 0,44 | Modelo ajustado − 0,06 (iteración en el suelo) |
| `u_kinetic` der. delante / atrás | 0,30 / 0,38 | Ídem |
| `kv` izq. / der. | 0,0016 / 0,0021 PWM por mm/s | Modelo ajustado (`marcha`) |
| Constante de tiempo del robot | ~0,75 s | Modelo ajustado |
| `kp` / `ki` | 0,0045 / 0,006 | IMC con lazo cerrado de ~0,3 s |
| Rampa de aceleración | 500 mm/s² | 300 se probó y fue peor |
| CPR | 1200 | Provisional: el real es algo menor |

> En el suelo **despegar cuesta casi el doble que mantenerse** (0,62 frente a 0,30–0,44). Por eso el control tiene dos regímenes: arranque y marcha.

### Resultados en el suelo (2026-12-01, `escalones --suelo`)

| | Pico medio | Error medio (2.ª mitad de cada escalón) | Escalones completados |
|---|---|---|---|
| Ganancias iniciales, pilas gastadas | +50–80 % | 40–60 mm/s | 4 de 6 (`ATASCO` por pilas) |
| Modelo ajustado + `kp` 0,0045 | +32 % | 19,9 mm/s | 6 de 6 |
| Rozamiento −0,06 (**actual**) | +28 % | 17,3 mm/s | 6 de 6 |
| Rampa 300 mm/s² | +29 % | 21,3 mm/s | 6 de 6 (descartado) |

- Con pilas nuevas el robot necesita menos PWM para la misma velocidad (85 % frente a 86–99 % para 100 mm/s) y no se queda sin fuerza.
- Queda un **sobrepico de ~30 % al arrancar**: al despegar, el rozamiento cae de golpe de ~0,62 a ~0,35 y el robot se embala un momento. Pendiente de mejorar.
- La medida de velocidad tiene ruido de ±10–20 mm/s; entre dos pruebas iguales las cifras cambian algunos mm/s.

### Cómo probar en el suelo

- `marcha` mide el rozamiento en marcha: en cada escalón da un empujón para despegar, mantiene el PWM fijo y vuelve marcha atrás. Guarda la serie a 100 Hz en `logs/` para ajustar el modelo.
- `escalones --suelo` hace ida y vuelta (100, 200 y 60 mm/s), sin alejarse más de ~30 cm del punto de partida.
- `-y` no pide confirmación, para lanzarlo por SSH.
- Para probar en el suelo hay que mover **las dos ruedas**: una sola no mueve el robot.

---

## 5. Avanzar recto y girar (`core/motion.py`)

```python
from wacli.core.drive import Drive
from wacli.core.motion import move_straight, turn

with Drive() as robot:
    move_straight(robot, 300, 120)   # 300 mm adelante a 120 mm/s (negativo = atrás)
    turn(robot, 90, 90)              # 90° a la izquierda a 90 °/s (negativo = derecha)
```

### Recto

- **Rumbo**: el desvío es proporcional a lo que una rueda ha avanzado más que la otra (`sR − sL`). Un PID sobre esa diferencia frena la rueda adelantada y acelera la otra. El desvío se corrige en cuanto aparece y no se acumula.
- **Distancia**: frena progresivamente al acercarse (150 mm/s²) y termina con freno activo (0,15 s) para no seguir por inercia.
- Ganancias del rumbo: `kp_h` 2, `ki_h` 0,4, `kd_h` 0,6. Con `kp_h` 4 y sin derivativo el rumbo oscilaba ±3° (cada rueda tarda ~0,5 s en cambiar de velocidad).

### Giro sobre sí mismo

- Ángulo medido con los encoders: `θ = (sR − sL) / vía`. Perfil de velocidad angular que frena al acercarse y **para antes** según la velocidad de giro medida (si no, la inercia lo pasa ~9°).
- Otro lazo mantiene `(sL + sR) / 2 ≈ 0`: gira sobre su centro sin desplazarse.
- **Girar sobre sí mismo cuesta mucho más que avanzar**: en marcha hace falta 0,8–1,0 de PWM (en recto, 0,3–0,5). Cuando las ruedas van en sentidos opuestos, el control usa `pivot_u_kinetic = 0,80`. Si no, al despegar bajaba la potencia y se volvía a clavar.
- Si se queda fuera de tolerancia (1,5°) o se clava a mitad (`ATASCO`), repite con un nuevo empujón (hasta 4 intentos) mientras el intento anterior haya avanzado algo.
- **Velocidad de giro: 60 °/s** (`TURN_SPEED`). A 90 °/s se pasaba y derrapaba más; los avances siguen a 200 mm/s.
- **Centro del giro reforzado** (2026-12-03): en una patrulla de 20 giros, con el control del centro débil, la rueda izquierda hacía 98 mm y la derecha 68 (teórico 89): el robot se desplazaba ~15 mm al girar y el ángulo real variaba. Ahora `k_center = 5` con un límite que depende de la velocidad de giro, para no dejar una rueda casi parada.
- **`turn_safe()`: giro con recuperación.** Si se atasca (p. ej. tocando un obstáculo), retrocede 5 cm y gira lo que falta, hasta 2 veces. Si aun así no gira, devuelve el fallo y la estrategia **no sigue como si hubiera girado**. Lo usan `explore()` y `scripts/patrulla.py`.

### Calibración de la vía efectiva: depende del SUELO

Los encoders miden cuánto gira cada rueda, no cuánto derrapan. La **vía efectiva** (`track_mm`) convierte eso en grados reales e incluye el derrape, el error del CPR y cómo apoyan las ruedas: **cambia con el suelo** (y con la velocidad de giro). Con la vía geométrica (141,5 mm), una vuelta de 360° según los encoders fue ~450° reales.

**Izquierda y derecha no derrapan igual**, así que cada suelo guarda una vía por lado (`track_izq_mm`, `track_der_mm`; `RobotConfig.track_for(ángulo)` elige la del giro). **Perfiles de suelo** en `suelos.json` (raíz del proyecto). `default_config()` carga el suelo `actual`, o el que diga la variable de entorno `WACLI_SUELO`:

| Suelo | Vía efectiva | Cómo se midió |
|---|---|---|
| `casa` (actual) | **derecha 106 mm, izquierda 103 mm** | 2026-12-03, a 60 °/s. Derecha (4 × −90°): con 113 se pasó ~30°, con 104 corto ~20°, con 106 casi perfecto. Izquierda (4 × +90°), vía exacta deducida de cada prueba: 103,2 / 101,6 / 102,4 / 104,3 mm → media 103. **Confirmado: con 103 (izq.) y 106 (der.) las dos vueltas de 4 × 90° quedan mirando igual que al empezar** |
| `casa_antiguo` | 113 mm | 2026-12-01, giros a 90 °/s y centro débil. Ya no se usa |
| clase | **sin calibrar** | Con 113 mm giraba algo más de 90° |

**Calibrar un suelo nuevo (1-2 minutos, hacerlo en clase y en la pista el día de la prueba):**

```
python3 ~/WaCLI/scripts/calibrar_giro.py --suelo clase                    # derecha y luego izquierda
python3 ~/WaCLI/scripts/calibrar_giro.py --suelo clase --lado izquierda   # sólo un lado
```

Para cada lado hace 4 giros de 90°, preguntas cuántos grados se ha pasado (+) o quedado corto (−), recalcula `vía_nueva = vía · ángulo_encoders / ángulo_real`, repite para comprobar y guarda el suelo como actual. Con un error de vista de ±10° en 360° la vía queda a ±3 %.

**Cuándo parar de ajustar:** en casa, cuatro calibraciones seguidas del lado izquierdo dieron vías exactas de 101,6 a 104,3 mm (±1 mm ≈ ±4-6° por vuelta, ±1,5° por giro de 90°). Por debajo de eso es derrape aleatorio: se toma la **media** de varias pruebas en vez de corregir con la última.

**Límite de este método:** con encoders solo se corrige el error medio del suelo; el derrape que varía de un giro a otro no se ve. Para giros exactos en cualquier suelo haría falta un **giroscopio** (p. ej. MPU-6050, I2C): mide el giro real del chasis.

### Resultados en el suelo (2026-12-01)

| Prueba | Encoders | Visto |
|---|---|---|
| Recto 300 mm adelante y atrás | 303 / 302 mm, desvío +1,3° / +0,3° | Recto y vuelve al sitio |
| 6 giros (±90°, ±45°, ±30°) | Error ≤ 1,9° en los 6 | — |
| Vuelta de 360° (vía 113 mm) | 358,7° | Queda mirando igual que al principio |
| Giro de −90° | 90,4° | Un cuarto de vuelta |

### Pruebas

- `python3 prueba_velocidad.py recto 300 120`: avanza 300 mm a 120 mm/s (negativo = atrás).
- `python3 prueba_velocidad.py girar 90 90`: gira 90° a 90 °/s (negativo = derecha). Muestra el ángulo de cada intento.
- `python3 scripts/patrulla.py --segundos 150`: avanza, se para ante obstáculos (< 8 cm, confirmado parado) y gira 90° a la derecha sin parar; registra Sharp, CNY y encoders y analiza giros, avances y coherencia de los Sharp.

### Pendiente

- **La distancia en recto no se ha comprobado con regla.** Si el CPR real es menor que 1200, el robot recorre algo más de lo que dicen los encoders.
- El arranque al girar a la **derecha** está al límite de fuerza: depende del suelo y de las pilas.
