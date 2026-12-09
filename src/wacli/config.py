"""Configuración del robot: pines, inversiones y calibraciones.

Todos los números salen de docs/conexiones_robot.md y de los scripts que ya
funcionaban en el robot. Lo marcado como PROVISIONAL hay que medirlo con
`scripts/prueba_velocidad.py identificar` y copiar aquí el resultado.

Convenio de signos en todo el código: velocidad y PWM POSITIVOS = la rueda
gira hacia DELANTE (el robot avanza).
"""
from dataclasses import dataclass, field
import json
import math
import os


@dataclass
class MotorConfig:
    pin_in_a: int          # IN1 / IN3
    pin_in_b: int          # IN2 / IN4
    pin_en: int            # ENA / ENB (PWM)
    invert: bool           # True: intercambia IN_A/IN_B para que + sea hacia delante


@dataclass
class EncoderConfig:
    pin_a: int             # C1 (canal A)
    pin_b: int             # C2 (canal B)
    invert: bool           # True: cambia el signo de las cuentas


@dataclass
class FrictionConfig:
    """Modelo de rozamiento de una rueda en un sentido (PWM en fracción 0..1).

    u_static:  PWM que vence el rozamiento estático (arrancar desde parado).
    u_kinetic: PWM mínimo para que la rueda siga girando (rozamiento dinámico).
    kv:        PWM extra por cada mm/s de velocidad (pendiente del motor).
    Feedforward en marcha: u = u_kinetic + kv * |v|.
    """
    u_static: float
    u_kinetic: float
    kv: float


@dataclass
class WheelConfig:
    motor: MotorConfig
    encoder: EncoderConfig
    forward: FrictionConfig
    backward: FrictionConfig


@dataclass
class ControlConfig:
    """Parámetros del lazo de velocidad de cada rueda."""
    rate_hz: float = 50.0              # frecuencia del lazo
    # PI sobre el error de velocidad (salida en PWM 0..1, error en mm/s)
    kp: float = 0.0045                 # IMC: tau 0,75 s, K ~550 mm/s/PWM, lazo cerrado ~0,3 s
    ki: float = 0.006
    i_max: float = 0.35                # aporte máximo del integral (PWM)
    u_max: float = 1.0                 # PWM máximo
    # Perfil de la referencia
    accel_mm_s2: float = 500.0         # rampa de aceleración (protege pilas y engranajes)
    v_min_mm_s: float = 50.0           # velocidad mínima controlable (PROVISIONAL)
    # Estimación de velocidad
    speed_window_s: float = 0.06       # ventana de la derivada de las cuentas
    moving_mm_s: float = 8.0           # por encima de esto la rueda "se mueve"
    # Compensación de rozamiento estático (arranque)
    stopped_time_s: float = 0.15       # tiempo sin moverse en marcha -> volver a arrancar
    kick_rate_per_s: float = 3.0       # sube rápido: un escalón brusco despega mejor que una subida lenta
    u_kick_max: float = 1.0            # tope del PWM de arranque (girar sobre sí mismo necesita ~1,0)
    breakaway_counts: int = 3          # cuentas avanzadas en ARRANQUE para darla por despegada
    # Girar sobre sí mismo (ruedas en sentidos opuestos) arrastra las ruedas de lado: en marcha
    # hace falta ~0,8-1,0 de PWM (medido el 2026-12-01) en vez de 0,3-0,5 en recto.
    pivot_u_kinetic: float = 0.80
    # Velocidad mínima de cada rueda al girar sobre sí mismo (TurnController). A 50 mm/s el
    # rozamiento de arrastre lateral la para al final de cada giro y salta el empujón de arranque
    # (tirones, reintentos, ATASCO: calibración del 2026-12-08). tesoro.py la sube con --vel-min-giro.
    pivot_v_min_mm_s: float = 50.0
    # Protecciones (docs/05_seguridad_y_roadmap.md)
    stall_time_s: float = 1.5          # sin cuentas con PWM >= u_kinetic -> ATASCO
    mismatch_time_s: float = 0.3       # gira al revés de lo mandado -> DIRECCION
    cmd_timeout_s: float = 0.5         # watchdog: sin órdenes nuevas -> parar


@dataclass
class RobotConfig:
    left: WheelConfig
    right: WheelConfig
    control: ControlConfig = field(default_factory=ControlConfig)
    pwm_freq_hz: int = 1000
    wheel_diameter_mm: float = 65.0
    cpr: float = 1200.0                # cuentas x4 por vuelta de rueda (PROVISIONAL: el real es algo menor)
    # Distancia REAL por cada mm que dicen los encoders (mm_per_count usa el CPR provisional).
    # Medido 2026-12-08 con cinta: `prueba_velocidad.py recto 1000` -> 1003 mm según encoders,
    # 1460 mm reales -> 1,456. Sólo lo usan la odometría y la navegación (tesoro.py): el lazo de
    # velocidad, los giros (vía efectiva) y el sigue líneas se calibraron en "mm de encoder" y
    # siguen igual. Se puede cambiar por suelo con "escala_distancia" en suelos.json.
    # Comprobado 2026-12-08 con la escala 1,456: `recto 1000` (687 mm de encoder) recorrió 103 cm
    # reales -> 1,456 · 1,03 = 1,500.
    distance_scale: float = 1.500
    # Vía EFECTIVA para girar (calibrada, no la geométrica de 141,5 mm): con 141,5 una vuelta
    # de 360° según encoders fue ~450° reales (2026-12-01). 141,5 · 359,3 / 450 ≈ 113.
    # Incluye el error del CPR y cómo apoyan las ruedas al pivotar. Recalibrar con `girar 360`.
    # 2026-12-03 (mismo suelo de casa, giros a 60 °/s y control del centro reforzado): 4 giros
    # de -90° = 359,3° según encoders fueron ~390° reales (se pasó 20-40°) -> 101,5-106,8 mm.
    # Con 104: 354,4° según encoders fueron ~340° reales (corto 10-30°) -> 105,3-111,7 mm.
    # Valor que cumple las dos: 106.
    track_mm: float = 106.0            # valor por defecto; el del suelo elegido va en suelos.json
    # Vía para girar a cada lado (None = track_mm). Los giros a la izquierda y a la derecha no
    # derrapan igual (2026-12-03: con la misma vía, a la izquierda se quedaba corto).
    track_izq_mm: float = None
    track_der_mm: float = None
    floor: str = "por defecto"

    def track_for(self, angle_deg: float) -> float:
        """Vía efectiva para un giro de `angle_deg` (+ = izquierda, - = derecha)."""
        t = self.track_izq_mm if angle_deg > 0 else self.track_der_mm
        return t if t else self.track_mm

    @property
    def mm_per_count(self) -> float:
        return math.pi * self.wheel_diameter_mm / self.cpr


def default_config() -> RobotConfig:
    # Rozamiento EN EL SUELO, pilas nuevas, 2026-12-01 (`prueba_velocidad.py marcha` + ajuste de un
    # modelo de primer orden a la serie temporal). Constante de tiempo del robot ~0,75 s.
    #   izq: rozamiento en marcha 0,42 delante / 0,50 atrás, ~600 mm/s por unidad de PWM
    #   der: rozamiento en marcha 0,36 delante / 0,44 atrás, ~470 mm/s por unidad de PWM
    #   Despegar desde parado cuesta ~0,62-0,68 (el arranque automático sube más si hace falta).
    #   En la prueba de lazo cerrado funcionó mejor el rozamiento en marcha 0,06 por debajo del modelo
    #   (una vez lanzado, el rozamiento baja más): son los valores de abajo.
    izq_del = FrictionConfig(u_static=0.62, u_kinetic=0.36, kv=0.0016)
    izq_atr = FrictionConfig(u_static=0.62, u_kinetic=0.44, kv=0.0016)
    der_del = FrictionConfig(u_static=0.62, u_kinetic=0.30, kv=0.0021)
    der_atr = FrictionConfig(u_static=0.62, u_kinetic=0.38, kv=0.0021)
    # Comprobado en el suelo el 2026-12-01: B22/B23/B12 (IN3/IN4/ENB) mueve la rueda IZQUIERDA
    # y B17/B27/B13 (IN1/IN2/ENA) la DERECHA, al revés de lo que decía conexiones_robot.md.
    # Con las inversiones de abajo, PWM + hace avanzar las dos ruedas.
    cfg = RobotConfig(
        left=WheelConfig(
            motor=MotorConfig(pin_in_a=22, pin_in_b=23, pin_en=12, invert=False),
            # prueba manual y en marcha del 2026-12-01: el izquierdo cuenta + al avanzar
            encoder=EncoderConfig(pin_a=26, pin_b=21, invert=False),
            forward=izq_del,
            backward=izq_atr,
        ),
        right=WheelConfig(
            motor=MotorConfig(pin_in_a=17, pin_in_b=27, pin_en=13, invert=True),
            # prueba manual y en marcha del 2026-12-01: el derecho cuenta al revés
            encoder=EncoderConfig(pin_a=16, pin_b=20, invert=True),
            forward=der_del,
            backward=der_atr,
        ),
    )
    aplicar_suelo(cfg)
    return cfg


# ---------------------------------------------------------------------- perfiles de suelo
# Lo que depende del suelo (cuánto derrapan las ruedas al pivotar) va en suelos.json, en la
# raíz del proyecto: {"actual": "casa", "suelos": {"casa": {"track_mm": 106.0, ...}}}.
# El suelo se elige con la variable de entorno WACLI_SUELO o, si no está, con "actual".
# Un suelo nuevo se calibra en un minuto con scripts/calibrar_giro.py.
RUTA_SUELOS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "suelos.json")


def cargar_suelos(ruta: str = RUTA_SUELOS) -> dict:
    if not os.path.exists(ruta):
        return {"actual": None, "suelos": {}}
    with open(ruta, encoding="utf-8") as f:
        return json.load(f)


def suelo_actual(datos: dict = None):
    datos = datos if datos is not None else cargar_suelos()
    nombre = os.environ.get("WACLI_SUELO") or datos.get("actual")
    return nombre, datos.get("suelos", {}).get(nombre)


def aplicar_suelo(cfg: "RobotConfig") -> "RobotConfig":
    nombre, perfil = suelo_actual()
    if perfil:
        cfg.track_mm = float(perfil.get("track_mm", cfg.track_mm))
        cfg.track_izq_mm = perfil.get("track_izq_mm")
        cfg.track_der_mm = perfil.get("track_der_mm")
        cfg.distance_scale = float(perfil.get("escala_distancia", cfg.distance_scale))
        cfg.floor = nombre
    return cfg
