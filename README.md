# PRUEBAS — tracción ESP32 + L298N + encoders

Banco de pruebas para mover las dos ruedas desde el monitor serial y comprobar
encoders y sentido de giro.

## Estructura

```
PRUEBAS/
├── platformio.ini          # placa, velocidad del monitor y filtro de teclado
├── include/
│   ├── roomba_config.h     # pines y constantes (todo lo ajustable)
│   ├── roomba_encoders.h   # lectura de encoders con el PCNT del ESP32
│   ├── roomba_motors.h     # PWM del L298N (LEDC)
│   └── roomba_settings.h   # ajustes persistentes en NVS (no se usa en la prueba)
├── src/main.cpp            # programa: WASD + PWM compartido + telemetría
└── monitor/filter_direct.py# envía cada tecla al instante (sin Enter)
```

## Conexiones

| Función | GPIO | Nota |
|---|---|---|
| Motor izquierdo ENA | 23 | PWM (quita el jumper ENA) |
| Motor izquierdo IN1 / IN2 | 16 / 17 | sentido de giro |
| Motor derecho ENB | 32 | PWM (quita el jumper ENB) |
| Motor derecho IN3 / IN4 | 33 / 14 | sentido de giro |
| Encoder izquierdo A / B | 18 / 19 | 4.7 kΩ a 3.3 V |
| Encoder derecho A / B | 34 / 35 | 4.7 kΩ a 3.3 V |
| MPU6050 SDA | 21 | I2C, 400 kHz |
| MPU6050 SCL | 22 | I2C, 400 kHz |
| MPU6050 VCC / GND | 3V3 / GND | no alimentar a 5 V |

> **Importante:** GPIO 34 y 35 son **solo entrada** en el ESP32. No pueden
> gobernar un motor; sirven para el encoder. Los motores van al L298N por
> 23/16/17 y 32/33/14.

### Pines libres que NO conviene usar para motores

- **GPIO12 (MTDI):** fija el voltaje de la flash al arrancar. Si el driver lo
  mantiene en alto, la placa no arranca.
- **GPIO15 (MTDO) y GPIO5 (VSPI CS):** son "strapping"; un nivel bajo al encender
  puede meter la ESP32 en modo descarga o silenciar el arranque.
- **GPIO4:** reservado para el pulsador.

Por eso el motor derecho va a **32 (ENB), 33 (IN3) y 14 (IN4)**: salidas normales,
sin funciones de arranque y sin chocar con encoders (18/19, 34/35), I2C (21/22),
ventilador (13) ni LED (2).

Tierra común entre ESP32, L298N y batería. Alimenta el L298N con la batería,
nunca desde el pin 3V3/5V de la placa.

### Sentido de giro

Cada motor se ajusta con su flag, sin recablear:

| Motor | Pines | Flag | Valor actual |
|---|---|---|---|
| Izquierdo | 23/16/17 | `LEFT_MOTOR_INVERT` | `false` (funciona, no se toca) |
| Derecho | 32/33/14 | `RIGHT_MOTOR_INVERT` | `false` |

Ambos motores parten del mismo PWM mínimo de arranque (0.60). Durante el avance
recto, la realimentación de encoders puede aumentar o reducir el PWM derecho
para igualar la velocidad de las ruedas.

- Si una rueda vuelve a girar al revés, cambia su `*_MOTOR_INVERT`.
- Al arrancar, el monitor imprime el estado de las inversiones para confirmarlo.

## Uso

```powershell
pio run -t upload
pio device monitor
```

### Interfaz web por WebSocket

Después de arrancar, conecta el teléfono o la computadora a la red Wi-Fi
`Roomba-UAMM` (clave `roomba-grid`) y abre `http://192.168.4.1`. La página
muestra las RPM de ambas ruedas y el ángulo del MPU6050. Incluye botones para
avanzar 0,50 m, detenerse y girar 90° a la izquierda, 90° a la derecha o 180°
a la derecha. El avance de 0,50 m se calcula con el promedio de los dos
encoders sanos; si uno falla, usa el otro. Los giros
requieren que el MPU6050 haya calibrado correctamente al arrancar. Si se
desconecta el navegador, el movimiento se detiene.
El deslizador de potencia limita en tiempo real el PWM máximo de ambas ruedas
(desde el mínimo de arranque hasta el máximo seguro configurado). Baja el límite
si los giros se pasan; súbelo si no alcanzan el ángulo.

La distancia de avance se configura con `WEB_ADVANCE_DISTANCE_M` en
`include/roomba_config.h`. El servidor HTTP usa el puerto 80 y el WebSocket el
puerto 81.

#### Planificador de ruta

La matriz 6×6 permite alternar entre marcar obstáculos, seleccionar la celda
inicial y agregar o quitar puntos de ruta (se visitan en el orden numerado).
Elige la orientación inicial y calcula con A*, BFS, UCS o DFS. Cada movimiento
entre celdas usa la distancia configurada en `WEB_ADVANCE_DISTANCE_M`; cada
cambio de dirección se ejecuta con la IMU. Para ejecutar, el MPU6050 debe estar
calibrado, el robot debe estar físicamente en la celda inicial y alineado con
la orientación elegida. No se requieren sensores de obstáculos: los marcas
manualmente en la matriz. La ejecución usa los encoders para medir el avance y
el MPU6050 para los giros; mantén despejado el recorrido y supervisa la
ejecución. El botón PARAR interrumpe la ruta.

Todos los movimientos tienen costo unitario, por lo que UCS y BFS calculan
rutas óptimas equivalentes. DFS puede encontrar una ruta más larga.
Durante la ejecución, la matriz muestra la posición estimada, la flecha de
orientación y las celdas recorridas usando odometría de ambos encoders. Esta
visualización no usa el rumbo de la IMU y puede acumular deriva por deslizamiento
o por una calibración imprecisa de `CUENTAS_POR_VUELTA`.

Teclas:

| Tecla | Acción |
|---|---|
| `w` | avanzar |
| `s` | retroceder |
| `a` | girar a la izquierda |
| `d` | girar a la derecha |
| `x` o espacio | parar |
| `+` / `-` | subir / bajar la velocidad (0.04–0.25 m/s) |
| `,` / `.` | ajustar el factor izquierdo del PWM compartido |
| `[` / `]` | ajustar el factor derecho del PWM compartido |
| `t` | telemetría on/off |
| `r` | poner a cero el ángulo de la IMU |
| `h` | ayuda |
| `1` / `3` | probar solo la rueda izquierda (adelante / atrás) |
| `2` / `4` | probar solo la rueda derecha (adelante / atrás) |

El movimiento se mantiene hasta que pulses otra tecla: no hay parada por
tiempo (se puede activar con `TEST_COMMAND_TIMEOUT_MS` en `roomba_config.h`).

Ejemplo de telemetría (cada 0,5 s):

```
[ 12.34s] obj L=+0.120 R=+0.120 | real L=+0.118 R=+0.121 m/s | PWM L=+0.43 R=+0.44
          RPM L=+34.7 R=+35.5 | cuentas L=1234 R=1230
          IMU: angulo +45.6 deg | giro +12.3 deg/s
```

- `angulo`: rumbo acumulado en grados (−180…+180), integrado del giroscopio Z.
- `giro`: velocidad angular instantánea en °/s.
- `Encoder L/R` en el monitor indica `SIN PULSOS` si un motor está activo y no
  llegan cuentas; RPM y cuentas se muestran por separado para cada lado. El
  encoder derecho en GPIO 34/35 necesita pull-ups externos de 4.7 kΩ a 3.3 V.
- `RPM` es la velocidad del **eje de salida** (la rueda), calculada con
  `CUENTAS_POR_VUELTA` y `WHEEL_RADIUS_M`. Para saber las rpm del motor, multiplica
  por la reducción de la caja (por ejemplo ×34 o ×100 según el JGB37-520).

### IMU MPU6050

- Se calibra el sesgo del giroscopio al arrancar (robot quieto, ~1.5 s).
- Sin magnetómetro el ángulo **deriva** poco a poco; pulsa `r` para ponerlo a 0
  antes de cada prueba.
- Si al girar a la izquierda el ángulo baja y quieres que suba, cambia
  `IMU_YAW_SIGN` en `roomba_config.h` (ahora −1).
- Si no aparece la línea `IMU:` al arrancar, revisa el cableado y el mensaje
  `MPU6050 no responde`.

## Ajustes

En `include/roomba_config.h`:

- `TEST_SPEED_DEFAULT`, `TEST_SPEED_MIN/MAX`, `TEST_SPEED_STEP`.
- `CUENTAS_POR_VUELTA` (por defecto 1496) y `WHEEL_CIRCUMFERENCE_M` (0.34 m):
  sin estos valores la velocidad medida no cuadra.
- `WHEEL_BASE_M` (0.25 m) se usa para la odometría de los giros, no para medir
  el avance recto. Si el robot no recorre 50 cm, mide la distancia real y
  calibra `CUENTAS_POR_VUELTA` con:
  `nuevo_valor = valor_actual * 0.50 / distancia_real_en_metros`.
- `LEFT_MOTOR_INVERT` / `RIGHT_MOTOR_INVERT`: si una rueda gira al revés.
- `LEFT_ENC_INVERT` / `RIGHT_ENC_INVERT`: si al avanzar las cuentas bajan.

### PWM compartido entre ruedas

La potencia base se calcula de forma compartida, con un mínimo de arranque de
`MOTOR_MIN_START_DUTY` (0.60). En avance recto, si ambos encoders funcionan y
las consignas son iguales, el firmware corrige el PWM derecho mediante un
control PI para igualar las velocidades medidas. En giros y pruebas de una
rueda no aplica esa corrección. El valor inicial de consigna es 0,12 m/s. Los
trims ajustan el promedio usado para calcular la potencia base:

```cpp
constexpr float LEFT_SPEED_TRIM_DEFAULT  = 1.00f;
constexpr float RIGHT_SPEED_TRIM_DEFAULT = 1.00f;
```

Los trims se ajustan **en caliente**, sin recompilar, en pasos de 0.05 (0.30–2.00):

| Teclas | Rueda | Efecto |
|---|---|---|
| `,` | factor izquierdo | reduce el PWM común |
| `.` | factor izquierdo | aumenta el PWM común |
| `[` | factor derecho | reduce el PWM común |
| `]` | factor derecho | aumenta el PWM común |

Deja ambos trims en `1.00` para que el control de avance recto intente igualar
las cuentas por intervalo entre las ruedas.

### Límite de PWM y motor JGB37-520 (12 V) con L298N

Ambos motores comparten el mismo límite de duty:

```cpp
constexpr float LEFT_MOTOR_MAX_DUTY  = MOTOR_MAX_DUTY;  // 0.94
constexpr float RIGHT_MOTOR_MAX_DUTY = MOTOR_MAX_DUTY;  // 0.94
```

El límite máximo es igual para los dos motores; el PWM derecho puede ajustarse
durante el avance recto para compensar diferencias de velocidad.

Con un JGB37-520 de 12 V el techo real lo pone la alimentación, no el software:

- El **L298N pierde ~2 V** (más cuanto más corriente). Con batería 2S (8.4 V)
  el motor solo ve ~6.4 V, es decir, más o menos la mitad de su tensión nominal.
  Para aprovechar el motor hace falta **3S (11.1 V)** o una fuente de 12 V.
- El L298N aguanta ~2 A por canal con disipador. El JGB37-520 puede pedir más
  en arranque o atasco: si el disipador quema, el driver limita antes que el motor.
- Con alimentación ≤ 12.6 V, el 100 % de PWM es seguro para un motor de 12 V.

Si con `PWM R=+1.00` la rueda derecha sigue más lenta que la izquierda, el
límite es eléctrico (batería, caída del L298N o el propio motor), no el firmware.

## Si algo no va

- **`SIN PULSOS` en la telemetría**: el encoder no llega o falta el pull-up de
  4.7 kΩ; revisa A/B y tierra.
- **Las cuentas bajan al avanzar**: cambia el `*_ENC_INVERT` de esa rueda.
- **Una rueda se acelera sola o gira al revés**: revisa la orientación del motor
  y del encoder (`*_MOTOR_INVERT` y `*_ENC_INVERT`); el firmware detecta cuentas
  contrarias a la consigna y detiene los motores.
- **Una rueda va al contrario**: cambia el `*_MOTOR_INVERT` de esa rueda.
- **No anda y el PWM sube al máximo**: revisa la alimentación del L298N y el
  jumper ENA/ENB.
- **El monitor no manda las teclas solas**: comprueba que existe
  `monitor/filter_direct.py` y que `platformio.ini` tiene `monitor_filters = direct`.
