#pragma once
// ============================================================================
//  Roomba cuadrícula — Propuesta A
//  ESP32 DevKit V1 + L298N + 2 motorreductores con encoder de cuadratura + MPU6050.
//  Pines, constantes físicas y valores por defecto.
//  Lo marcado con (NVS) se puede cambiar desde la interfaz web sin recompilar.
//  Sin monitor de batería ni zumbador (GPIO 32 queda libre).
// ============================================================================
#include <stdint.h>

// ---------------------------------------------------------------- Motores (L298N)
// Cableado real del robot:
//   Motor izquierdo: ENA = 23, IN1 = 16, IN2 = 17   (funciona, no se toca)
//   Motor derecho:   ENB = 32, IN3 = 33, IN4 = 14   (reubicado a pines seguros)
// Quita los puentes (jumpers) ENA y ENB del módulo: el PWM entra por esos pines.
// Por qué NO usar los pines libres 12, 15 ni 5 para un motor:
//   GPIO12 (MTDI) fija el voltaje de la flash al arrancar; si el driver lo sube,
//   la placa no arranca. GPIO15 (MTDO) y GPIO5 (VSPI CS) también son "strapping":
//   un nivel bajo al encender puede meter la ESP32 en modo descarga o callar el boot.
//   GPIO4 queda reservado para el pulsador. 32, 33 y 14 son salidas limpias.
//   (GPIO33 figura como PIN_MPU_INT más abajo, pero esa interrupción no se usa
//    en esta prueba; si algún día la conectas, mueve IN3 a otro GPIO libre).
// OJO: GPIO 34 y 35 son SOLO ENTRADA en el ESP32 (no pueden gobernar un motor).
// Esos pines quedan para los encoders; ver la sección siguiente.
constexpr int PIN_L_EN = 23;   // ENA, PWM motor izquierdo
constexpr int PIN_L_IN1 = 16;  // IN1
constexpr int PIN_L_IN2 = 17;  // IN2
constexpr int PIN_R_EN = 32;   // ENB, PWM motor derecho
constexpr int PIN_R_IN1 = 33;  // IN3
constexpr int PIN_R_IN2 = 14;  // IN4

constexpr uint32_t PWM_FREQ_HZ = 2000;  // 2 kHz: el L298N (bipolar) conmuta lento
constexpr uint8_t PWM_BITS = 10;        // 0..1023
constexpr uint8_t LEDC_CH_L = 0, LEDC_CH_R = 1;

// Límite de voltaje en el motor (motores de 6 V). Sin medir la batería se supone la peor
// condición: 2S recién cargada (8.4 V) menos la caída típica del L298N (~2 V).
//   duty máx = MOTOR_V_MAX / (BATT_V_FULL − L298N_DROP_V) = 6 / 6.4 ≈ 0.94
constexpr float MOTOR_V_MAX = 6.0f;
constexpr float BATT_V_FULL = 8.4f;
constexpr float L298N_DROP_V = 2.0f;
constexpr float MOTOR_MAX_DUTY = MOTOR_V_MAX / (BATT_V_FULL - L298N_DROP_V);
constexpr float MOTOR_MIN_START_DUTY = 0.60f;  // mínimo base para ambos motores

// Duty máximo seguro por motor.
constexpr float LEFT_MOTOR_MAX_DUTY = MOTOR_MAX_DUTY;   // 0.94
constexpr float RIGHT_MOTOR_MAX_DUTY = MOTOR_MAX_DUTY;  // 0.94

// Si un motor avanza al revés, cambia su INVERT en vez de recablear.
// Izquierdo (23/16/17): ya gira bien, NO se toca.
// Derecho (32/33/14): su cableado va al revés que el izquierdo, así que se
// invierte solo por software con su flag.
constexpr bool LEFT_MOTOR_INVERT = false;
constexpr bool RIGHT_MOTOR_INVERT = false;

// ---------------------------------------------------------------- Encoders de cuadratura
// Cableado de este robot: rueda DERECHA en GPIO 34/35, rueda IZQUIERDA en GPIO 18/19.
// Ninguno de estos GPIO tiene pull-up interno: pon 4.7 kΩ a 3.3 V en cada canal.
// GPIO 34/35 son solo entrada (perfecto para encoder, nunca para motor).
constexpr int PIN_ENC_R_A = 34;
constexpr int PIN_ENC_R_B = 35;
constexpr int PIN_ENC_L_A = 18;
constexpr int PIN_ENC_L_B = 19;
// Si al avanzar una cuenta baja (se ve en la telemetría), cambia su INVERT o intercambia A y B.
// Izquierdo: su encoder cuenta en negativo al avanzar (visto en telemetría), así que se invierte.
constexpr bool LEFT_ENC_INVERT = true;
constexpr bool RIGHT_ENC_INVERT = false;
// Ejemplo de la propuesta: 11 pulsos/vuelta del motor × reducción 34 × 4 flancos = 1496.
// Confírmalo con la hoja de datos de tu motor y con 10 vueltas marcadas a mano.
constexpr float CUENTAS_POR_VUELTA = 1250.0f;  // (NVS)
constexpr uint16_t ENC_FILTER_APB = 500;       // filtro PCNT: 500 ciclos de 80 MHz = 6.25 µs
constexpr uint32_t ENC_STILL_MS = 100;         // sin cuentas en 100 ms → rueda quieta

// ---------------------------------------------------------------- Geometría
// Medidas reales del robot:
//   circunferencia de la rueda = 34 cm (0.34 m) -> radio = 0.34 / (2π) ≈ 0.0541 m
//   distancia entre centros de ruedas = 25 cm (0.25 m)
constexpr float WHEEL_CIRCUMFERENCE_M = 0.21f;  // (NVS) vuelta completa de la rueda
constexpr float WHEEL_RADIUS_M = 0.034f;     // (NVS) = 0.34 / (2 * PI) con más precisión
constexpr float WHEEL_BASE_M = 0.25f;             // (NVS) entre centros de las llantas (25 cm)
constexpr float CELL_SIZE_M = 0.50f;

// ---------------------------------------------------------------- MPU6050 (GY-521)
constexpr int PIN_SDA = 21;
constexpr int PIN_SCL = 22;
constexpr int PIN_MPU_INT = 33;           // dato listo; opcional, no se usa por ahora
constexpr uint32_t I2C_FREQ = 400000;     // 400 kHz
constexpr uint16_t I2C_TIMEOUT_MS = 10;
constexpr uint8_t IMU_I2C_ADDRESS = 0x68; // AD0 en bajo (0x69 si AD0 en alto)
// +1 si el chip está con el eje Z hacia arriba (componentes arriba). Si al girar a la
// izquierda el rumbo baja, pon −1.
constexpr float IMU_YAW_SIGN = 1.0f;
constexpr uint16_t IMU_CAL_SAMPLES = 500;   // muestras para el sesgo b_z
constexpr float IMU_CAL_MAX_STD_DPS = 0.5f; // más ruido que esto = el robot se movió
constexpr float GYRO_BETA = 0.95f;          // (NVS) peso del giroscopio en el filtro complementario

// ---------------------------------------------------------------- Interfaz física
constexpr int PIN_BUTTON = 4;  // paro / inicio, INPUT_PULLUP
constexpr int PIN_LED = 2;     // LED de la placa
// Ventilador: el GPIO solo manda la señal SIG del módulo MOSFET (D13). La carga va
// entre V+ y V− del módulo y comparte tierra con la ESP32; nunca se alimenta del GPIO.
constexpr int PIN_FAN = 13;
constexpr uint16_t FAN_HOLD_MS = 1000;  // sigue encendido 1 s tras dejar de detectar movimiento
constexpr float FAN_DUTY_EPS = 0.02f;   // PWM mínimo que cuenta como motor activo
constexpr bool FAN_ACTIVE_LOW = true;  // true si tu módulo MOSFET enciende con SIG en bajo
constexpr uint32_t FAN_FORCE_MS = 3000; // encendido mínimo al pulsar avanzar/girar/probar

// ---------------------------------------------------------------- Valores por defecto (NVS)
struct DefaultGains {
  // Velocidad por rueda: duty = signo·(PWM_MIN + KFF·|v|) + Kp·e + Ki·∫e
  // Punto de partida para un JGA25-370 de 6 V; ajústalo con la prueba de PWM de la web.
  static constexpr float WHEEL_KP = 1.0f;    // duty por (m/s)
  static constexpr float WHEEL_KI = 5.0f;    // duty por (m/s·s)
  static constexpr float WHEEL_KFF = 1.5f;   // duty por (m/s)
  static constexpr float WHEEL_PWM_MIN = 0.25f;  // el L298N pierde ~2 V: hace falta más PWM para arrancar
  // Avance: ω_ref = Kθ·eθ + Ky·ey
  static constexpr float HEADING_K = 4.0f;   // (rad/s)/rad
  static constexpr float LATERAL_K = 6.0f;   // (rad/s)/m
  // Giro en sitio: PD sobre el rumbo
  static constexpr float TURN_KP = 5.0f;     // (rad/s)/rad
  static constexpr float TURN_KD = 0.25f;
};

constexpr float V_MAX = 0.5f;            // m/s (NVS)
constexpr float ACCEL = 0.50f;            // m/s² (NVS)
constexpr float V_APPROACH = 0.08f;       // m/s, últimos 10 cm (NVS)
constexpr float APPROACH_DIST = 0.10f;    // m
constexpr float TURN_W_MAX_DEG = 90.0f;   // °/s (NVS)
constexpr float TURN_ALPHA_DEG = 180.0f;  // °/s² (NVS)
constexpr float TURN_W_MIN_DEG = 12.0f;   // °/s mínimos mientras falte giro
constexpr float TURN_TOL_DEG = 1.5f;      // |eθ| < 1.5°
constexpr float TURN_STILL_DEG_S = 5.0f;  // |ω| < 5 °/s
constexpr uint16_t TURN_SETTLE_MS = 100;  // ...durante 100 ms
constexpr float FORWARD_STOP_M = 0.005f;  // distancia restante < 5 mm
constexpr uint16_t PRIMITIVE_PAUSE_MS = 150;  // pausa con freno entre primitivas
constexpr float SLIP_LIMIT_DEG = 3.0f;    // encoder vs giroscopio durante un avance
constexpr float TURN_COST = 0.5f;         // c_g del planificador (NVS)

// Atasco: PWM alto y sin cuentas del encoder durante STALL_TIME_MS
constexpr float STALL_MIN_DUTY = 0.35f;
constexpr uint16_t STALL_TIME_MS = 500;
constexpr uint16_t HEARTBEAT_TIMEOUT_MS = 2000;  // latido del navegador (NVS: activar/desactivar)

// ---------------------------------------------------------------- Wi-Fi
constexpr const char *AP_SSID = "Roomba-UAMM";
constexpr const char *AP_PASSWORD = "roomba-grid";  // WPA2: mínimo 8 caracteres. ¡Cámbiala!
constexpr const char *MDNS_NAME = "roomba";         // roomba.local en modo estación
constexpr uint32_t STA_CONNECT_TIMEOUT_MS = 15000;

// ---------------------------------------------------------------- Tareas (FreeRTOS)
constexpr uint32_t CONTROL_PERIOD_MS = 10;    // 100 Hz, núcleo 1
constexpr uint32_t SAFETY_PERIOD_MS = 20;     // núcleo 1
constexpr uint32_t MISSION_PERIOD_MS = 50;    // núcleo 1
constexpr uint32_t TELEMETRY_PERIOD_MS = 100; // núcleo 0

// ---------------------------------------------------------------- Banco de pruebas (WASD)
// Velocidad de consigna en m/s; se convierte proporcionalmente a un PWM común.
constexpr float TEST_SPEED_DEFAULT = 0.12f;
constexpr float TEST_SPEED_MIN = 0.04f;
constexpr float TEST_SPEED_MAX = 0.25f;
constexpr float TEST_SPEED_STEP = 0.02f;
constexpr uint32_t TEST_TELEMETRY_MS = 500;  // cada cuánto imprime la telemetría
// Parada de seguridad si no llega ninguna tecla en este tiempo. 0 = desactivada.
constexpr uint32_t TEST_COMMAND_TIMEOUT_MS = 0;
constexpr float WEB_ADVANCE_DISTANCE_M = 0.50f;
constexpr uint32_t WEB_ADVANCE_TIMEOUT_MS = 15000;
constexpr uint32_t WEB_TURN_TIMEOUT_MS = 15000;
constexpr uint32_t WEB_TURN_STALL_MS = 1500;

// ------------------------------------------------- Compensación de velocidad por rueda
// 1.00 = misma consigna. Baja el factor de una rueda para que vaya más despacio.
// Se ajustan en caliente: ',' y '.' para la IZQUIERDA, '[' y ']' para la DERECHA.
constexpr float LEFT_SPEED_TRIM_DEFAULT = 1.00f;   // izquierda a su velocidad natural
constexpr float RIGHT_SPEED_TRIM_DEFAULT = 1.00f;  // derecha a su velocidad natural
constexpr float SPEED_TRIM_MIN = 0.30f;
constexpr float SPEED_TRIM_MAX = 2.00f;
constexpr float SPEED_TRIM_STEP = 0.05f;