#include "wiring_private.h"
#include <Wire.h>
#include <zephyr/drivers/gpio.h>

// ============================================================
//  Tipo de dato de los encoders incrementales.
//  IMPORTANTE: debe ir ANTES de la primera funcion del sketch.
//  El IDE de Arduino genera prototipos automaticos de las funciones
//  al inicio del archivo; si la struct se define despues, da el
//  error "'Enc' does not name a type".
// ============================================================
struct Enc {
  const struct device *portA;
  const struct device *portB;
  gpio_pin_t pinA, pinB;
  uint32_t maskA, maskB;
  bool samePort;
  int pa, pb;                 // numeros de pin Arduino (para el modo FAST_GPIO 0)
  volatile uint8_t st;        // ultimo estado (A<<1 | B)
  volatile int32_t pos;       // cuentas (32 bits: lectura atomica en Cortex-M)
  volatile uint32_t err;      // transiciones invalidas (pulsos perdidos)
};

// ============================================================
//  Mapeo pin -> canal PWM de Zephyr
// ============================================================
#define PWM_DT_SPEC(n, p, i) PWM_DT_SPEC_GET_BY_IDX(n, i),
#define PWM_PINS(n, p, i) \
  DIGITAL_PIN_GPIOS_FIND_PIN(DT_REG_ADDR(DT_PHANDLE_BY_IDX(DT_PATH(zephyr_user), p, i)), \
                             DT_PHA_BY_IDX(DT_PATH(zephyr_user), p, i, pin)),

const struct pwm_dt_spec arduino_pwm[] = {
  DT_FOREACH_PROP_ELEM(DT_PATH(zephyr_user), pwms, PWM_DT_SPEC)
};
const pin_size_t arduino_pwm_pins[] = {
  DT_FOREACH_PROP_ELEM(DT_PATH(zephyr_user), pwm_pin_gpios, PWM_PINS)
};

size_t pwm_pin_index(pin_size_t pinNumber) {
  for (size_t i = 0; i < ARRAY_SIZE(arduino_pwm_pins); i++) {
    if (arduino_pwm_pins[i] == pinNumber) return i;
  }
  return (size_t)-1;
}
// PWM por Zephyr: frecuencia fija en Hz, duty en % (0..100)
const uint32_t PWM_FREQ = 1000;  // 1 kHz

void pwmWrite(int pin, float duty) {
  size_t idx = pwm_pin_index(pin);
  if (idx == (size_t)-1) return;  // pin sin PWM
  uint32_t periodNs = 1000000000UL / PWM_FREQ;
  uint32_t pulseNs = (uint32_t)((float)periodNs * duty / 100.0f);
  pwm_set(arduino_pwm[idx].dev, arduino_pwm[idx].channel,
          periodNs, pulseNs, PWM_POLARITY_NORMAL);
}

// ============================================================
//  Acceso directo a GPIO de Zephyr (para ISRs rapidas)
//  Misma tabla que usa digitalRead() internamente, pero sin
//  la capa extra de Arduino.
// ============================================================
const struct gpio_dt_spec enc_gpio[] = {
  DT_FOREACH_PROP_ELEM_SEP(DT_PATH(zephyr_user), digital_pin_gpios,
                           GPIO_DT_SPEC_GET_BY_IDX, (,))
};

// 1 = lectura rapida por Zephyr (recomendado)
// 0 = usa digitalRead() (por si la opcion rapida no compila en tu placa)
#define FAST_GPIO 1

// ============================================================
//  Pines
// ============================================================
// Motor 1
int M1_Lpwm = 10;  // PWM sentido horario
int M1_Rpwm = 9;   // PWM sentido antihorario

// Motor 2
int M2_pwm = 11;
int M2_A1 = 12;  // antihorario
int M2_A2 = 13;  // horario

// Encoders incrementales motor 1
int M1_HA = 2;  // fase A
int M1_HB = 7;  // fase B

// Encoders incrementales motor 2
int M2_HA = 3;  // fase A
int M2_HB = 8;  // fase B

// ============================================================
//  AS5600 por I2C (un bus por motor, misma direccion 0x36)
//    Motor 1 -> BUS_M1 -> pines A4 (SDA) / A5 (SCL)
//    Motor 2 -> BUS_M2 -> pines 16 / 17
//
//  En Zephyr los pines de cada bus I2C estan fijados por la placa
//  (devicetree), no se pueden elegir desde el sketch. Si los pines
//  que quieres no corresponden a Wire / Wire2, cambia solo estos
//  dos #define por el bus que si los use.
// ============================================================
#define BUS_M2 Wire
#define BUS_M1 Wire2

#define I2C_FREQ 400000   // 400 kHz (el AS5600 tambien acepta 1000000)

const uint8_t AS5600_ADDR = 0x36;
const uint8_t AS5600_RAW_ANGLE_H = 0x0C;  // RAW ANGLE: 12 bits (0..4095)

// Offsets (grados) para poner el cero mecanico donde quieras.
// OJO: se calibraron con la lectura analogica; reconfirmalos con I2C.
const float OFFSET_M1 = 0.0f;
const float OFFSET_M2 = 14.8f;

// Lee el angulo crudo (0..4095). Devuelve false si falla la comunicacion.
bool readAS5600Raw(TwoWire &bus, uint16_t &raw) {
  bus.beginTransmission(AS5600_ADDR);
  bus.write(AS5600_RAW_ANGLE_H);
  if (bus.endTransmission(false) != 0) return false;

  if (bus.requestFrom((int)AS5600_ADDR, 2) != 2) return false;
  uint8_t hi = bus.read();
  uint8_t lo = bus.read();
  raw = ((uint16_t)(hi & 0x0F) << 8) | lo;
  return true;
}

// Reinicia un bus que quedo colgado (por ejemplo por ruido del motor)
void reiniciarBus(TwoWire &bus) {
  bus.end();
  bus.begin();
  bus.setClock(I2C_FREQ);
}

// Normaliza a (-180, 180]
float wrap180(float a) {
  while (a > 180.0f) a -= 360.0f;
  while (a <= -180.0f) a += 360.0f;
  return a;
}

// Angulo del eje del AS5600 en grados, con offset, envuelto a (-180,180].
// Si la lectura falla conserva el ultimo valor valido y pone ok = false.
// Tras 5 fallos seguidos reinicia el bus.
float getAbsAngleDeg(int motor, bool &ok) {
  static float last[2] = { 0.0f, 0.0f };
  static uint8_t fallos[2] = { 0, 0 };
  int i = (motor == 1) ? 0 : 1;
  TwoWire &bus = (motor == 1) ? BUS_M1 : BUS_M2;
  uint16_t raw;

  ok = readAS5600Raw(bus, raw);
  if (ok) {
    fallos[i] = 0;
    float deg = raw * 360.0f / 4096.0f;
    deg -= (motor == 1) ? OFFSET_M1 : OFFSET_M2;
    last[i] = wrap180(deg);
  } else if (++fallos[i] >= 5) {
    fallos[i] = 0;
    reiniciarBus(bus);
  }
  return last[i];
}

// ============================================================
//  Encoders incrementales: cuadratura x4 por interrupcion
//
//  - Una sola ISR por motor para los flancos de A y B.
//  - En cada flanco se leen A y B de un solo golpe (un unico
//    acceso al puerto si ambos pines estan en el mismo puerto),
//    se compara con el estado anterior y una tabla da +1 / -1 / 0.
//  - La ISR no usa float, no imprime, no toca I2C ni bloquea.
//
//  Convencion: secuencia (A,B) 00 -> 01 -> 11 -> 10 -> 00 = +1
// ============================================================
#define DEBUG_ENC 0   // 1 = imprime errM1/errM2 (transiciones saltadas) al final de la linea

// Pulsos por revolucion del eje de salida (x4)
const float PPR_M1 = 12648.0;
const float PPR_M2 = 28116.0;

// Indice = (estado_anterior << 2) | estado_actual, estado = (A << 1) | B
static const int8_t QEM[16] = {
  0, +1, -1, 0,    // anterior 00
  -1, 0, 0, +1,    // anterior 01
  +1, 0, 0, -1,    // anterior 10
  0, -1, +1, 0     // anterior 11
};

// (La struct Enc esta definida al inicio del archivo, ver arriba.)
static Enc enc1;
static Enc enc2;

static inline __attribute__((always_inline)) uint8_t leerEstado(const Enc &e) {
#if FAST_GPIO
  if (e.samePort) {
    gpio_port_value_t v;
    gpio_port_get_raw(e.portA, &v);
    return ((v & e.maskA) ? 2 : 0) | ((v & e.maskB) ? 1 : 0);
  }
  return (gpio_pin_get_raw(e.portA, e.pinA) ? 2 : 0) |
         (gpio_pin_get_raw(e.portB, e.pinB) ? 1 : 0);
#else
  return (digitalRead(e.pa) << 1) | digitalRead(e.pb);
#endif
}

static inline __attribute__((always_inline)) void encISR(Enc &e) {
  uint8_t s = leerEstado(e);
  uint8_t prev = e.st;
  int8_t d = QEM[(prev << 2) | s];
  if (d == 0 && s != prev) e.err++;   // se salto un estado
  e.pos += d;
  e.st = s;
}

void isr_M1() { encISR(enc1); }
void isr_M2() { encISR(enc2); }

void encInit(Enc &e, int pa, int pb) {
  pinMode(pa, INPUT_PULLUP);
  pinMode(pb, INPUT_PULLUP);
  e.pa = pa;
  e.pb = pb;
  e.portA = enc_gpio[pa].port;
  e.portB = enc_gpio[pb].port;
  e.pinA = enc_gpio[pa].pin;
  e.pinB = enc_gpio[pb].pin;
  e.maskA = 1UL << e.pinA;
  e.maskB = 1UL << e.pinB;
  e.samePort = (e.portA == e.portB);
  e.pos = 0;
  e.err = 0;
  e.st = leerEstado(e);
}

// Lectura de 32 bits alineada: atomica en Cortex-M, no hace falta
// deshabilitar interrupciones (asi nunca se bloquea una ISR).
long getEncoderCounts(int motor) {
  return (motor == 1) ? enc1.pos : enc2.pos;
}

float getAngleDeg(int motor) {
  long c = getEncoderCounts(motor);
  return c * 360.0f / ((motor == 1) ? PPR_M1 : PPR_M2);
}

float getAngleRad(int motor) {
  return getAngleDeg(motor) * (PI / 180.0f);
}

void resetEncoder(int motor) {
  if (motor == 1) enc1.pos = 0;
  else enc2.pos = 0;
}

float getSpeedDegS(int motor) {
  static float lastAngle[2] = { 0, 0 };
  static unsigned long lastT[2] = { 0, 0 };
  int i = (motor == 1) ? 0 : 1;

  float ang = getAngleDeg(motor);
  unsigned long now = micros();
  float dt = (now - lastT[i]) * 1e-6f;
  float w = (dt > 0 && lastT[i] != 0) ? (ang - lastAngle[i]) / dt : 0.0f;

  lastAngle[i] = ang;
  lastT[i] = now;
  return w;
}

// ============================================================
//  Actuadores
// ============================================================
// motor : 1 o 2
// pct   : -100..100
//   pct > 0  -> antihorario
//   pct < 0  -> horario
//   pct = 0  -> detenido
void setMotorPWM(int motor, float pct) {
  pct = constrain(pct, -100.0f, 100.0f);
  float duty = fabsf(pct);

  if (motor == 1) {
    if (pct > 0) {
      pwmWrite(M1_Lpwm, 0);
      pwmWrite(M1_Rpwm, duty);
    } else if (pct < 0) {
      pwmWrite(M1_Rpwm, 0);
      pwmWrite(M1_Lpwm, duty);
    } else {
      pwmWrite(M1_Lpwm, 0);
      pwmWrite(M1_Rpwm, 0);
    }
  } else if (motor == 2) {
    if (pct > 0) {
      digitalWrite(M2_A1, HIGH);
      digitalWrite(M2_A2, LOW);
    } else if (pct < 0) {
      digitalWrite(M2_A1, LOW);
      digitalWrite(M2_A2, HIGH);
    } else {
      digitalWrite(M2_A1, LOW);
      digitalWrite(M2_A2, LOW);
    }
    analogWrite(M2_pwm, (int)(duty * 255.0f / 100.0f));
  }
}

void stopMotors() {
  setMotorPWM(1, 0);
  setMotorPWM(2, 0);
}

// ============================================================
//  Referencias por serial
//  Formato:  ref1,ref2\n      (en grados, con punto decimal)
// ============================================================
float ref1 = 0.0f;
float ref2 = 0.0f;

void leerReferencias() {
  static char buf[40];
  static uint8_t n = 0;

  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\r') continue;

    if (c == '\n') {
      buf[n] = '\0';
      n = 0;
      char *coma = strchr(buf, ',');
      if (coma != NULL) {
        *coma = '\0';
        ref1 = atof(buf);
        ref2 = atof(coma + 1);
      }
      return;
    } else if (n < sizeof(buf) - 1) {
      buf[n++] = c;
    } else {
      n = 0;
    }
  }
}

// ============================================================
//  Setup
// ============================================================
const unsigned long Ts_ms = 10;
unsigned long tNext = 0;

void setup() {
  Serial.begin(115200);

  // Motor 1
  pinMode(M1_Lpwm, OUTPUT);
  pinMode(M1_Rpwm, OUTPUT);
  analogWrite(M1_Lpwm, 0);
  analogWrite(M1_Rpwm, 0);

  // Motor 2
  pinMode(M2_pwm, OUTPUT);
  analogWrite(M2_pwm, 0);
  pinMode(M2_A1, OUTPUT);
  pinMode(M2_A2, OUTPUT);
  digitalWrite(M2_A1, LOW);
  digitalWrite(M2_A2, LOW);

  // Encoders incrementales (estado inicial leido antes de activar las ISR)
  encInit(enc1, M1_HA, M1_HB);
  encInit(enc2, M2_HA, M2_HB);

  attachInterrupt(digitalPinToInterrupt(M1_HA), isr_M1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(M1_HB), isr_M1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(M2_HA), isr_M2, CHANGE);
  attachInterrupt(digitalPinToInterrupt(M2_HB), isr_M2, CHANGE);

  // I2C: un bus por AS5600
  BUS_M1.begin();
  BUS_M1.setClock(I2C_FREQ);
  BUS_M2.begin();
  BUS_M2.setClock(I2C_FREQ);

  tNext = millis();
}

// ============================================================
//  Loop
// ============================================================
void loop() {
  unsigned long ahora = millis();

  if ((long)(ahora - tNext) >= 0) {
    tNext += Ts_ms;

    // 1) Referencias y sensores
    leerReferencias();
    float q1 = getAngleDeg(1);  // incremental
    float q2 = getAngleDeg(2);

    // AS5600 por I2C: se lee UN motor por ciclo (alternando) para que
    // el bus nunca ocupe mas de ~0.3 ms seguidos. Cada absoluto se
    // actualiza a 1/(2*Ts) = 50 Hz; entre lecturas se conserva el ultimo valor.
    static float angle_m1 = 0, angle_m2 = 0;
    static bool ok1 = true, ok2 = true;
    static bool turnoM1 = true;
    if (turnoM1) angle_m1 = getAbsAngleDeg(1, ok1);
    else         angle_m2 = getAbsAngleDeg(2, ok2);
    turnoM1 = !turnoM1;

    float angle_prom1 = angle_m1*0.8 + q1*0.2;
    float angle_prom2 = angle_m2*0.7 + q2*0.3;

    float u1 = 25.8f / 10f * wrap180(ref1 - angle_prom1);
    float u2 = 3.1f * wrap180(ref2 - angle_prom2);
    
    u1 = constrain(u1, -100.0f, 100.0f);
    u2 = constrain(u2, -100.0f, 100.0f);

    // El control usa los incrementales, asi que un fallo del AS5600
    // (ok1/ok2) NO detiene el motor; solo deja de actualizarse abs.

    // 3) Aplicar
    setMotorPWM(1, u1);
    setMotorPWM(2, u2);

    // 4) Datos por serial (tab): t, ref1, u1, q1, abs1, | ref2, u2, q2, abs2
    Serial.print(ahora);
    Serial.print('\t');
    Serial.print(ref1);
    Serial.print('\t');
    Serial.print(u1);
    Serial.print('\t');
    Serial.print(q1);
    Serial.print('\t');
    Serial.print(angle_m1);
    Serial.print('\t');
    Serial.print('\t');
    Serial.print(ref2);
    Serial.print('\t');
    Serial.print(u2);
    Serial.print('\t');
    Serial.print(q2);
    Serial.print('\t');
#if DEBUG_ENC
    Serial.print(angle_m2);
    Serial.print('\t');
    Serial.print(enc1.err);
    Serial.print('\t');
    Serial.println(enc2.err);
#else
    Serial.println(angle_m2);
#endif
  }
}
