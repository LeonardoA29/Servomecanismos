#include "wiring_private.h"

// ============================================================
//  Mapeo pin -> canal PWM de Zephyr (igual que antes)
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
//  Pines (sin cambios)
// ============================================================
// Motor 1
int M1_Lpwm = 9;   // PWM sentido horario
int M1_Rpwm = 10;  // PWM sentido antihorario

// Motor 2
int M2_pwm = 11;
int M2_A1 = 12;  // antihorario
int M2_A2 = 13;  // horario

// Encoders motor 1
int M1_HA = 2;  // fase A
int M1_HB = 7;  // fase B

int M1_s = A0;
// Encoders motor 2
int M2_HA = 3;  // fase A
int M2_HB = 8;  // fase B

int M2_s = A1;



// ============================================================
//  Encoders: conteo en segundo plano por interrupcion
// ============================================================
volatile long pM1 = 0;
volatile long pM2 = 0;

// Pulsos por revolucion del eje de salida x2
//const float PPR_M1 = 6324.0;
//const float PPR_M2 = 15620.0;
// x4
const float PPR_M1 = 12648.0;
const float PPR_M2 = 28116.0;

// Flancos del canal A (igual que el tuyo)
void isr_M1_A() {
  if (digitalRead(M1_HA) != digitalRead(M1_HB)) pM1--;
  else pM1++;
}
void isr_M2_A() {
  if (digitalRead(M2_HA) != digitalRead(M2_HB)) pM2--;
  else pM2++;
}

// Flancos del canal B: la condición va invertida
void isr_M1_B() {
  if (digitalRead(M1_HA) == digitalRead(M1_HB)) pM1--;
  else pM1++;
}
void isr_M2_B() {
  if (digitalRead(M2_HA) == digitalRead(M2_HB)) pM2--;
  else pM2++;
}

// --- Lectura del conteo de pulsos (atomica) ---
long getEncoderCounts(int motor) {
  noInterrupts();
  long c = (motor == 1) ? pM1 : pM2;
  interrupts();
  return c;
}

// --- Posicion angular en grados (eje de salida) ---
float getAngleDeg(int motor) {
  long c = getEncoderCounts(motor);
  return c * 360.0f / ((motor == 1) ? PPR_M1 : PPR_M2);
}

// --- Posicion angular en radianes ---
float getAngleRad(int motor) {
  return getAngleDeg(motor) * (PI / 180.0f);
}

// --- Poner el encoder en cero ---
void resetEncoder(int motor) {
  noInterrupts();
  if (motor == 1) pM1 = 0;
  else pM2 = 0;
  interrupts();
}

// --- Velocidad en grados/s ---
// Se calcula con la diferencia respecto a la ultima vez que se llamo.
// Llamala una vez por ciclo de control (con periodo Ts constante).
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
    if (pct > 0) {  // antihorario
      pwmWrite(M1_Lpwm, 0);
      pwmWrite(M1_Rpwm, duty);
    } else if (pct < 0) {  // horario
      pwmWrite(M1_Rpwm, 0);
      pwmWrite(M1_Lpwm, duty);
    } else {
      pwmWrite(M1_Lpwm, 0);
      pwmWrite(M1_Rpwm, 0);
    }
  } else if (motor == 2) {
    if (pct > 0) {  // antihorario
      digitalWrite(M2_A1, HIGH);
      digitalWrite(M2_A2, LOW);
    } else if (pct < 0) {  // horario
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
//  Ejemplos: 90,180\n   |   -45.5,30\n
//  Se lee sin bloquear: acumula caracteres hasta recibir '\n'.
// ============================================================
float ref1 = 0.0f;  // referencia motor 1 [grados]
float ref2 = 0.0f;  // referencia motor 2 [grados]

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
      if (coma != NULL) {  // solo acepta lineas con formato valido
        *coma = '\0';
        ref1 = atof(buf);
        ref2 = atof(coma + 1);
      }
      return;
    } else if (n < sizeof(buf) - 1) {
      buf[n++] = c;
    } else {
      n = 0;  // linea demasiado larga: se descarta
    }
  }
}

// ============================================================
//  Setup
// ============================================================
const unsigned long Ts_ms = 10;  // periodo del lazo de control
unsigned long tNext = 0;

void setup() {
  Serial.begin(115200);

  // Motor 1
  pinMode(M1_Lpwm, OUTPUT);
  pinMode(M1_Rpwm, OUTPUT);
  analogWrite(M1_Lpwm, 0);
  analogWrite(M1_Rpwm, 0);
  pinMode(M1_HA, INPUT_PULLUP);
  pinMode(M1_HB, INPUT_PULLUP);

  // Motor 2
  pinMode(M2_pwm, OUTPUT);
  analogWrite(M2_pwm, 0);
  pinMode(M2_A1, OUTPUT);
  pinMode(M2_A2, OUTPUT);
  digitalWrite(M2_A1, LOW);
  digitalWrite(M2_A2, LOW);
  pinMode(M2_HA, INPUT_PULLUP);
  pinMode(M2_HB, INPUT_PULLUP);

  // Interrupciones de encoders (cuentan solas en segundo plano)
  attachInterrupt(digitalPinToInterrupt(M1_HA), isr_M1_A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(M1_HB), isr_M1_B, CHANGE);
  attachInterrupt(digitalPinToInterrupt(M2_HA), isr_M2_A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(M2_HB), isr_M2_B, CHANGE);

  tNext = millis();
}

// ============================================================
//  Loop: aqui va tu algoritmo de control
// ============================================================
void loop() {
  unsigned long ahora = millis();

  // Se ejecuta exactamente cada Ts_ms
  if ((long)(ahora - tNext) >= 0) {
    tNext += Ts_ms;

    // 1) Leer referencias (serial) y encoders
    leerReferencias();  // actualiza ref1 y ref2 si llego una linea completa
    float q1 = getAngleDeg(1);
    float q2 = getAngleDeg(2);

    int sensorvalue_m1 = analogRead(M1_s);
    int sensorvalue_m2 = analogRead(M2_s);
    int angle_m1 = map(sensorvalue_m1, 0, 1023, 0, 359) - 5;
    int angle_m2 = map(sensorvalue_m2, 0, 1023, 0, 359) - 158;

    // int q1_real = map(analogRead(M1_abs), 0, 255, 0, 360);
    // int q2_real = map(analogRead(M2_abs), 0, 255, 0, 360);

    // float w1 = getSpeedDegS(1);  // opcional

    // 2) Calcular control (ejemplo: P simple, descomenta y ajusta)
    float u1 = 25.0 / 80.0 * (ref1 - q1);
    float u2 = 3.0 * (ref2 - q2);
    //float u1 = 0.0;  // -100..100 (%)
    //float u2 = 0.0;

    if (u1 > 100) {
      u1 = 100;
    } else if (u1 < -100) {
      u1 = -100;
    }

    if (u2 > 100) {
      u2 = 100;
    } else if (u2 < -100) {
      u2 = -100;
    }

    // u2= 0;

    // if (u1 > 20) {
    //   u1 = 20;
    // } else if (u1 < -20) {
    //   u1 = -20;
    // }


    // 3) Aplicar
    setMotorPWM(1, u1);
    setMotorPWM(2, u2);

    // 4) Datos por serial: tiempo, ref2, u2, q2 (separados por tab)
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
    Serial.println(angle_m2);

    // Serial.print(pM1);
    // Serial.print('\t');
    // Serial.println(q1);
  }
}