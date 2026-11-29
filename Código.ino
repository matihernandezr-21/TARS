#include <Wire.h>

// ---------------- PINES ----------------
#define IN1 10
#define IN2 11
#define IN3 12
#define IN4 13
#define ENA 9
#define ENB 6

// ---------------- MPU9250 ----------------
#define MPU_ADDR 0x68      // Si AD0 está a VCC cambia a 0x69

// ---------------- AJUSTES DE MONTAJE ----------------
const bool INVERTIR_MOTORES = true;
const bool INVERTIR_DER     = true;
const bool INVERTIR_ANGULO  = false;
const bool EJE_Y            = true;   

// PID
float Kp = 100;
float Ki = 0;
float Kd = 5;

float TRIM = 0.0;         
const float PASO_TRIM = 0.2;
const float PASO_KP   = 5.0;

// ---------------- OTROS PARÁMETROS ----------------
const int   MIN_PWM        = 35;     
const int   MAX_PWM        = 220;    
const float ANGULO_CAIDA   = 35.0;   
const float ALFA           = 0.99;   // Filtro Completentario
const unsigned long TS_US  = 5000;   
const unsigned long PLOT_MS = 20;   

// ---------------- VARIABLES ----------------
float gyroOffset = 0;
float anguloOffset = 0;      // Ángulo de equilibrio calibrado (0° de referencia)
float angulo = 0;
float anguloEfectivo = 0;
float integral = 0;
int ultimoPwm = 0;
unsigned long tAnterior;
unsigned long tPlotAnterior;

// ======================================================
//                  FUNCIONES MPU
// ======================================================
void mpuEscribir(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

void mpuLeer(float &ang, float &gyro) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14);

  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();                       
  int16_t gx = (Wire.read() << 8) | Wire.read();
  int16_t gy = (Wire.read() << 8) | Wire.read();
  int16_t gz = (Wire.read() << 8) | Wire.read();

  float axf = ax, ayf = ay, azf = az;

  if (EJE_Y) {
    ang  = atan2(axf, sqrt(ayf * ayf + azf * azf)) * 57.2958;
    gyro = gy / 65.5;     // °/s (rango ±500 dps)
  } else {
    ang  = atan2(ayf, sqrt(axf * axf + azf * azf)) * 57.2958;
    gyro = gx / 65.5;
  }

  if (INVERTIR_ANGULO) { ang = -ang; gyro = -gyro; }
}

// ======================================================
//                  MOTORES
// ======================================================
void motorIzq(int v) {
  if (INVERTIR_MOTORES) v = -v;
  if (v >= 0) { digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW); }
  else        { digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH); v = -v; }
  analogWrite(ENA, v);
}

void motorDer(int v) {
  if (INVERTIR_MOTORES) v = -v;
  if (INVERTIR_DER)     v = -v;
  if (v >= 0) { digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW); }
  else        { digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH); v = -v; }
  analogWrite(ENB, v);
}

void moverMotores(int v) {
  v = constrain(v, -MAX_PWM, MAX_PWM);
  ultimoPwm = v;
  motorIzq(v);
  motorDer(v);
}

void pararMotores() {
  ultimoPwm = 0;
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
}

// ======================================================
//                  SERIAL PLOTTER
// ======================================================
void leerComandosSerial() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if      (c == '+') TRIM += PASO_TRIM;
    else if (c == '-') TRIM -= PASO_TRIM;
    else if (c == '0') TRIM = 0.0;
    else if (c == 'a') Kp += PASO_KP;
    else if (c == 'b') { Kp -= PASO_KP; if (Kp < 0) Kp = 0; }
    else continue;

    Serial.print(F(">>> Kp = ")); Serial.print(Kp);
    Serial.print(F(" | TRIM = ")); Serial.println(TRIM);
  }
}

void enviarPlotter(unsigned long ahoraMs) {
  if (ahoraMs - tPlotAnterior < PLOT_MS) return;
  tPlotAnterior = ahoraMs;

  Serial.print(F("Angulo:"));
  Serial.print(anguloEfectivo, 2);
  Serial.print(F("\tSetpoint:0.00\tPWM:"));
  Serial.println(ultimoPwm);
}

// ======================================================
//                  CALIBRACIÓN
// ======================================================
void calibrar() {
  Serial.println(F("Calibrando... mantén el robot QUIETO en posicion vertical"));
  delay(2000);

  const int N = 1000;
  float sumaGyro = 0, sumaAng = 0;
  float a, g;

  for (int i = 0; i < N; i++) {
    mpuLeer(a, g);
    sumaGyro += g;
    sumaAng  += a;
    delay(3);
  }

  gyroOffset   = sumaGyro / N;   // sesgo del giroscopio
  anguloOffset = sumaAng / N;    // ángulo de equilibrio del robot (pasa a ser 0°)

  Serial.print(F("Offset gyro: "));   Serial.println(gyroOffset);
  Serial.print(F("Angulo equilibrio: ")); Serial.println(anguloOffset);
  Serial.println(F("Calibracion lista"));
}

// ======================================================
//                  SETUP
// ======================================================
void setup() {
  Serial.begin(115200); // LECTURA A 115200 BAUDIOS NO OLVIDAR !!!!! 

  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);
  pararMotores();

  Wire.begin();
  Wire.setClock(400000);

  mpuEscribir(0x6B, 0x01);   // Despierta MPU, reloj PLL
  mpuEscribir(0x1A, 0x03);   
  mpuEscribir(0x1B, 0x08);   
  mpuEscribir(0x1C, 0x00);   
  delay(100);

  calibrar();

  float a, g;
  mpuLeer(a, g);
  angulo = a - anguloOffset;
  anguloEfectivo = angulo + TRIM;
  tAnterior = micros();
  tPlotAnterior = millis();
}

// ======================================================
//                  LOOP
// ======================================================
void loop() {
  leerComandosSerial();

  unsigned long ahora = micros();
  if (ahora - tAnterior < TS_US) return;     // lazo a tiempo fijo
  float dt = (ahora - tAnterior) / 1000000.0;
  tAnterior = ahora;

  //LECTURA SENSOR
  float angAcc, gyro;
  mpuLeer(angAcc, gyro);
  angAcc -= anguloOffset;
  gyro   -= gyroOffset;

  //FILTRO COMPLEMENTARIO
  angulo = ALFA * (angulo + gyro * dt) + (1.0 - ALFA) * angAcc;
  anguloEfectivo = angulo + TRIM;

  //SEGURIDAD
  if (abs(anguloEfectivo) > ANGULO_CAIDA) {
    pararMotores();
    integral = 0;
    enviarPlotter(millis());
    return;
  }

  // 4) PID (setpoint = 0° tras calibración y TRIM)
  float error = 0.0 - anguloEfectivo;

  integral += error * dt;
  integral = constrain(integral, -30, 30);    // anti-windup acotado

  float salida = Kp * error + Ki * integral - Kd * gyro;
  // (-Kd*gyro equivale a derivar el error pero sin ruido ni "golpe" en el setpoint)

  // 5) Compensar zona muerta de los motores
  int pwm = (int)salida;
  if (pwm > 0)      pwm += MIN_PWM;
  else if (pwm < 0) pwm -= MIN_PWM;

  moverMotores(pwm);
  enviarPlotter(millis());
}
