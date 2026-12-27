#include <Wire.h>
#include <LiquidCrystal.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// Pins
const int IN1 = A1, IN2 = A2, IN3 = A3, IN4 = 13;
const int MPU = 0x68;

const int LEFT_FWD = 80, RIGHT_FWD = 110, ROT_SPD = 150;
const float ROT_STOP = 345.0, RAMP_DEG = 8.0, LEVEL_DEG = 4.0;

float g0[3] = {0, 0, 1}, acc[3] = {0, 0, 1}, gBias[3] = {0, 0, 0}, gyr[3] = {0, 0, 0};
int curL = 0, curR = 0;
unsigned long pwmUs = 0;

// Week 3-II: MPU-6050 reading
void readMPU() {
  Wire.beginTransmission(MPU); Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU, 14, true);
  int16_t ax = Wire.read() << 8 | Wire.read();
  int16_t ay = Wire.read() << 8 | Wire.read();
  int16_t az = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read();
  int16_t gx = Wire.read() << 8 | Wire.read();
  int16_t gy = Wire.read() << 8 | Wire.read();
  int16_t gz = Wire.read() << 8 | Wire.read();

  float a[3] = {ax / 16384.0f, ay / 16384.0f, az / 16384.0f};
  for (int i = 0; i < 3; i++) acc[i] += 0.05f * (a[i] - acc[i]);
  gyr[0] = gx / 65.5f - gBias[0];
  gyr[1] = gy / 65.5f - gBias[1];
  gyr[2] = gz / 65.5f - gBias[2];
}

float tiltDeg() {
  float len = sqrt(acc[0]*acc[0] + acc[1]*acc[1] + acc[2]*acc[2]);
  return acos(constrain((acc[0]*g0[0] + acc[1]*g0[1] + acc[2]*g0[2]) / len, -1.0f, 1.0f)) * 57.2958f;
}

float yawDps() { return gyr[0]*g0[0] + gyr[1]*g0[1] + gyr[2]*g0[2]; }

// Motors
void setMotors(int l, int r) {
  curL = constrain(l, -255, 255);
  curR = constrain(r, -255, 255);
}

void updatePWM() {
  unsigned long ph = micros() - pwmUs;
  if (ph >= 5000) { pwmUs = micros(); ph = 0; }
  bool lOn = ph < (unsigned long)((abs(curL) * 5000L) / 255);
  bool rOn = ph < (unsigned long)((abs(curR) * 5000L) / 255);
  digitalWrite(IN1, lOn && curL > 0);
  digitalWrite(IN2, lOn && curL < 0);
  digitalWrite(IN3, rOn && curR > 0);
  digitalWrite(IN4, rOn && curR < 0);
}

void setup() {
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  Wire.begin(); Wire.setClock(400000);
  Wire.beginTransmission(MPU); Wire.write(0x6B); Wire.write(0); Wire.endTransmission();
  Wire.beginTransmission(MPU); Wire.write(0x1B); Wire.write(0x08); Wire.endTransmission();
  Wire.beginTransmission(MPU); Wire.write(0x1C); Wire.write(0x00); Wire.endTransmission();

  // Calibration
  float aS[3] = {0, 0, 0}, gS[3] = {0, 0, 0};
  for (int k = 0; k < 100; k++) {
    readMPU();
    for (int i = 0; i < 3; i++) { aS[i] += acc[i]; gS[i] += gyr[i]; }
    delay(10);
  }
  float len = sqrt(aS[0]*aS[0] + aS[1]*aS[1] + aS[2]*aS[2]);
  for (int i = 0; i < 3; i++) { g0[i] = aS[i] / len; gBias[i] = gS[i] / 100; }

  lcd.begin(16, 2);
  pwmUs = micros();
}

void loop() {
  static bool onRamp = false, done = false;
  static unsigned long upMs = 0, lvlMs = 0;
  static float sum = 0; static int n = 0;
  if (done) { setMotors(0, 0); updatePWM(); return; }

  readMPU();
  float th = tiltDeg();
  setMotors(LEFT_FWD, RIGHT_FWD);

  // Week 3-II: Ramp detection
  if (!onRamp) {
    if (th > RAMP_DEG) { if (!upMs) upMs = millis(); if (millis() - upMs >= 400) onRamp = true; }
    else upMs = 0;
  } else {
    if (th > RAMP_DEG) { sum += th; n++; }
    if (th < LEVEL_DEG) {
      if (!lvlMs) lvlMs = millis();
      if (millis() - lvlMs >= 250) {
        setMotors(0, 0);
        lcd.clear(); lcd.print(n ? sum / n : th, 1); lcd.print(" deg");
        unsigned long t0 = millis();
        while (millis() - t0 < 4000) updatePWM();

        // Week 3-II: 360 degree turn
        float turned = 0;
        unsigned long lu = micros(), ts = millis();
        setMotors(ROT_SPD, -ROT_SPD);
        while (abs(turned) < ROT_STOP && millis() - ts < 8000) {
          readMPU();
          unsigned long nu = micros();
          turned += yawDps() * (nu - lu) / 1000000.0f;
          lu = nu;
          updatePWM();
        }
        setMotors(0, 0); done = true;
      }
    } else lvlMs = 0;
  }
  updatePWM();
}
