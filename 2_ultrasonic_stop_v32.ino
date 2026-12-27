#include <LiquidCrystal.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// Pins
const int IN1 = A1, IN2 = A2, IN3 = A3, IN4 = 13;
const int LEFT_SENSOR = 12, RIGHT_SENSOR = 11, US_PIN = 2;

const int LEFT_FWD = 80, RIGHT_FWD = 110;
const int STEER_IN = -60, STEER_OUT = 100;
const int STOP_CM = 15;
const unsigned long CLEAR_MS = 500, POLL_MS = 65, TIMEOUT_US = 3110;

unsigned long pwmUs = 0, lastPoll = 0, clearMs = 0;
int curL = 0, curR = 0, hits = 0;
bool stopped = false;

// Week 3-III: Ultrasonic range
int readCm() {
  pinMode(US_PIN, OUTPUT);
  digitalWrite(US_PIN, LOW); delayMicroseconds(2);
  digitalWrite(US_PIN, HIGH); delayMicroseconds(10);
  digitalWrite(US_PIN, LOW);
  pinMode(US_PIN, INPUT);
  unsigned long us = pulseIn(US_PIN, HIGH, TIMEOUT_US);
  return us ? (int)(us / 58) : 0;
}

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
  pinMode(LEFT_SENSOR, INPUT); pinMode(RIGHT_SENSOR, INPUT);
  lcd.begin(16, 2);
  pwmUs = micros();
}

void loop() {
  // Week 3-III: Obstacle stop
  if (millis() - lastPoll >= POLL_MS) {
    lastPoll = millis();
    int d = readCm();
    if (d > 0 && d < STOP_CM) {
      hits++; clearMs = 0;
      if (hits >= 2) stopped = true;
    } else {
      hits = 0;
      if (stopped) {
        if (!clearMs) clearMs = millis();
        if (millis() - clearMs >= CLEAR_MS) stopped = false;
      }
    }
    lcd.setCursor(0, 0); lcd.print(d); lcd.print(" cm   ");
  }

  // Week 2: Line following
  if (stopped) setMotors(0, 0);
  else {
    bool L = digitalRead(LEFT_SENSOR) == LOW;
    bool R = digitalRead(RIGHT_SENSOR) == LOW;
    if (L && !R) setMotors(STEER_IN, STEER_OUT);
    else if (R && !L) setMotors(STEER_OUT, STEER_IN);
    else setMotors(LEFT_FWD, RIGHT_FWD);
  }
  updatePWM();
}
