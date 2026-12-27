#include <LiquidCrystal.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// Pins
const int IN1 = A1, IN2 = A2, IN3 = A3, IN4 = 13;
const int LEFT_SENSOR = 12, RIGHT_SENSOR = 11, ENC_LEFT = 3;

// Constants
const float TICKS_PER_CM = 1.97;
const unsigned long DEBOUNCE_US = 1000;
const int LEFT_FWD = 80, RIGHT_FWD = 110;
const int STEER_IN = -60, STEER_OUT = 100;
const unsigned long FINISH_MS = 100, STOP_MS = 3000;
const float STOP_CM = 280.0;

volatile long ticks = 0;
volatile int dir = 1;
volatile unsigned long lastUs = 0;

unsigned long pwmUs = 0, lastLcd = 0, startMs = 0, blackMs = 0;
int curL = 0, curR = 0;
bool stopDone = false, done = false;

// Week 2: Distance measuring
void encoderISR() {
  unsigned long t = micros();
  if (t - lastUs < DEBOUNCE_US) return;
  lastUs = t;
  ticks += dir;
}

float distanceCm() {
  noInterrupts();
  long v = ticks;
  interrupts();
  return v / TICKS_PER_CM;
}

// Motors
void setMotors(int l, int r) {
  curL = constrain(l, -255, 255);
  curR = constrain(r, -255, 255);
  if (curL != 0) dir = curL > 0 ? 1 : -1;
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
  pinMode(ENC_LEFT, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_LEFT), encoderISR, RISING);
  lcd.begin(16, 2);
  delay(3000);
  startMs = millis();
  pwmUs = micros();
}

void loop() {
  if (done) { setMotors(0, 0); updatePWM(); return; }
  float d = distanceCm();

  // Week 3-I: 280 cm timed stop
  if (!stopDone && d >= STOP_CM) {
    stopDone = true;
    setMotors(0, 0);
    unsigned long t0 = millis();
    while (millis() - t0 < STOP_MS) updatePWM();
    startMs += STOP_MS;
  }

  // Week 2: Line following
  bool L = digitalRead(LEFT_SENSOR) == LOW;
  bool R = digitalRead(RIGHT_SENSOR) == LOW;
  if (L && R) {
    if (!blackMs) blackMs = millis();
    if (millis() - blackMs >= FINISH_MS) {
      done = true;
      setMotors(0, 0);
      lcd.clear();
      lcd.print((millis() - startMs) / 1000.0, 1); lcd.print(" s");
      lcd.setCursor(0, 1);
      lcd.print(d, 1); lcd.print(" cm");
    } else setMotors(LEFT_FWD, RIGHT_FWD);
  } else {
    blackMs = 0;
    if (L) setMotors(STEER_IN, STEER_OUT);
    else if (R) setMotors(STEER_OUT, STEER_IN);
    else setMotors(LEFT_FWD, RIGHT_FWD);
  }

  updatePWM();

  if (millis() - lastLcd >= 250) {
    lastLcd = millis();
    lcd.setCursor(0, 0); lcd.print(d, 1); lcd.print(" cm   ");
    lcd.setCursor(0, 1); lcd.print((millis() - startMs) / 1000.0, 1); lcd.print(" s   ");
  }
}
