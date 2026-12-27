#include <LiquidCrystal.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// Pins
const int IN1 = A1, IN2 = A2, IN3 = A3, IN4 = 13;

int spd = 150, curL = 0, curR = 0;
unsigned long pwmUs = 0;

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

// Week 3-IV: Bluetooth commands
void handleCmd(char c) {
  c = toupper(c);
  if (c >= '0' && c <= '9') { spd = map(c - '0', 0, 9, 80, 230); return; }
  switch (c) {
    case 'Q': spd = 255; break;
    case 'F': setMotors( spd,  spd); break;
    case 'B': setMotors(-spd, -spd); break;
    case 'L': setMotors(-spd,  spd); break;
    case 'R': setMotors( spd, -spd); break;
    case 'G': setMotors( spd / 2,  spd); break;
    case 'I': setMotors( spd,  spd / 2); break;
    case 'H': setMotors(-spd / 2, -spd); break;
    case 'J': setMotors(-spd, -spd / 2); break;
    case 'S': setMotors(0, 0); break;
  }
}

void setup() {
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  Serial.begin(9600);
  lcd.begin(16, 2);
  lcd.print("BT Ready");
  pwmUs = micros();
}

void loop() {
  if (Serial.available()) handleCmd(Serial.read());
  updatePWM();
}
