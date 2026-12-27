#include <LiquidCrystal.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

//Motor pins
const int IN1 = A1;
const int IN2 = A2;
const int IN3 = A3;
const int IN4 = 13;

//Sensor pins
const int LEFT_SENSOR = 12;
const int RIGHT_SENSOR = 11;
const int LEFT_ENCODER = 3;
const int ULTRA_PIN = 2;  //trig and echo are joined

//Encoder
const float leftTicksPerCm = 1.97;           //197 pulses in 100 cm
const unsigned long ENC_DEBOUNCE_US = 1000;  //ignore pulses faster than this

//Speeds from 0 to 255, right is higher because the car drifts
const int LEFT_FORWARD_SPEED = 80;
const int RIGHT_FORWARD_SPEED = 110;
const int STEER_INNER_SPEED = -60;
const int STEER_OUTER_SPEED = 100;
const int TURN_SPEED = 150;

//Line following times in ms
const unsigned long FINISH_MS = 100;         //both black for this long is the finish
const unsigned long CRUISE_MS = 250;         //straight for this long, next touch is a corner
const unsigned long CORNER_MS = 80;          //one sensor black for this long is a corner
const unsigned long CORNER_MEMORY_MS = 400;  //how long to remember the last touch
const unsigned long SETTLE_MS = 400;         //no turning back the other way for this long

//Turning times in ms
const unsigned long ENTRY_BRAKE_MS = 80;     //brake before a corner
const unsigned long BRAKE_MS = 30;
const unsigned long END_BRAKE_MS = 40;
const unsigned long SPIN_KICK_MS = 60;       //full power to get the wheels moving
const unsigned long MIN_TURN_MS = 40;
const unsigned long MAX_TURN_MS = 3000;
const unsigned long SPIN_FINISH_MS = 300;

const unsigned long RUN_TIME_MS = 60000;

//Week 3 task 3 obstacle stop
const int OBSTACLE_STOP_CM = 15;
const unsigned long OBSTACLE_CLEAR_MS = 500;
const unsigned long ULTRA_INTERVAL_MS = 65;

//Motors
int leftSpeed = 0;
int rightSpeed = 0;

//Encoder counting
volatile long leftTicks = 0;
volatile int leftDir = 1;
volatile unsigned long lastLeftUs = 0;

//What the car is doing
const int FOLLOW = 0;
const int TURN_LEFT = 1;
const int TURN_RIGHT = 2;
const int BOTH_BLACK = 3;

int mode = FOLLOW;
int steerSide = FOLLOW;
int lastTouchSide = FOLLOW;
int lastTurnSide = FOLLOW;
int cornerSide = FOLLOW;

unsigned long steerStart = 0;
unsigned long lastSteerTime = 0;
unsigned long lastTouchTime = 0;
unsigned long bothBlackStart = 0;
unsigned long turnStart = 0;
unsigned long lastTurnEnd = 0;
unsigned long turnBlackStart = 0;
bool turnBothBlack = false;
bool otherSeenWhite = false;

bool finished = false;
unsigned long runTime = 0;
unsigned long lastCheck = 0;

//Turns one motor on or off depending on its speed
void applyMotor(int pinA, int pinB, int speed, unsigned long phase) {
  unsigned long onTime = abs(speed) * 5000L / 255;

  if (phase >= onTime) {
    //off part of the cycle
    digitalWrite(pinA, LOW);
    digitalWrite(pinB, LOW);
  } else if (speed > 0) {
    //forward
    digitalWrite(pinA, HIGH);
    digitalWrite(pinB, LOW);
  } else {
    //backward
    digitalWrite(pinA, LOW);
    digitalWrite(pinB, HIGH);
  }
}

//Software PWM, 5 ms cycle, has to run all the time
void updateMotors() {
  unsigned long phase = micros() % 5000;
  applyMotor(IN1, IN2, leftSpeed, phase);
  applyMotor(IN3, IN4, rightSpeed, phase);
}

//Sets the motor speeds, negative is backwards
void setMotors(int left, int right) {
  leftSpeed = left;
  rightSpeed = right;

  //the encoder can't tell direction so save it here
  if (left > 0) {
    leftDir = 1;
  }
  if (left < 0) {
    leftDir = -1;
  }
}

void stopMotors() {
  setMotors(0, 0);
  updateMotors();
}

//Counts the encoder pulses
void leftEncoderISR() {
  unsigned long t = micros();

  //ignore noise
  if (t - lastLeftUs < ENC_DEBOUNCE_US) {
    return;
  }

  lastLeftUs = t;
  leftTicks += leftDir;
}

long getLeftTicks() {
  noInterrupts();
  long ticks = leftTicks;
  interrupts();
  return ticks;
}

void setLeftTicks(long ticks) {
  noInterrupts();
  leftTicks = ticks;
  interrupts();
}

//Distance in cm, only uses the left encoder
float distanceCm() {
  return getLeftTicks() / leftTicksPerCm;
}

//LOW means black
bool leftOnBlack() {
  return digitalRead(LEFT_SENSOR) == LOW;
}

bool rightOnBlack() {
  return digitalRead(RIGHT_SENSOR) == LOW;
}

//Starts a full turn, the car spins on the spot
void startTurn(int side, unsigned long brakeTime) {
  if (brakeTime > 0) {
    stopMotors();
    delay(brakeTime);
  }

  mode = side;
  turnStart = millis();
  steerSide = FOLLOW;
  turnBothBlack = false;

  //the other sensor has to see white first, then the line
  if (side == TURN_LEFT) {
    otherSeenWhite = !rightOnBlack();
  } else {
    otherSeenWhite = !leftOnBlack();
  }
}

//Ends the turn and goes back to following the line
void endTurn() {
  stopMotors();
  delay(END_BRAKE_MS);

  lastTurnEnd = millis();
  lastTurnSide = mode;
  mode = FOLLOW;
  steerSide = FOLLOW;
  lastSteerTime = millis();
}

//Stops the car from turning straight back after a corner
bool turnBlocked(int side, unsigned long now) {
  if (now - lastTurnEnd < SETTLE_MS && side != lastTurnSide) {
    return true;
  }
  return false;
}

//Only one sensor is on the line
void handleTouch(int side, unsigned long now) {
  if (steerSide != side) {
    //new touch
    bool wasBothBlack = (steerSide == BOTH_BLACK);
    steerSide = side;
    steerStart = now;
    lastTouchSide = side;
    lastTouchTime = now;

    //both were black but not long enough for the finish, so it's a corner
    if (wasBothBlack) {
      int turnSide = side;
      if (cornerSide != FOLLOW) {
        turnSide = cornerSide;
      }
      if (!turnBlocked(turnSide, now)) {
        startTurn(turnSide, BRAKE_MS);
        return;
      }
    }

    //was going straight and hit the line, so brake and check again
    if (now - lastSteerTime > CRUISE_MS && !turnBlocked(side, now)) {
      stopMotors();
      delay(ENTRY_BRAKE_MS);

      if (leftOnBlack() && rightOnBlack()) {
        //could be the finish line, keep going straight
        steerSide = BOTH_BLACK;
        lastTouchSide = FOLLOW;
        cornerSide = FOLLOW;
        bothBlackStart = millis();
        lastSteerTime = millis();
      } else {
        startTurn(side, 0);
      }
      return;
    }
  }

  lastSteerTime = now;
  lastTouchSide = side;
  lastTouchTime = now;

  if (now - steerStart > CORNER_MS && !turnBlocked(side, now)) {
    //been on the line too long, must be a corner
    startTurn(side, BRAKE_MS);
  } else if (side == TURN_LEFT) {
    setMotors(STEER_INNER_SPEED, STEER_OUTER_SPEED);
  } else {
    setMotors(STEER_OUTER_SPEED, STEER_INNER_SPEED);
  }
}

//Both sensors are black, finish line or a corner
void timeBothBlack(unsigned long now) {
  if (steerSide != BOTH_BLACK) {
    steerSide = BOTH_BLACK;
    bothBlackStart = now;

    //remember which side touched first
    cornerSide = FOLLOW;
    if (now - lastTouchTime < CORNER_MEMORY_MS) {
      cornerSide = lastTouchSide;
    }
  }

  lastSteerTime = now;

  if (now - bothBlackStart >= FINISH_MS) {
    stopMotors();
    finished = true;
  } else {
    setMotors(LEFT_FORWARD_SPEED, RIGHT_FORWARD_SPEED);
  }
}

//Keeps turning until the other sensor finds the line
void keepTurning(bool turnSensor, bool otherSensor, unsigned long now) {
  unsigned long turnTime = now - turnStart;

  int speed = TURN_SPEED;
  if (turnTime < SPIN_KICK_MS) {
    speed = 255;
  }

  if (mode == TURN_LEFT) {
    setMotors(-speed, speed);
  } else {
    setMotors(speed, -speed);
  }

  //both black for a while in a turn is also the finish
  if (turnSensor && otherSensor) {
    if (!turnBothBlack) {
      turnBothBlack = true;
      turnBlackStart = now;
    } else if (now - turnBlackStart >= SPIN_FINISH_MS) {
      stopMotors();
      finished = true;
      return;
    }
  } else {
    turnBothBlack = false;
  }

  if (!otherSensor) {
    otherSeenWhite = true;
  }

  if (turnTime > MAX_TURN_MS) {
    //give up
    endTurn();
  } else if (otherSeenWhite && otherSensor && turnTime > MIN_TURN_MS) {
    //found the line
    endTurn();
  }
}

//Week 2: line following
void followLine() {
  bool L = leftOnBlack();
  bool R = rightOnBlack();
  unsigned long now = millis();

  if (mode == TURN_LEFT) {
    keepTurning(L, R, now);
  } else if (mode == TURN_RIGHT) {
    keepTurning(R, L, now);
  } else if (L && !R) {
    handleTouch(TURN_LEFT, now);
  } else if (R && !L) {
    handleTouch(TURN_RIGHT, now);
  } else if (L && R) {
    timeBothBlack(now);
  } else {
    //line is in the middle
    steerSide = FOLLOW;
    setMotors(LEFT_FORWARD_SPEED, RIGHT_FORWARD_SPEED);
  }
}

//Clears the old touches after the car has been stopped
void resetSteering() {
  steerSide = FOLLOW;
  lastTouchSide = FOLLOW;
  steerStart = millis();
  lastSteerTime = millis();
}

//Any button on the LCD shield
bool buttonPressed() {
  return analogRead(A0) < 1000;
}

void waitForRelease() {
  while (buttonPressed()) {
  }
  delay(50);
}

//Time left and distance
void showRun(unsigned long timeLeft) {
  lcd.setCursor(0, 0);
  lcd.print(timeLeft / 1000);
  lcd.print("s  ");
  lcd.print(distanceCm(), 0);
  lcd.print("cm    ");
}

//Final time and distance
void showResult(unsigned long runTime) {
  lcd.clear();
  lcd.print("Time: ");
  lcd.print(runTime / 1000.0, 1);
  lcd.print(" s");
  lcd.setCursor(0, 1);
  lcd.print("Dist: ");
  lcd.print(distanceCm(), 1);
  lcd.print(" cm");
}

void countdown() {
  for (int i = 3; i > 0; i--) {
    lcd.clear();
    lcd.print("Starting in:");
    lcd.setCursor(0, 1);
    lcd.print(i);
    delay(1000);
  }
  lcd.clear();
}

//Distance in front of the car in cm, 0 means nothing is close
int readUltrasonicCm() {
  //send the pulse
  pinMode(ULTRA_PIN, OUTPUT);
  digitalWrite(ULTRA_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(ULTRA_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(ULTRA_PIN, LOW);

  //wait for the echo on the same pin
  pinMode(ULTRA_PIN, INPUT);
  unsigned long us = pulseIn(ULTRA_PIN, HIGH, 3110);

  //58 us per cm, 0 if there was no echo
  return us / 58;
}

bool obstacleAhead() {
  int cm = readUltrasonicCm();
  return cm > 0 && cm < OBSTACLE_STOP_CM;
}

//Waits until nothing has been in front for half a second
void waitForObstacle() {
  unsigned long waitStart = millis();
  unsigned long clearStart = 0;

  stopMotors();
  lcd.clear();
  lcd.print("Obstacle ahead!");

  while (true) {
    if (obstacleAhead()) {
      clearStart = 0;
    } else if (clearStart == 0) {
      clearStart = millis();
    }

    if (clearStart != 0 && millis() - clearStart >= OBSTACLE_CLEAR_MS) {
      break;
    }

    //press a button to end the run
    if (buttonPressed()) {
      finished = true;
      return;
    }
    delay(ULTRA_INTERVAL_MS);
  }

  lcd.clear();
  resetSteering();

  //waiting doesn't use up the run time
  runTime = runTime + (millis() - waitStart);
}

//Needs 2 close readings in a row so one bad reading doesn't stop it
void checkObstacle() {
  lastCheck = millis();

  if (obstacleAhead()) {
    stopMotors();
    delay(ULTRA_INTERVAL_MS);
    if (obstacleAhead()) {
      waitForObstacle();
    }
    lastCheck = millis();
  }
}

//One full run
void run() {
  unsigned long startTime = millis();
  unsigned long lastScreen = 0;

  runTime = RUN_TIME_MS;
  lastCheck = 0;

  mode = FOLLOW;
  steerSide = FOLLOW;
  lastTouchSide = FOLLOW;
  finished = false;
  setLeftTicks(0);

  while (millis() - startTime < runTime) {
    followLine();
    if (finished) {
      break;
    }
    updateMotors();

    //only check for obstacles when it's not in a turn
    if (mode == FOLLOW && millis() - lastCheck >= ULTRA_INTERVAL_MS) {
      checkObstacle();
      if (finished) {
        break;
      }
    }

    //press a button to stop early
    if (buttonPressed()) {
      break;
    }

    //update the screen 4 times a second
    if (millis() - lastScreen >= 250) {
      lastScreen = millis();
      showRun(runTime - (millis() - startTime));
    }
  }

  stopMotors();
  unsigned long totalTime = millis() - startTime;
  delay(300);
  showResult(totalTime);
  waitForRelease();
}

void setup() {
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(LEFT_SENSOR, INPUT);
  pinMode(RIGHT_SENSOR, INPUT);
  pinMode(LEFT_ENCODER, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENCODER), leftEncoderISR, RISING);

  lcd.begin(16, 2);
  lcd.print("Press to start");
}

void loop() {
  if (buttonPressed()) {
    waitForRelease();
    countdown();
    run();
  }
}#include <LiquidCrystal.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

//Motor pins
const int IN1 = A1;
const int IN2 = A2;
const int IN3 = A3;
const int IN4 = 13;

//Sensor pins
const int LEFT_SENSOR = 12;
const int RIGHT_SENSOR = 11;
const int ULTRASONIC = 2;  //trig and echo are joined

//Speeds, right is higher because the car drifts
const int LEFT_FORWARD = 80;
const int RIGHT_FORWARD = 110;
const int STEER_INNER = -60;
const int STEER_OUTER = 100;

const int STOP_CM = 15;
const unsigned long CLEAR_TIME = 500;
const unsigned long CHECK_TIME = 65;

//Motors
int leftSpeed = 0;
int rightSpeed = 0;
unsigned long pwmStart = 0;

//Obstacle
int closeReadings = 0;
bool stopped = false;
unsigned long lastCheck = 0;
unsigned long clearStart = 0;

//Sets the motor speeds, negative is backwards
void setMotors(int left, int right) {
  leftSpeed = left;
  rightSpeed = right;
}

//Turns one motor on or off depending on its speed
void driveMotor(int pinA, int pinB, int speed, unsigned long phase) {
  unsigned long onTime = abs(speed) * 5000L / 255;

  if (phase >= onTime) {
    //off
    digitalWrite(pinA, LOW);
    digitalWrite(pinB, LOW);
  } else if (speed > 0) {
    //forward
    digitalWrite(pinA, HIGH);
    digitalWrite(pinB, LOW);
  } else {
    //backward
    digitalWrite(pinA, LOW);
    digitalWrite(pinB, HIGH);
  }
}

//Speed control for both motors, has to run all the time
void updateMotors() {
  unsigned long phase = micros() - pwmStart;

  //start a new cycle every 5 ms
  if (phase >= 5000) {
    pwmStart = micros();
    phase = 0;
  }

  driveMotor(IN1, IN2, leftSpeed, phase);
  driveMotor(IN3, IN4, rightSpeed, phase);
}

//Distance in front of the car in cm, 0 means nothing is close
int readDistance() {
  //send the pulse
  pinMode(ULTRASONIC, OUTPUT);
  digitalWrite(ULTRASONIC, LOW);
  delayMicroseconds(2);
  digitalWrite(ULTRASONIC, HIGH);
  delayMicroseconds(10);
  digitalWrite(ULTRASONIC, LOW);

  //wait for the echo on the same pin
  pinMode(ULTRASONIC, INPUT);
  unsigned long echoTime = pulseIn(ULTRASONIC, HIGH, 3110);

  //58 us per cm, 0 if there was no echo
  return echoTime / 58;
}

//Week 3 task 3: stop for obstacles
void checkObstacle() {
  int cm = readDistance();

  if (cm > 0 && cm < STOP_CM) {
    clearStart = 0;
    closeReadings++;

    //needs 2 close readings in a row
    if (closeReadings >= 2) {
      stopped = true;
    }
  } else {
    closeReadings = 0;

    //wait until it's been clear for half a second
    if (stopped) {
      if (clearStart == 0) {
        clearStart = millis();
      }
      if (millis() - clearStart >= CLEAR_TIME) {
        stopped = false;
      }
    }
  }

  lcd.setCursor(0, 0);
  lcd.print(cm);
  lcd.print(" cm   ");
}

//Week 2: line following
void followLine() {
  //LOW means black
  bool leftBlack = digitalRead(LEFT_SENSOR) == LOW;
  bool rightBlack = digitalRead(RIGHT_SENSOR) == LOW;

  if (leftBlack && !rightBlack) {
    setMotors(STEER_INNER, STEER_OUTER);
  } else if (rightBlack && !leftBlack) {
    setMotors(STEER_OUTER, STEER_INNER);
  } else {
    setMotors(LEFT_FORWARD, RIGHT_FORWARD);
  }
}

void setup() {
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(LEFT_SENSOR, INPUT);
  pinMode(RIGHT_SENSOR, INPUT);

  lcd.begin(16, 2);
  pwmStart = micros();
}

void loop() {
  if (millis() - lastCheck >= CHECK_TIME) {
    lastCheck = millis();
    checkObstacle();
  }

  if (stopped) {
    setMotors(0, 0);
  } else {
    followLine();
  }

  updateMotors();
}
