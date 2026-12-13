// robot car - IR remote control
// 2 = forward, 8 = back, 4 = right, 6 = left (have to hold them)
// 5 = flip the back servo, power button = on/off

#include <Servo.h>
#define DECODE_NEC
#include <IRremote.hpp>

// pins
#define IR_PIN      2
#define BACK_SERVO  3
#define TRIG        4
#define ECHO        5
#define SIDE_SERVO  6
#define IN3         8
#define IN2         9
#define IN1         10
#define IN4         11
#define EN_A        12   // enable 1,2
#define EN_B        13   // enable 3,4

// remote buttons (got these from the serial monitor)
#define BTN_POWER 0x00
#define BTN_2     0x11
#define BTN_4     0x14
#define BTN_5     0x15
#define BTN_6     0x16
#define BTN_8     0x19

// set to true if holding the buttons doesnt work in tinkercad,
// then you click once to go and click again to stop
bool clickMode = false;

Servo backServo;
Servo sideServo;

bool robotOn = false;
int motion = 0;        // 0 stop, 1 forward, 2 back, 3 left, 4 right
bool backUp = false;   // is the back servo at 180

// side servo goes 0, 90, 180, 90, 0, -90 and repeats
int sidePos[] = {0, 90, 180, 90, 0, -90};
int sideStep = 0;

unsigned long lastPress = 0;     // last time a drive button signal came in
unsigned long lastSignal = 0;    // last time anything came from the remote
unsigned long lastPowerPress = 0;
unsigned long lastSideMove = 0;
unsigned long lastPing = 0;

long distance = 0;


void setup() {
  Serial.begin(9600);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(EN_A, OUTPUT);
  pinMode(EN_B, OUTPUT);
  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);

  stopMotors();
  digitalWrite(EN_A, LOW);
  digitalWrite(EN_B, LOW);

  // led feedback off because pin 13 is being used for the motor driver
  IrReceiver.begin(IR_PIN, DISABLE_LED_FEEDBACK);

  Serial.println("ready, press power");
}


void loop() {
  checkRemote();

  if (!robotOn) return;

  // nothing from the remote for a bit = button let go, so stop
  if (!clickMode && motion != 0 && millis() - lastPress > 300) {
    stopMotors();
  }

  moveSideServo();

  // check distance every 100ms
  if (millis() - lastPing > 100) {
    lastPing = millis();
    distance = getDistance();
  }
}


void checkRemote() {
  if (!IrReceiver.decode()) return;

  int code = IrReceiver.decodedIRData.command;
  bool isRepeat = IrReceiver.decodedIRData.flags & IRDATA_FLAGS_IS_REPEAT;
  bool unknown = IrReceiver.decodedIRData.protocol == UNKNOWN;
  IrReceiver.resume();

  // the tinkercad remote sends an extra 0 right after every button,
  // which is the same as the power code. so if a 0 shows up right after
  // another signal its not a real power press, the button is just still held
  bool tooSoon = millis() - lastSignal < 300;
  lastSignal = millis();
  if (tooSoon && (code == 0 || unknown)) isRepeat = true;

  Serial.print("got: ");
  Serial.print(code, HEX);
  if (isRepeat) Serial.print(" (held)");
  Serial.println();

  if (isRepeat) {
    lastPress = millis();   // still holding, keep going
    return;
  }
  if (unknown) return;

  if (code == BTN_POWER) {
    if (millis() - lastPowerPress > 600) {   // so it doesnt flip twice
      lastPowerPress = millis();
      if (robotOn) turnOff();
      else turnOn();
    }
    return;
  }

  if (!robotOn) return;

  if (code == BTN_5) {
    backUp = !backUp;
    if (backUp) backServo.write(180);
    else backServo.write(0);
    return;
  }

  int newMotion;
  if (code == BTN_2) newMotion = 1;
  else if (code == BTN_8) newMotion = 2;
  else if (code == BTN_6) newMotion = 3;
  else if (code == BTN_4) newMotion = 4;
  else return;   // some other button

  if (clickMode && newMotion == motion) {
    stopMotors();
    return;
  }

  lastPress = millis();
  drive(newMotion);
}


void drive(int dir) {
  motion = dir;
  if (dir == 1) {          // forward
    digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
    digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  } else if (dir == 2) {   // backwards
    digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH);
    digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH);
  } else if (dir == 3) {   // left
    digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH);
    digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  } else if (dir == 4) {   // right
    digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
    digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH);
  }
}

void stopMotors() {
  motion = 0;
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}


void turnOn() {
  robotOn = true;
  backServo.attach(BACK_SERVO);
  sideServo.attach(SIDE_SERVO);
  backUp = false;
  backServo.write(0);
  sideStep = 0;
  setSide(sidePos[0]);
  lastSideMove = millis();
  stopMotors();
  digitalWrite(EN_A, HIGH);
  digitalWrite(EN_B, HIGH);
  Serial.println("ON");
}

void turnOff() {
  robotOn = false;
  stopMotors();
  digitalWrite(EN_A, LOW);
  digitalWrite(EN_B, LOW);
  backServo.detach();
  sideServo.detach();
  Serial.println("OFF");
}


// moves to the next side servo position every 600ms
void moveSideServo() {
  if (millis() - lastSideMove < 600) return;
  lastSideMove = millis();
  sideStep++;
  if (sideStep >= 6) sideStep = 0;
  setSide(sidePos[sideStep]);
}

// -90 to 180 needs a 270 degree servo, so use microseconds
// 500us = -90, 2500us = 180
void setSide(int angle) {
  int us = map(angle, -90, 180, 500, 2500);
  sideServo.writeMicroseconds(us);
}


long getDistance() {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  long t = pulseIn(ECHO, HIGH, 25000);
  return t / 58;   // cm
}
