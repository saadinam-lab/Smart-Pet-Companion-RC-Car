// ============================================================================
// ARDUINO UNO - BALL THROWER + 3-BALL TREAT DISPENSER + TOY SERVO + SURVIVAL
// ============================================================================
// Complete Game Flow:
//   1. TRACK MODE (UNO D7 == LOW):
//      - Ramp Gate CLOSED, Dispenser Gate CLOSED, Toy Servo DOWN (90 deg),
//        Flywheels OFF, D12 (SURVIVAL_CMD) = LOW.
//   2. FETCH & TREAT MODE (Car parks near beacon -> ESP32 D22 -> UNO D7 == HIGH):
//      - Immediately throws the pre-loaded ping-pong ball on arrival.
//      - Waits for ball returns in funnel (HW-201 on D2):
//          * Return #1 -> Throw ball again
//          * Return #2 -> Throw ball again
//          * Return #3 -> DISPENSE TREAT #1 + Throw ball again!
//          * Return #4 -> Throw ball again
//          * Return #5 -> Throw ball again
//          * Return #6 -> DISPENSE TREAT #2 -> ACTIVATE SURVIVAL MODE!
//   3. SURVIVAL / RUNAWAY MODE (after 2 treats dispensed):
//      - Detaches Ramp & Dispenser servos to free 100% L298N +5V current, then
//        smoothly sweeps Toy Servo (A0) from 90 deg -> 170 deg (upright!).
//      - Sets D12 (SURVIVAL_CMD) = HIGH -> ESP32 pivots 180 deg & runs away
//        while dodging obstacles!
//      - Holds for SURVIVAL_DURATION (25 s), then lowers Toy Servo back to
//        90 deg, sets D12 = LOW, re-attaches gates, and resets counters.
//
// Wiring Summary:
//   - Upper L298N Flywheels : ENA=D5, IN1=D8, IN2=D9 | ENB=D6, IN3=D10, IN4=D11
//   - HW-201 Ball Sensor    : OUT=D2, VCC=UNO 5V, GND=Common GND
//   - Ramp Gate Servo       : Signal=D3,  Red=L298N +5V, Brown=Common GND
//   - Dispenser Gate Servo  : Signal=D4,  Red=L298N +5V, Brown=Common GND
//   - Toy Servo (3rd)       : Signal=A0,  Red=L298N +5V, Brown=Common GND
//   - Sync Wire 1 (Already) : ESP32 D22 -> [1k ohm] -> UNO D7 (CAR_PARKED)
//   - Sync Wire 2           : UNO D12 -> [1k ohm] -> ESP32 TX2 (GPIO 17)
//                             ESP32 TX2 -> [1k ohm + 1k ohm in series] -> GND
//   - Common Ground         : ESP32 GND <-> UNO GND <-> L298N GND
// ============================================================================

#include <Servo.h>

// ---------- Pin Map ----------
const int ENA = 5, IN1 = 8, IN2 = 9;
const int ENB = 6, IN3 = 10, IN4 = 11;

const int SENSOR_PIN       = 2;   // HW-201 (LM393) OUT: LOW = ping-pong ball detected
const int RAMP_SERVO_PIN   = 3;   // MG90S Ramp Gate Servo
const int DISP_SERVO_PIN   = 4;   // MG90S Dispenser Box Servo
const int TOY_SERVO_PIN    = A0;  // 3rd Servo (MG90S): 90 deg = down, 170 deg = upright (Survival!)
const int CAR_PARKED_PIN   = 7;   // Input from ESP32 D22 via 1k ohm (HIGH = car parked)
const int SURVIVAL_CMD_PIN = 12;  // Output to ESP32 TX2 via 1k/2k divider (HIGH = RUN AWAY!)

// ---------- Servo Angles ----------
const int RAMP_CLOSED = 0;
const int RAMP_OPEN   = 90;
const int DISP_CLOSED = 90;       // Preserved user-tuned closed angle
const int DISP_OPEN   = 0;        // Preserved user-tuned open angle
const int TOY_DOWN    = 90;       // Normal tracking/fetch position
const int TOY_UP      = 190;      // Upright position (avoids 180 deg hard end-stop stall!)

// ---------- Game Rules & Timings (ms) ----------
const int BALLS_PER_TREAT             = 3;      // 3 ball returns = 1 treat
const int TREATS_FOR_SURVIVAL         = 2;      // 2 treats (6 returns total) -> Survival Mode!
const unsigned long BALL_SETTLE_TIME  = 350;
const unsigned long SPINUP_TIME       = 1100;
const unsigned long GATE_OPEN_TIME    = 750;
const unsigned long DISP_OPEN_TIME    = 600;
const unsigned long CYCLE_PAUSE       = 1000;
const unsigned long SURVIVAL_DURATION = 25000;  // 25 seconds of Run-Away / Survival Mode

Servo rampGate;
Servo dispGate;
Servo toyServo;

bool hasThrownOnArrival = false;
int ballReturnCount = 0;
int treatCount = 0;
unsigned long lastStatusMs = 0;

volatile bool ballEdgeLatched = false;
volatile unsigned long lastBallIrqMs = 0;

void onBallSensorFall() {
  unsigned long now = millis();
  if (now - lastBallIrqMs > 150) {
    ballEdgeLatched = true;
    lastBallIrqMs = now;
  }
}

void motorsOn() {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  analogWrite(ENA, 255);
  analogWrite(ENB, 255);
}

void motorsOff() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

// Smooth, low-current Toy Servo sweep: detaches gate servos so 100% +5V current goes to Toy Servo
void moveToySmooth(int startDeg, int endDeg) {
  if (rampGate.attached()) rampGate.detach();
  if (dispGate.attached()) dispGate.detach();
  if (!toyServo.attached()) toyServo.attach(TOY_SERVO_PIN);

  if (startDeg <= endDeg) {
    for (int pos = startDeg; pos <= endDeg; pos += 5) {
      toyServo.write(pos);
      delay(25);
    }
  } else {
    for (int pos = startDeg; pos >= endDeg; pos -= 5) {
      toyServo.write(pos);
      delay(25);
    }
  }
  toyServo.write(endDeg);
}

void attachGateServosClosed() {
  if (!rampGate.attached()) rampGate.attach(RAMP_SERVO_PIN);
  if (!dispGate.attached()) dispGate.attach(DISP_SERVO_PIN);
  rampGate.write(RAMP_CLOSED);
  dispGate.write(DISP_CLOSED);
}

// Fast interrupt-assisted check tuned for a lightweight, fast-rolling ping-pong ball
bool ballDetected() {
  if (ballEdgeLatched) {
    ballEdgeLatched = false;
    return true;
  }
  if (digitalRead(SENSOR_PIN) == LOW) {
    delay(10);
    return (digitalRead(SENSOR_PIN) == LOW);
  }
  return false;
}

// Debounced check of ESP32 CAR_PARKED signal (HIGH = car is parked near beacon)
bool isCarParkedAtBeacon() {
  int highHits = 0;
  for (int i = 0; i < 5; i++) {
    if (digitalRead(CAR_PARKED_PIN) == HIGH) highHits++;
    delay(4);
  }
  return (highHits >= 4);
}

void dispenseTreat() {
  Serial.println("[UNO] Dispensing treat!");
  dispGate.write(DISP_OPEN);
  delay(DISP_OPEN_TIME);
  dispGate.write(DISP_CLOSED);
  delay(300);
}

void throwBall() {
  Serial.println("[UNO] Spinning up flywheels & throwing ball...");
  delay(BALL_SETTLE_TIME);

  motorsOn();
  delay(SPINUP_TIME);

  rampGate.write(RAMP_OPEN);
  delay(GATE_OPEN_TIME);

  rampGate.write(RAMP_CLOSED);
  delay(250);
  motorsOff();
  Serial.println("[UNO] Ball thrown!");
}

void waitForFunnelClear() {
  unsigned long clearStart = millis();
  while ((digitalRead(SENSOR_PIN) == LOW) && (millis() - clearStart < 3500)) {
    delay(50);
  }
  noInterrupts();
  ballEdgeLatched = false;
  interrupts();
}

void runSurvivalMode() {
  Serial.println("\n[UNO] === 2 TREATS DISPENSED -> ACTIVATING SURVIVAL MODE! ===");

  // 1. Brief settle after dispenser closes, then pop Toy Servo smoothly 90 -> 170 deg
  delay(300);
  moveToySmooth(TOY_DOWN, TOY_UP);
  delay(250);

  // 2. Command ESP32 Car to flee & dodge obstacles (D12 = HIGH)
  digitalWrite(SURVIVAL_CMD_PIN, HIGH);
  Serial.println("[UNO] Toy UP (170 deg) & SURVIVAL_CMD (D12) = HIGH! Running for 25s...");

  // 3. Blink onboard orange LED rapidly while Survival Mode is active
  unsigned long startMs = millis();
  while (millis() - startMs < SURVIVAL_DURATION) {
    digitalWrite(LED_BUILTIN, (millis() / 150) % 2);
    delay(50);
  }

  // 4. End Survival Mode: stop car command, lower toy smoothly back to 90 deg, re-attach gates
  digitalWrite(SURVIVAL_CMD_PIN, LOW);
  digitalWrite(LED_BUILTIN, LOW);
  moveToySmooth(TOY_UP, TOY_DOWN);
  delay(200);
  toyServo.detach(); // Zero idle current draw during normal Track/Fetch mode

  attachGateServosClosed();
  delay(200);

  hasThrownOnArrival = false;
  ballReturnCount = 0;
  treatCount = 0;
  waitForFunnelClear();

  Serial.println("[UNO] === SURVIVAL MODE COMPLETE -> Reset to Track/Fetch Mode ===\n");
}

void setup() {
  Serial.begin(9600);
  Serial.println("[UNO] BOOT - Fetch (3 balls = 1 treat) + Toy Servo (A0) + Survival Mode");

  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(SENSOR_PIN, INPUT_PULLUP);
  pinMode(CAR_PARKED_PIN, INPUT);
  pinMode(SURVIVAL_CMD_PIN, OUTPUT);
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(SURVIVAL_CMD_PIN, LOW);
  digitalWrite(LED_BUILTIN, LOW);

  motorsOff();

  // Keep gate servos closed while running Toy Servo boot self-test on A0
  attachGateServosClosed();
  delay(300);

  Serial.println("[UNO] Testing Toy Servo on A0 (UP -> DOWN)...");
  moveToySmooth(TOY_DOWN, TOY_UP);
  delay(600);
  moveToySmooth(TOY_UP, TOY_DOWN);
  delay(200);
  toyServo.detach();

  attachGateServosClosed();
  attachInterrupt(digitalPinToInterrupt(SENSOR_PIN), onBallSensorFall, FALLING);

  delay(400);
  Serial.println("[UNO] Ready! Waiting for ESP32 car to park (D7=HIGH)...");
}

void loop() {
  bool parked = isCarParkedAtBeacon();
  digitalWrite(LED_BUILTIN, parked ? HIGH : LOW);

  if (millis() - lastStatusMs >= 1000) {
    lastStatusMs = millis();
    Serial.print("[UNO] D7_Parked=");
    Serial.print(parked ? 1 : 0);
    Serial.print(" | D2_Ball=");
    Serial.print(digitalRead(SENSOR_PIN) == LOW ? 1 : 0);
    Serial.print(" | Returns=");
    Serial.print(ballReturnCount);
    Serial.print("/");
    Serial.print(BALLS_PER_TREAT);
    Serial.print(" | Treats=");
    Serial.print(treatCount);
    Serial.print("/");
    Serial.println(TREATS_FOR_SURVIVAL);
  }

  if (!parked) {
    if (hasThrownOnArrival) {
      Serial.println("[UNO] Car resumed tracking -> Resetting fetch session.");
      hasThrownOnArrival = false;
      ballReturnCount = 0;
      treatCount = 0;
    }
    delay(30);
    return;
  }

  // Step 1: Car just parked near beacon -> Throw the initial pre-loaded ball!
  if (!hasThrownOnArrival) {
    Serial.println("[UNO] Car parked -> Initial ball throw!");
    throwBall();
    waitForFunnelClear();
    delay(CYCLE_PAUSE);
    hasThrownOnArrival = true;
    Serial.println("[UNO] Waiting for ball returns (3 returns = 1 treat)...");
    return;
  }

  // Step 2: Count ball returns in the funnel
  if (ballDetected()) {
    ballReturnCount++;
    Serial.print("[UNO] Ball returned #");
    Serial.print(ballReturnCount);
    Serial.print(" of ");
    Serial.println(BALLS_PER_TREAT);

    if (ballReturnCount >= BALLS_PER_TREAT) {
      // 3rd ball return -> Dispense 1 treat!
      ballReturnCount = 0;
      treatCount++;
      Serial.print("[UNO] >>> 3 balls returned! Dispensing Treat #");
      Serial.println(treatCount);
      dispenseTreat();

      if (treatCount >= TREATS_FOR_SURVIVAL) {
        // 2nd treat dispensed -> Pop toy upright & start Survival Mode!
        runSurvivalMode();
        return;
      }
    }

    // Throw the ball again for the next fetch!
    throwBall();
    waitForFunnelClear();
    delay(CYCLE_PAUSE);
  }

  delay(30);
}
