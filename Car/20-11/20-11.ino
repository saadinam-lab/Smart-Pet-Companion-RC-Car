// ============================================================================
// SMART CAR TRACKER (ESP32) - 360 STEP-SCAN -> FAST-GO + 3x IR + SYNCED US
// ============================================================================
// Architecture (TinyML & old blind search excluded):
//   1. Startup & Periodic 360-Deg Step-by-Step Radar Scan:
//      - As soon as ESP-NOW connects, car stays in place and rotates bit-by-bit
//        in 10 deliberate ~36-deg steps (full 360 deg).
//      - At each step it stops completely for 240ms (zero motor EMI) to measure
//        clean average foil RSSI, Synced Ultrasonic (US_Bcn), and 3x 38kHz IR.
//      - Ranks all 10 headings (Front IR > US_Bcn > Peak Foil RSSI + Rear-IR opposite),
//        rotates via the shortest path to the winning heading, then enters FAST GO.
//   2. Fast GO Mode + Automatic Re-Scan:
//      - Front IR locked (L/R): High-speed pursuit with crisp 4WD skid-steer curving.
//      - Rear IR hit (B): Immediate stop & 180-deg turnaround toward collar.
//      - RF-only GO (no IR yet): Fast monitored straight sprint (~2.5s) with continuous
//        22ms obstacle/IR/arrival checks, then stops cleanly for a fresh 360-deg scan.
//   3. Target Arrival Lock (50-60 cm buffer) & Fast 3-Sensor Obstacle Avoidance.
//
// Hardware Pin Map (ESP32 DevKit V1):
//   - Left Motor (L298N)      : IN1=15, IN2=5, ENA=25 (1 kHz PWM)
//   - Right Motor (L298N)     : IN3=18, IN4=19, ENB=23 (1 kHz PWM)
//   - Obstacle US Left        : TRIG=27, ECHO=26
//   - Obstacle US Center      : TRIG=32, ECHO=33
//   - Obstacle US Right       : TRIG=12, ECHO=14
//   - Beacon RX US (Taped TX) : TRIG=4 (D4), ECHO=16 (RX2)
//   - IR Receivers (TSOP18238): LEFT=34, RIGHT=35, BACK=21 (D21, INPUT_PULLUP)
//   - Status LED              : GPIO 2
// ============================================================================

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "esp_timer.h"
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

// =================== PIN ASSIGNMENTS ===================
#define IN1_PIN         15   // Left Motor Dir 1
#define IN2_PIN         5    // Left Motor Dir 2
#define ENA_PIN         25   // Left Motor Speed PWM

#define IN3_PIN         18   // Right Motor Dir 1
#define IN4_PIN         19   // Right Motor Dir 2
#define ENB_PIN         23   // Right Motor Speed PWM

// 3x Obstacle Avoidance HC-SR04 Sensors
#define TRIG_LEFT       27
#define ECHO_LEFT       26

#define TRIG_CENTER     32
#define ECHO_CENTER     33

#define TRIG_RIGHT      12
#define ECHO_RIGHT      14

// 4th HC-SR04 (Transmitter taped over - receives Beacon's ultrasonic pings)
#define TRIG_BEACON_RX  4    // D4
#define ECHO_BEACON_RX  16   // RX2

// 3x TSOP18238 IR Receivers (Active LOW, powered from ESP32 3.3V & GND)
#define TSOP_LEFT_PIN   34   // Front-Left IR
#define TSOP_RIGHT_PIN  35   // Front-Right IR
#define TSOP_BACK_PIN   21   // D21: Rear IR (internal INPUT_PULLUP, away from EN pin!)

#define STATUS_LED      2

// =================== MOTOR & PWM CONFIG ===================
#define PWM_FREQ           1000 // 1 kHz eliminates 5 kHz DC motor whine/choking
#define PWM_RES            8

#define SPEED_GO           210  // Fast pursuit once heading/IR is locked
#define SPEED_CURVE_IN     25   // Low inside-wheel PWM so 4WD skid-steer turns cleanly
#define SPEED_APPROACH     152  // Controlled slowdown near target (< 100 cm)
#define SPEED_APPROACH_IN  0    // Inside wheel stopped for tight curve near target
#define SPEED_SEARCH_PIVOT 185  // Enough torque to break 4WD skid-steer friction cleanly
#define SPEED_OBS_PIVOT    185  // Crisp turn away from obstacles
#define SPEED_REVERSE      185  // Escape reverse speed

#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  #define INIT_PWM() do { \
    ledcAttach(ENA_PIN, PWM_FREQ, PWM_RES); \
    ledcAttach(ENB_PIN, PWM_FREQ, PWM_RES); \
  } while(0)
  #define SET_SPEED_A(val) ledcWrite(ENA_PIN, (val))
  #define SET_SPEED_B(val) ledcWrite(ENB_PIN, (val))
#else
  #define INIT_PWM() do { \
    ledcSetup(0, PWM_FREQ, PWM_RES); \
    ledcAttachPin(ENA_PIN, 0); \
    ledcSetup(1, PWM_FREQ, PWM_RES); \
    ledcAttachPin(ENB_PIN, 1); \
  } while(0)
  #define SET_SPEED_A(val) ledcWrite(0, (val))
  #define SET_SPEED_B(val) ledcWrite(1, (val))
#endif

// =================== TRACKING & 360-SCAN TUNING ===================
// Synced ultrasonic offset (us): calibrated from field logs
#define BEACON_US_OFFSET_US     2950

// Target stopping buffer (cm) & hysteresis
#define TARGET_STOP_CM          60.0f
#define TARGET_RESUME_CM        78.0f
#define RSSI_STOP_DBM          -34.0f  // Point-blank fallback only when US_Bcn is unavailable
#define RSSI_BACKUP_DBM        -46.0f
#define RSSI_RESUME_DBM        -50.0f

// Speed-scaled obstacle safety thresholds (cm)
#define OBS_FRONT_STOP_FAST_CM  38.0f  // Earlier trigger when moving fast in GO mode
#define OBS_FRONT_STOP_SLOW_CM  26.0f  // Tighter trigger when creeping near target
#define OBS_FRONT_REV_CM        18.0f
#define OBS_RIGHT_AVOID_CM      21.0f  // Working Right sensor triggers immediately
#define OBS_LEFT_AVOID_CM       14.0f  // Below Left-sensor hardware glitch floor

// Timeouts & fast obstacle polling
#define BEACON_TIMEOUT_MS       1500
#define IR_HOLD_MS              320    // Holds IR lock smoothly between 35ms collar bursts
#define BEACON_US_HOLD_MS       600
#define BEACON_US_WAIT_US       24000
#define OBS_POLL_INTERVAL_MS    22     // Fast Center obstacle refresh

// 360-Degree Step-by-Step Search -> Fast GO settings
// TUNE SWEEP_PIVOT_MS if 10 steps turn less than 360 deg (increase) or more than 360 deg (decrease)
#define SWEEP_STEPS             10     // 10 steps x ~36 deg = full 360 deg
#define SWEEP_PIVOT_MS          165    // Pulse duration for ~36 deg turn on 4WD chassis
#define SWEEP_SETTLE_MS         240    // Motor-off pause per step (~6-7 RF packets + IR + US)
#define GO_SPRINT_MS            2400   // Fast straight cruise duration before stopping to re-scan 360
#define GO_SLICE_MS             120    // Check obstacles/IR/arrival continuously during GO

// =================== PACKET STRUCTURE ===================
// Must match collar_20-11.ino byte-for-byte
#define MSG_RF_IR_FAST   0
#define MSG_US_SYNC_PING 1

typedef struct __attribute__((packed)) {
  char magic[8];      // "STARX_V2"
  uint8_t msgType;
  uint16_t seq;
  uint8_t flags;
} BeaconPacket;

#define PARK_NONE         0
#define PARK_BEACON_US    1
#define PARK_CLOSE_BACKUP 2

// =================== GLOBAL STATE ===================
volatile float current_rssi = -80.0f;
volatile float smoothed_rssi = -80.0f;
volatile unsigned long lastBeaconTimeMs = 0;
volatile bool beaconConnected = false;

// Clean motor-off RSSI sampler
volatile bool sampleModeActive = false;
volatile float rssiSampleSum = 0.0f;
volatile int rssiSampleCount = 0;

// Core 2.x promiscuous RSSI fallback state
uint8_t beaconMac[6] = {0};
volatile bool beaconMacKnown = false;
volatile float lastPromiscRssi = -80.0f;

// Pulse-width filtered TSOP18238 IR state (rejects <250us EMI spikes & stuck-LOW pins)
// Collar sends 1200us 38kHz pulses -> TSOP outputs clean 400-4500us ACTIVE-LOW pulses.
volatile int64_t fallLeftUs    = 0;
volatile int64_t fallRightUs   = 0;
volatile int64_t fallBackUs    = 0;
volatile int64_t lastLeftIrUs  = 0;
volatile int64_t lastRightIrUs = 0;
volatile int64_t lastBackIrUs  = 0;
int lastIrSide = 0; // -1 = Left, 0 = Center/None, +1 = Right

// Synced Beacon Ultrasonic Receiver state (D4 / RX2)
volatile bool usResultPending = false;
volatile bool obstacleReadInProgress = false;
volatile int64_t lastUsArmUs = 0;
volatile int64_t beaconEchoRiseUs = 0;
volatile int64_t beaconEchoFallUs = 0;
volatile bool beaconEchoDone = false;

float dist_beacon_cm = 999.0f;
unsigned long lastBeaconUsValidMs = 0;
bool beaconUsValid = false;

// 3x Obstacle Ultrasonic distances (cm) & side debounce counters
float dist_center = 200.0f;
float dist_left   = 200.0f;
float dist_right  = 200.0f;
int leftSideHits  = 0;
int rightSideHits = 0;
bool sidePollToggle = false;
unsigned long lastObstacleReadMs = 0;

// Navigation State
bool isParkedAtTarget = false;
int parkReason = PARK_NONE;
bool startupScanDone = false;  // Guarantees a full 360 scan right after connection
bool headingLocked = false;
unsigned long goStartMs = 0;
unsigned long lastLogMs = 0;

// =================== HARDWARE ISRs ===================
void IRAM_ATTR onLeftIrChange() {
  int64_t now = esp_timer_get_time();
  if (digitalRead(TSOP_LEFT_PIN) == LOW) {
    fallLeftUs = now;
  } else if (fallLeftUs > 0) {
    int64_t w = now - fallLeftUs;
    if (w >= 250 && w <= 6500) lastLeftIrUs = now;
    fallLeftUs = 0;
  }
}

void IRAM_ATTR onRightIrChange() {
  int64_t now = esp_timer_get_time();
  if (digitalRead(TSOP_RIGHT_PIN) == LOW) {
    fallRightUs = now;
  } else if (fallRightUs > 0) {
    int64_t w = now - fallRightUs;
    if (w >= 250 && w <= 6500) lastRightIrUs = now;
    fallRightUs = 0;
  }
}

void IRAM_ATTR onBackIrChange() {
  int64_t now = esp_timer_get_time();
  if (digitalRead(TSOP_BACK_PIN) == LOW) {
    fallBackUs = now;
  } else if (fallBackUs > 0) {
    int64_t w = now - fallBackUs;
    if (w >= 250 && w <= 6500) lastBackIrUs = now;
    fallBackUs = 0;
  }
}

void IRAM_ATTR onBeaconEchoChange() {
  int64_t nowUs = esp_timer_get_time();
  if (digitalRead(ECHO_BEACON_RX) == HIGH) {
    beaconEchoRiseUs = nowUs;
  } else {
    if (beaconEchoRiseUs > 0 && !beaconEchoDone) {
      beaconEchoFallUs = nowUs;
      beaconEchoDone = true;
    }
  }
}

// =================== MOTOR CONTROL ===================
void stopCar() {
  digitalWrite(IN1_PIN, LOW); digitalWrite(IN2_PIN, LOW);
  digitalWrite(IN3_PIN, LOW); digitalWrite(IN4_PIN, LOW);
  SET_SPEED_A(0);
  SET_SPEED_B(0);
}

void softStop(int settleMs = 35) {
  stopCar();
  if (settleMs > 0) delay(settleMs);
}

void driveForward(int spd) {
  digitalWrite(IN1_PIN, LOW);  digitalWrite(IN2_PIN, HIGH);
  digitalWrite(IN3_PIN, LOW);  digitalWrite(IN4_PIN, HIGH);
  SET_SPEED_A(spd);
  SET_SPEED_B(spd);
}

void driveDiff(int leftSpd, int rightSpd) {
  digitalWrite(IN1_PIN, LOW);  digitalWrite(IN2_PIN, HIGH);
  digitalWrite(IN3_PIN, LOW);  digitalWrite(IN4_PIN, HIGH);
  SET_SPEED_A(leftSpd);
  SET_SPEED_B(rightSpd);
}

void driveBackward(int spd) {
  digitalWrite(IN1_PIN, HIGH); digitalWrite(IN2_PIN, LOW);
  digitalWrite(IN3_PIN, HIGH); digitalWrite(IN4_PIN, LOW);
  SET_SPEED_A(spd);
  SET_SPEED_B(spd);
}

void turnLeft(int spd) {
  digitalWrite(IN1_PIN, HIGH); digitalWrite(IN2_PIN, LOW);
  digitalWrite(IN3_PIN, LOW);  digitalWrite(IN4_PIN, HIGH);
  SET_SPEED_A(spd);
  SET_SPEED_B(spd);
}

void turnRight(int spd) {
  digitalWrite(IN1_PIN, LOW);  digitalWrite(IN2_PIN, HIGH);
  digitalWrite(IN3_PIN, HIGH); digitalWrite(IN4_PIN, LOW);
  SET_SPEED_A(spd);
  SET_SPEED_B(spd);
}

// =================== HELPER FUNCTIONS ===================
bool isLeftIrSeen() {
  return lastLeftIrUs > 0 && (esp_timer_get_time() - lastLeftIrUs) < ((int64_t)IR_HOLD_MS * 1000LL);
}

bool isRightIrSeen() {
  return lastRightIrUs > 0 && (esp_timer_get_time() - lastRightIrUs) < ((int64_t)IR_HOLD_MS * 1000LL);
}

bool isBackIrSeen() {
  return lastBackIrUs > 0 && (esp_timer_get_time() - lastBackIrUs) < ((int64_t)IR_HOLD_MS * 1000LL);
}

bool isFrontIrSeen() {
  return isLeftIrSeen() || isRightIrSeen();
}

void clearIrHistory() {
  lastLeftIrUs = 0;
  lastRightIrUs = 0;
  lastBackIrUs = 0;
}

// Safe single ultrasonic read with tight timeout (6ms = ~103cm max) & floating-pin guard
float measureObstacleSafe(int trigPin, int echoPin, unsigned long timeoutUs) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, timeoutUs);
  if (duration <= 250 || duration > (long)timeoutUs) return 200.0f;

  float dist = (duration * 0.0343f) / 2.0f;
  if (dist < 3.0f || dist > 200.0f) return 200.0f;
  return dist;
}

// Fast interleaved obstacle read: Center refreshes every cycle (~25ms), Left/Right alternate
void readObstacleSensors() {
  obstacleReadInProgress = true;
  dist_center = measureObstacleSafe(TRIG_CENTER, ECHO_CENTER, 6000);
  delay(3);

  sidePollToggle = !sidePollToggle;
  if (sidePollToggle) {
    dist_right = measureObstacleSafe(TRIG_RIGHT, ECHO_RIGHT, 5000);
    if (dist_right < OBS_RIGHT_AVOID_CM) rightSideHits++;
    else rightSideHits = 0;
  } else {
    dist_left = measureObstacleSafe(TRIG_LEFT, ECHO_LEFT, 5000);
    if (dist_left < OBS_LEFT_AVOID_CM) leftSideHits++;
    else leftSideHits = 0;
  }

  obstacleReadInProgress = false;
  lastObstacleReadMs = millis();
}

// Non-blocking evaluation of synced Beacon->Car ultrasonic Time-of-Flight
void processSyncedBeaconUltrasonic() {
  if (!usResultPending) return;

  int64_t nowUs = esp_timer_get_time();
  if (beaconEchoDone) {
    usResultPending = false;
    if (beaconEchoFallUs > beaconEchoRiseUs) {
      int64_t pulseWidthUs = beaconEchoFallUs - beaconEchoRiseUs;
      if (pulseWidthUs > 250) {
        int64_t tofUs = (beaconEchoFallUs - lastUsArmUs) - BEACON_US_OFFSET_US;
        if (tofUs >= 60 && tofUs <= 16000) {
          float measuredCm = (float)tofUs * 0.0343f;
          if (beaconUsValid) {
            dist_beacon_cm = (0.55f * measuredCm) + (0.45f * dist_beacon_cm);
          } else {
            dist_beacon_cm = measuredCm;
          }
          lastBeaconUsValidMs = millis();
          beaconUsValid = true;
        }
      }
    }
  } else if (nowUs - lastUsArmUs > BEACON_US_WAIT_US) {
    usResultPending = false;
  }
}

void refreshSensorTimers() {
  unsigned long now = millis();
  if (now - lastBeaconTimeMs > BEACON_TIMEOUT_MS) {
    beaconConnected = false;
  }
  if (now - lastBeaconUsValidMs > BEACON_US_HOLD_MS) {
    beaconUsValid = false;
  }

  processSyncedBeaconUltrasonic();

  int64_t sinceUsArm = esp_timer_get_time() - lastUsArmUs;
  if (!usResultPending && sinceUsArm > 28000 && (now - lastObstacleReadMs >= OBS_POLL_INTERVAL_MS)) {
    readObstacleSensors();
  }
}

// Measure clean motor-off RSSI + capture fresh IR & US_Bcn readings at current angle
float sampleHeadingClean(int waitMs, bool &sawL, bool &sawR, bool &sawB, bool &sawUs) {
  clearIrHistory();
  rssiSampleSum = 0.0f;
  rssiSampleCount = 0;
  sampleModeActive = true;

  sawL = false;
  sawR = false;
  sawB = false;
  sawUs = false;

  unsigned long start = millis();
  while (millis() - start < (unsigned long)waitMs) {
    refreshSensorTimers();
    if (isLeftIrSeen())  sawL = true;
    if (isRightIrSeen()) sawR = true;
    if (isBackIrSeen())  sawB = true;
    if (beaconUsValid)   sawUs = true;
    delay(4);
  }

  sampleModeActive = false;
  if (rssiSampleCount > 0) {
    return rssiSampleSum / (float)rssiSampleCount;
  }
  return smoothed_rssi;
}

// =================== ESP-NOW RECEIVE CALLBACK ===================
void handleValidBeaconPacket(float rawRssi, const uint8_t *data, int len) {
  if (len != sizeof(BeaconPacket)) return;
  const BeaconPacket *p = (const BeaconPacket *)data;
  if (memcmp(p->magic, "STARX_V2", 8) != 0) return;

  if (rawRssi < -10.0f && rawRssi > -105.0f) {
    current_rssi = rawRssi;
    smoothed_rssi = (0.35f * rawRssi) + (0.65f * smoothed_rssi);
    if (sampleModeActive) {
      rssiSampleSum += rawRssi;
      rssiSampleCount++;
    }
  }

  if (p->msgType == MSG_US_SYNC_PING && !obstacleReadInProgress) {
    int64_t nowUs = esp_timer_get_time();
    if (nowUs - lastUsArmUs > 40000) {
      beaconEchoDone = false;
      beaconEchoRiseUs = 0;
      beaconEchoFallUs = 0;
      lastUsArmUs = nowUs;

      digitalWrite(TRIG_BEACON_RX, LOW);
      delayMicroseconds(2);
      digitalWrite(TRIG_BEACON_RX, HIGH);
      delayMicroseconds(10);
      digitalWrite(TRIG_BEACON_RX, LOW);

      usResultPending = true;
    }
  }

  lastBeaconTimeMs = millis();
  beaconConnected = true;
}

#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  float raw = -80.0f;
  if (info && info->rx_ctrl != NULL) {
    raw = (float)info->rx_ctrl->rssi;
  }
  handleValidBeaconPacket(raw, data, len);
}
#else
void IRAM_ATTR onPromiscuousRx(void *buf, wifi_promiscuous_pkt_type_t type) {
  if (type != WIFI_PKT_MGMT) return;
  const wifi_promiscuous_pkt_t *ppkt = (const wifi_promiscuous_pkt_t *)buf;
  if (ppkt->rx_ctrl.sig_len < 24) return;
  if (ppkt->payload[0] == 0xD0) {
    if (!beaconMacKnown || memcmp(&ppkt->payload[10], beaconMac, 6) == 0) {
      lastPromiscRssi = (float)ppkt->rx_ctrl.rssi;
    }
  }
}

void onDataRecv(const uint8_t *mac, const uint8_t *data, int len) {
  if (mac != NULL && !beaconMacKnown) {
    memcpy(beaconMac, mac, 6);
    beaconMacKnown = true;
  }
  handleValidBeaconPacket(lastPromiscRssi, data, len);
}
#endif

// =================== NAVIGATION BEHAVIORS ===================
int checkTargetReached() {
  if (beaconUsValid) {
    if (dist_beacon_cm <= TARGET_STOP_CM) return PARK_BEACON_US;
    if (dist_center <= 28.0f && isFrontIrSeen() && smoothed_rssi >= RSSI_BACKUP_DBM) {
      return PARK_CLOSE_BACKUP;
    }
    return PARK_NONE;
  }

  if (dist_center >= 22.0f && dist_center <= TARGET_STOP_CM &&
      isFrontIrSeen() && smoothed_rssi >= RSSI_BACKUP_DBM) {
    return PARK_CLOSE_BACKUP;
  }
  if (smoothed_rssi >= RSSI_STOP_DBM) return PARK_CLOSE_BACKUP;

  return PARK_NONE;
}

bool shouldResumeFromPark() {
  if (parkReason == PARK_CLOSE_BACKUP) {
    if (dist_center <= 36.0f && isFrontIrSeen()) return false;
  }
  if (beaconUsValid) {
    return dist_beacon_cm > TARGET_RESUME_CM;
  }
  return (dist_center > TARGET_RESUME_CM) && (smoothed_rssi < RSSI_RESUME_DBM);
}

bool handleObstacles(float frontStopCm) {
  if (dist_center < frontStopCm) {
    softStop(35);
    dist_right = measureObstacleSafe(TRIG_RIGHT, ECHO_RIGHT, 6000);
    delay(3);
    dist_left  = measureObstacleSafe(TRIG_LEFT, ECHO_LEFT, 6000);

    if (dist_center < OBS_FRONT_REV_CM) {
      Serial.printf("[OBS] Very close front (%.0f cm) -> Reverse & turn\n", dist_center);
      driveBackward(SPEED_REVERSE);
      delay(190);
      softStop(30);
    } else {
      Serial.printf("[OBS] Front obstacle (%.0f cm) -> Stop & steer open side\n", dist_center);
    }

    if (dist_right < 26.0f && dist_left >= 26.0f) turnLeft(SPEED_OBS_PIVOT);
    else if (dist_left < 26.0f && dist_right >= 26.0f) turnRight(SPEED_OBS_PIVOT);
    else if (dist_left >= dist_right) turnLeft(SPEED_OBS_PIVOT);
    else turnRight(SPEED_OBS_PIVOT);

    delay(195);
    softStop(30);
    headingLocked = false; // Re-scan cleanly after avoiding obstacle
    return true;
  }

  if (rightSideHits >= 1 && leftSideHits < 2) {
    Serial.printf("[OBS] Right obstacle (%.0f cm) -> Steer Left\n", dist_right);
    softStop(25);
    turnLeft(SPEED_OBS_PIVOT);
    delay(125);
    softStop(25);
    rightSideHits = 0;
    headingLocked = false;
    return true;
  }

  if (leftSideHits >= 2 && rightSideHits == 0) {
    Serial.printf("[OBS] Left obstacle (%.0f cm) -> Steer Right\n", dist_left);
    softStop(25);
    turnRight(SPEED_OBS_PIVOT);
    delay(125);
    softStop(25);
    leftSideHits = 0;
    headingLocked = false;
    return true;
  }

  return false;
}

// Responsive wait loop that monitors obstacles, arrival & IR every few ms
bool smartDelay(unsigned long durationMs, bool stopOnFrontIr, bool stopOnBackIr,
                bool stopOnForwardDanger, float frontStopCm) {
  unsigned long start = millis();
  while (millis() - start < durationMs) {
    refreshSensorTimers();
    if (!beaconConnected) {
      stopCar();
      return true;
    }
    if (stopOnFrontIr && isFrontIrSeen()) return true;
    if (stopOnBackIr  && isBackIrSeen())  return true;
    if (stopOnForwardDanger) {
      bool sideDanger = (rightSideHits >= 1) || (leftSideHits >= 2);
      if (dist_center < frontStopCm || sideDanger || checkTargetReached() != PARK_NONE) {
        stopCar();
        return true;
      }
    }
    delay(2);
  }
  return false;
}

// Rear-IR Turnaround: collar is directly behind car -> turn 180 deg in deliberate steps
void performRearIrTurnaround() {
  Serial.println("[REAR-IR] Collar detected BEHIND car -> Turning 180 deg...");
  softStop(40);
  headingLocked = false;

  bool turnDirLeft = (lastIrSide <= 0);
  int halfCircleSteps = SWEEP_STEPS / 2; // 5 steps = ~180 deg

  for (int s = 0; s < halfCircleSteps + 2; s++) {
    if (turnDirLeft) turnLeft(SPEED_SEARCH_PIVOT);
    else turnRight(SPEED_SEARCH_PIVOT);
    delay(SWEEP_PIVOT_MS);
    softStop(90);

    refreshSensorTimers();
    if (!beaconConnected || checkTargetReached() != PARK_NONE) return;
    if (isFrontIrSeen()) {
      Serial.println("[REAR-IR] Front IR locked after turnaround -> Fast GO!");
      return;
    }
  }
  // After 180 turnaround, do a fresh 360 scan if front IR didn't lock
  headingLocked = false;
}

// FULL 360-DEGREE STEP-BY-STEP RADAR SCAN (10 x ~36 deg steps)
// Stops cleanly at every step, scores every direction using:
//   Front IR (both > single) + Synced US_Bcn cone + Clean Motor-Off Foil RSSI + Rear IR opposite
// Then rotates via shortest path directly to the winning heading and unlocks FAST GO!
void performFull360Scan() {
  softStop(60);
  Serial.println("\n[SCAN 360] Starting 10-step (~36 deg) full 360 scan...");

  float stepRssi[SWEEP_STEPS];
  float stepScore[SWEEP_STEPS];
  bool  stepSawL[SWEEP_STEPS];
  bool  stepSawR[SWEEP_STEPS];
  bool  stepSawB[SWEEP_STEPS];
  bool  stepSawUs[SWEEP_STEPS];

  for (int i = 0; i < SWEEP_STEPS; i++) {
    stepScore[i] = -999.0f;
    stepRssi[i]  = -100.0f;
    stepSawL[i]  = false;
    stepSawR[i]  = false;
    stepSawB[i]  = false;
    stepSawUs[i] = false;
  }

  for (int step = 0; step < SWEEP_STEPS; step++) {
    refreshSensorTimers();
    if (!beaconConnected) return;
    if (checkTargetReached() != PARK_NONE) {
      startupScanDone = true;
      return;
    }

    // Complete stop for SWEEP_SETTLE_MS: captures ~6-7 RF packets + IR + US_Bcn with zero EMI
    bool sL = false, sR = false, sB = false, sUs = false;
    float r = sampleHeadingClean(SWEEP_SETTLE_MS, sL, sR, sB, sUs);

    stepRssi[step]  = r;
    stepSawL[step]  = sL;
    stepSawR[step]  = sR;
    stepSawB[step]  = sB;
    stepSawUs[step] = sUs;

    float score = r;
    if (sL && sR)      score += 40.0f; // Direct dead-center Front IR lock!
    else if (sL || sR) score += 24.0f; // Single Front IR lock
    if (sUs)           score += 10.0f; // Forward taped-TX ultrasonic cone lock
    stepScore[step] = score;

    Serial.printf("  [STEP %d/%d] RSSI=%.1f | US=%s | IR(L/R/B)=%d/%d/%d | Score=%.1f\n",
                  step, SWEEP_STEPS - 1, r, sUs ? "OK" : "--",
                  sL ? 1 : 0, sR ? 1 : 0, sB ? 1 : 0, score);

    // Pivot ~36 deg to next heading (except after the final 10th step)
    if (step < SWEEP_STEPS - 1) {
      turnRight(SPEED_SEARCH_PIVOT);
      delay(SWEEP_PIVOT_MS);
      softStop(45);
    }
  }

  // If Rear IR triggered at step i, boost the 180-deg opposite step (i + 5) % 10!
  for (int i = 0; i < SWEEP_STEPS; i++) {
    if (stepSawB[i]) {
      int opposite = (i + (SWEEP_STEPS / 2)) % SWEEP_STEPS;
      stepScore[opposite] += 18.0f;
    }
  }

  // Pick winning heading across full 360 degrees
  int bestStep = 0;
  float bestScore = stepScore[0];
  float minRssi = stepRssi[0];
  for (int i = 0; i < SWEEP_STEPS; i++) {
    if (stepRssi[i] < minRssi) minRssi = stepRssi[i];
    if (stepScore[i] > bestScore) {
      bestScore = stepScore[i];
      bestStep  = i;
    }
  }

  // We are currently pointing at (SWEEP_STEPS - 1). Rotate via shortest path to bestStep!
  int backSteps = (SWEEP_STEPS - 1) - bestStep; // turning LEFT
  int fwdSteps  = bestStep + 1;                 // continuing RIGHT past 360

  bool goLeft = (backSteps <= fwdSteps);
  int stepsToMove = goLeft ? backSteps : fwdSteps;

  Serial.printf("[SCAN DONE] Winner: Step %d (RSSI=%.1f vs min=%.1f, IR=%d/%d, US=%s) -> Aligning %d steps %s\n",
                bestStep, stepRssi[bestStep], minRssi,
                stepSawL[bestStep] ? 1 : 0, stepSawR[bestStep] ? 1 : 0,
                stepSawUs[bestStep] ? "OK" : "--",
                stepsToMove, goLeft ? "LEFT" : "RIGHT");

  for (int s = 0; s < stepsToMove; s++) {
    if (goLeft) turnLeft(SPEED_SEARCH_PIVOT);
    else turnRight(SPEED_SEARCH_PIVOT);
    delay(SWEEP_PIVOT_MS);
    softStop(50);

    refreshSensorTimers();
    if (!beaconConnected || checkTargetReached() != PARK_NONE) return;
    // If both front IRs lock right on target while aligning, stop immediately and GO!
    if (isLeftIrSeen() && isRightIrSeen()) {
      Serial.println("[ALIGN] Dead-center Front IR locked early!");
      break;
    }
  }

  startupScanDone = true;
  headingLocked = true;
  goStartMs = millis();
  Serial.println("[SCAN->GO] Locked! Entering FAST GO mode!");
}

// =================== SETUP ===================
void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0); // Prevent motor-surge brownout resets
  Serial.begin(115200);
  delay(300);

  Serial.println("\n=======================================================");
  Serial.println(" SMART CAR - 360 STEP-SCAN -> FAST-GO + 3x IR + US     ");
  Serial.println("=======================================================");

  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);
  pinMode(IN3_PIN, OUTPUT);
  pinMode(IN4_PIN, OUTPUT);
  INIT_PWM();
  stopCar();

  pinMode(TRIG_LEFT, OUTPUT);   pinMode(ECHO_LEFT, INPUT);
  pinMode(TRIG_CENTER, OUTPUT); pinMode(ECHO_CENTER, INPUT);
  pinMode(TRIG_RIGHT, OUTPUT);  pinMode(ECHO_RIGHT, INPUT);

  pinMode(TRIG_BEACON_RX, OUTPUT);
  digitalWrite(TRIG_BEACON_RX, LOW);
  pinMode(ECHO_BEACON_RX, INPUT);
  attachInterrupt(digitalPinToInterrupt(ECHO_BEACON_RX), onBeaconEchoChange, CHANGE);

  // GPIO 34 & 35 are input-only; GPIO 21 uses internal INPUT_PULLUP (never floats!)
  // CHANGE interrupts measure actual TSOP active-LOW pulse width (250-6500us) -> zero motor EMI!
  pinMode(TSOP_LEFT_PIN, INPUT);
  pinMode(TSOP_RIGHT_PIN, INPUT);
  pinMode(TSOP_BACK_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(TSOP_LEFT_PIN), onLeftIrChange, CHANGE);
  attachInterrupt(digitalPinToInterrupt(TSOP_RIGHT_PIN), onRightIrChange, CHANGE);
  attachInterrupt(digitalPinToInterrupt(TSOP_BACK_PIN), onBackIrChange, CHANGE);

  pinMode(STATUS_LED, OUTPUT);
  digitalWrite(STATUS_LED, LOW);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  esp_wifi_set_promiscuous(false);
#else
  esp_wifi_set_promiscuous_rx_cb(&onPromiscuousRx);
#endif

  if (esp_now_init() != ESP_OK) {
    Serial.println("[ERROR] ESP-NOW Init Failed!");
    while (true) {
      digitalWrite(STATUS_LED, !digitalRead(STATUS_LED));
      delay(100);
    }
  }

  esp_now_register_recv_cb(onDataRecv);
  Serial.println("[READY] Listening on Channel 1 for STARX_V2...");

  for (int i = 0; i < 3; i++) {
    digitalWrite(STATUS_LED, HIGH); delay(80);
    digitalWrite(STATUS_LED, LOW);  delay(80);
  }
}

// =================== MAIN NAVIGATION LOOP ===================
void loop() {
  refreshSensorTimers();
  unsigned long now = millis();

  digitalWrite(STATUS_LED, beaconConnected ? HIGH : LOW);

  // 0. Failsafe: No beacon signal -> stay stopped and require a fresh 360 scan on reconnect
  if (!beaconConnected) {
    stopCar();
    isParkedAtTarget = false;
    parkReason = PARK_NONE;
    headingLocked = false;
    startupScanDone = false;
    if (now - lastLogMs > 600) {
      Serial.println("[WAIT] Beacon disconnected...");
      lastLogMs = now;
    }
    delay(30);
    return;
  }

  // Periodic telemetry
  if (now - lastLogMs > 300) {
    Serial.printf("[DATA] US_Bcn: %s (%.1f cm) | Obs(L/C/R): %.0f/%.0f/%.0f | IR(L/R/B): %d/%d/%d | RSSI: %.1f\n",
                  beaconUsValid ? "OK" : "--", dist_beacon_cm,
                  dist_left, dist_center, dist_right,
                  isLeftIrSeen() ? 1 : 0, isRightIrSeen() ? 1 : 0, isBackIrSeen() ? 1 : 0,
                  smoothed_rssi);
    lastLogMs = now;
  }

  // 1. Target Arrival Buffer Lock (50-60 cm)
  if (isParkedAtTarget) {
    if (shouldResumeFromPark()) {
      isParkedAtTarget = false;
      parkReason = PARK_NONE;
      headingLocked = false;
      Serial.println("[RESUME] Beacon moved away -> Scanning 360 to pursue!");
    } else {
      stopCar();
      delay(35);
      return;
    }
  }

  int reachedReason = checkTargetReached();
  if (reachedReason != PARK_NONE) {
    softStop(35);
    isParkedAtTarget = true;
    parkReason = reachedReason;
    headingLocked = false;
    Serial.printf("[PARKED] Reached buffer (US_Bcn: %.1f cm, C: %.0f cm, RSSI: %.1f dBm)\n",
                  dist_beacon_cm, dist_center, smoothed_rssi);
    delay(40);
    return;
  }

  // 2. Mandatory Startup 360-Deg Scan (NEVER drives blindly forward on power-up!)
  if (!startupScanDone) {
    stopCar();
    delay(400); // Let ESP-NOW & ultrasonic settle cleanly right after connection
    performFull360Scan();
    return;
  }

  bool nearTarget = (beaconUsValid && dist_beacon_cm < 100.0f) ||
                    (!beaconUsValid && dist_center < 100.0f) ||
                    (smoothed_rssi > -44.0f);
  float activeFrontStop = nearTarget ? OBS_FRONT_STOP_SLOW_CM : OBS_FRONT_STOP_FAST_CM;

  // 3. Fast Interleaved 3-Sensor Obstacle Avoidance
  if (handleObstacles(activeFrontStop)) {
    return;
  }

  // 4. FAST GO via Front Optical 38kHz IR (Smooth 4WD Skid-Steer Tracking)
  bool irL = isLeftIrSeen();
  bool irR = isRightIrSeen();

  if (irL || irR) {
    int fwdSpeed = nearTarget ? SPEED_APPROACH : SPEED_GO;
    int inSpeed  = nearTarget ? SPEED_APPROACH_IN : SPEED_CURVE_IN;

    if (irL && irR) {
      lastIrSide = 0;
      driveForward(fwdSpeed);
      smartDelay(65, false, false, true, activeFrontStop);
    } else if (irL) {
      lastIrSide = -1;
      driveDiff(inSpeed, fwdSpeed);
      smartDelay(75, false, false, true, activeFrontStop);
    } else {
      lastIrSide = 1;
      driveDiff(fwdSpeed, inSpeed);
      smartDelay(75, false, false, true, activeFrontStop);
    }
    // Keep refreshing GO timer while actively tracking IR; if IR drops, re-scan soon
    goStartMs = millis() - (GO_SPRINT_MS - 600);
    headingLocked = true;
    return;
  }

  // 5. Rear IR Detected (and Front IR not seen) -> Stop & Instant 180 Turnaround
  if (isBackIrSeen()) {
    performRearIrTurnaround();
    return;
  }

  // 6. Full 360 Step-by-Step Scan whenever heading is not locked
  if (!headingLocked) {
    performFull360Scan();
    return;
  }

  // 7. FAST GO along locked 360-scan heading for GO_SPRINT_MS (~2.4s), then STOP & re-scan 360
  if (millis() - goStartMs >= GO_SPRINT_MS) {
    Serial.println("[GO->SCAN] Sprint complete -> Stopping for fresh 360 scan...");
    softStop(50);
    headingLocked = false;
    return;
  }

  int goSpeed = nearTarget ? SPEED_APPROACH : SPEED_GO;
  driveForward(goSpeed);
  if (smartDelay(GO_SLICE_MS, true, true, true, activeFrontStop)) {
    // Exited early because Front IR locked, Rear IR triggered, obstacle appeared, or arrived!
    return;
  }
}
