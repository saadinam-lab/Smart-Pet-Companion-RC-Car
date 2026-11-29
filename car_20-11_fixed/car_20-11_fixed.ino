// ============================================================================
// SMART CAR TRACKER V4 (ESP32) - TRUE 3-SENSOR FUSION TRACKING
// ============================================================================
// Sensor Fusion Architecture (Fixes Left-Right Dancing & IR Over-Reliance):
//   1. Synced Ultrasonic (US_Bcn, forward ~35 deg cone) = PRIMARY DISTANCE &
//      FORWARD LOCK:
//      - Confirms target is physically in front (overrides noisy IR/RSSI).
//      - Distance-gradient tracking: while US_Bcn is getting closer, extends
//        FAST GO continuously (zero pointless 360 re-scans!).
//      - Outlier rejection filters out random room-bounce spikes.
//   2. Foil-Shielded ESP-NOW (RSSI) = LONG-RANGE ACQUISITION & HILL-CLIMBING:
//      - Guides the car at 2-10 m even when IR & US are out of range.
//      - Tracks moving RSSI trend while driving: rising RSSI extends FAST GO;
//        falling RSSI (-3.5 dBm) triggers immediate re-alignment.
//   3. 4-Tier Synchronized IR (L/R/B) = EMA-SMOOTHED STEERING ASSIST & REAR:
//      - Exponential Moving Average (filtL, filtR, filtB) + 1.8-pt deadband
//        eliminates random left-right dancing from single-packet IR jitter.
//      - Smooth proportional differential steering (inside wheel stays >= 85
//        PWM instead of stalling at 25) so the car always drives forward!
//      - When US_Bcn is locked & closing, IR steering authority is damped 50%
//        so the car drives straight into the beacon instead of wiggling.
//   4. Fast 3-Point Mini-Sweep (~1.6s) + Golden-Lock 360 Scan:
//      - Re-centers quickly with a +-45 deg Mini-Sweep before resorting to a
//        full 360 scan; 360 scan exits early on Golden Lock (US + centered IR).
//
// Hardware Pin Map (ESP32 DevKit V1) - UNCHANGED FROM YOUR WIRING:
//   - Left Motor (L298N)      : IN1=15, IN2=5, ENA=25 (1 kHz PWM)
//   - Right Motor (L298N)     : IN3=18, IN4=19, ENB=23 (1 kHz PWM)
//   - Obstacle US Left        : TRIG=27, ECHO=26
//   - Obstacle US Center      : TRIG=32, ECHO=33
//   - Obstacle US Right       : TRIG=12, ECHO=14
//   - Beacon RX US (Taped TX) : TRIG=4 (D4), ECHO=16 (RX2)
//   - IR Receivers (TSOP18238): LEFT=34, RIGHT=35, BACK=21 (INPUT_PULLUP)
//   - Status LED              : GPIO 2
// ============================================================================

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "esp_timer.h"
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"
#include <math.h>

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
#define TSOP_BACK_PIN   21   // Rear IR (internal INPUT_PULLUP)

#define STATUS_LED      2

// Sync pins with Upper-Deck Arduino UNO (Ball Thrower + Toy Servo + Survival Mode)
#define CAR_PARKED_PIN    22   // D22 -> [1k ohm] -> UNO D7 (HIGH = car parked in PLAY_HOLD)
#define SURVIVAL_CMD_PIN  17   // TX2 <- [1k/2k divider] <- UNO D12 (HIGH = toy at 90 deg -> RUN AWAY!)
#define PLAY_HOLD_TIMEOUT_MS 90000UL // Stay parked up to 90s during Fetch & Treat so car doesn't chase mid-fetch

// =================== MOTOR & PWM CONFIG ===================
// Boosted speeds to compensate for upper-deck ball-thrower weight!
#define PWM_FREQ           1000
#define PWM_RES            8

#define SPEED_GO           215  // Brisk open-floor speed with upper-deck payload
#define SPEED_CURVE_MIN    155  // Smooth forward arc while steering under load
#define SPEED_APPROACH     165  // Slowdown when < 145 cm from beacon or < 70 cm from obstacle
#define SPEED_APPROACH_MIN 120  // Smooth forward arc during approach
#define SPEED_CREEP        140  // Controlled final creep (< 85 cm) under payload weight
#define SPEED_CREEP_MIN    30   // Tight carving ONLY during final close-range homing (< 85 cm)
#define SPEED_SEARCH_PIVOT 215  // Extra torque to break 4WD skid-steer friction with upper deck
#define SPEED_OBS_PIVOT    215  // Crisp turn away from obstacles
#define SPEED_REVERSE      205  // Escape reverse speed under load

// Survival / Run-Away speeds & safety threshold (controlled speed + 54cm stop buffer!)
#define SPEED_FLEE             185
#define SPEED_FLEE_CURVE       135
#define SPEED_FLEE_SLOW        135
#define SPEED_FLEE_SLOW_CURVE  105
#define OBS_FLEE_STOP_CM       54.0f

#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  #define INIT_PWM() do { \
    ledcAttach(ENA_PIN, PWM_FREQ, PWM_RES); \
    ledcAttach(ENB_PIN, PWM_FREQ, PWM_RES); \
  } while (0)
  #define SET_SPEED_A(val) ledcWrite(ENA_PIN, (val))
  #define SET_SPEED_B(val) ledcWrite(ENB_PIN, (val))
#else
  #define INIT_PWM() do { \
    ledcSetup(0, PWM_FREQ, PWM_RES); \
    ledcAttachPin(ENA_PIN, 0); \
    ledcSetup(1, PWM_FREQ, PWM_RES); \
    ledcAttachPin(ENB_PIN, 1); \
  } while (0)
  #define SET_SPEED_A(val) ledcWrite(0, (val))
  #define SET_SPEED_B(val) ledcWrite(1, (val))
#endif

// =================== TRACKING & FUSION TUNING ===================
#define BEACON_US_OFFSET_US     2950   // Preserved from your field calibration

// Target stopping buffer (>= 1 foot / 30-55 cm) & hysteresis
#define TARGET_STOP_CM          55.0f
#define TARGET_RESUME_CM        75.0f
#define RSSI_STOP_DBM          -38.0f  // Point-blank fallback (~1 ft) when US_Bcn is unavailable
#define RSSI_BACKUP_DBM        -48.0f
#define RSSI_RESUME_DBM        -52.0f

// Speed-scaled obstacle safety thresholds (cm) - protects front ultrasonic sensor!
#define OBS_FRONT_STOP_FAST_CM  50.0f
#define OBS_FRONT_STOP_SLOW_CM  38.0f
#define OBS_FRONT_REV_CM        25.0f
#define OBS_RIGHT_AVOID_CM      28.0f
#define OBS_LEFT_AVOID_CM       26.0f

// Timeouts & IR gating
#define BEACON_TIMEOUT_MS       1500
#define IR_HOLD_MS              400    // Holds each tier ~3 full 128ms beacon sweeps
#define IR_WINDOW_MIN_US        200
#define IR_WINDOW_MAX_US        14000
#define IR_MIN_PULSE_US         250
#define IR_MAX_PULSE_US         3500
#define BEACON_US_HOLD_MS       750    // Slightly longer hold for smooth US gradient
#define BEACON_US_WAIT_US       18000  // ~300 cm max US wait so front obstacle polling is never starved
#define OBS_POLL_INTERVAL_MS    25     // Fast 40 Hz front obstacle polling while driving forward

// Smooth IR filter & hysteresis deadband (kills 5-ft left-right dancing!)
#define IR_FILTER_INTERVAL_MS   40
#define IR_EMA_ALPHA            0.18f  // Smooths tier edge-of-range flicker at 1.5-2 m
#define IR_STEER_ENTER          3.0f   // Must exceed 3.0 pts to start curving
#define IR_STEER_EXIT           1.5f   // Returns to dead straight once within 1.5 pts
#define IR_STEER_HOLD_MS        280    // Minimum hold before flipping Left <-> Right

// Scan & Cruise settings
#define SWEEP_STEPS             10     // 10 steps x ~36 deg = full 360 deg
#define SWEEP_PIVOT_MS          165    // ~36 deg pivot
#define MINI_SWEEP_PIVOT_MS     200    // ~45 deg pivot for fast 3-point mini-sweep
#define SWEEP_SETTLE_MS         260    // Motor-off pause per 360 step (2 full 4-tier IR sweeps)
#define ALIGN_SAMPLE_MS         180    // >1 full 128ms 4-tier IR sweep after pivot
#define GO_SPRINT_MS            6000   // Commits to forward driving before next scan check
#define GO_SLICE_MS             100    // Responsive check slice during GO

// =================== PACKET STRUCTURE ===================
// Matches collar_20-11_fixed.ino byte-for-byte
#define MSG_RF_IR_FAST   0
#define MSG_US_SYNC_PING 1
#define FLAG_TIERED_IR   0x80

typedef struct __attribute__((packed)) {
  char magic[8];      // "STARX_V2"
  uint8_t msgType;
  uint16_t seq;
  uint8_t flags;      // Bits 0..1 = IR power tier (0..3), Bit 7 = tiered protocol flag
} BeaconPacket;

#define PARK_NONE         0
#define PARK_BEACON_US    1
#define PARK_CLOSE_BACKUP 2

#define IR_IDX_LEFT   0
#define IR_IDX_RIGHT  1
#define IR_IDX_BACK   2
#define NUM_IR_TIERS  4

static const int IR_TIER_WEIGHT[NUM_IR_TIERS] = { 4, 3, 2, 1 };

// =================== DUAL-CORE / ISR LOCK ===================
portMUX_TYPE sensorMux = portMUX_INITIALIZER_UNLOCKED;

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

// Synchronized 4-tier TSOP18238 IR state
volatile int64_t irWindowStartUs = 0;
volatile uint8_t irWindowTier    = 3;
volatile bool    irTieredProto   = false;
volatile int64_t irFallUs[3]     = {0, 0, 0};
volatile int64_t lastIrTierUs[3][NUM_IR_TIERS] = {{0}};

// EMA-smoothed IR scores (eliminates bang-bang dancing!)
float filtL = 0.0f;
float filtR = 0.0f;
float filtB = 0.0f;
unsigned long lastIrFilterMs = 0;
int lastIrSide = 0; // -1 = Left, 0 = Center, +1 = Right
int activeSteerDir = 0; // Hysteresis steering state: -1=L, 0=Straight, +1=R
unsigned long lastSteerFlipMs = 0;
int consecutiveObsReverses = 0;

// Synced Beacon Ultrasonic Receiver state (D4 / RX2)
volatile bool usResultPending = false;
volatile bool obstacleReadInProgress = false;
volatile int64_t lastUsArmUs = 0;
volatile int64_t beaconEchoRiseUs = 0;
volatile int64_t beaconEchoFallUs = 0;
volatile bool beaconEchoDone = false;

float dist_beacon_cm = 999.0f;
float lastRawUsCm = 999.0f;
int usOutlierCount = 0;
unsigned long lastBeaconUsValidMs = 0;
bool beaconUsValid = false;

// Active Sensor-Fusion Gradient Trackers (US distance trend + Foil RSSI trend)
float usTrendRefCm = 999.0f;
float usTrendDeltaCm = 0.0f;
unsigned long lastUsTrendMs = 0;
int usDivergeCount = 0;

float rssiTrendRef = -80.0f;
float rssiTrendDelta = 0.0f;
unsigned long lastRssiTrendMs = 0;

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
bool inSurvivalMode = false;
unsigned long parkStartMs = 0;
unsigned long survivalEvadeCooldownUntilMs = 0;
int parkReason = PARK_NONE;
int parkConfirmCount = 0;
int resumeConfirmCount = 0;
bool startupScanDone = false;
bool headingLocked = false;
int consecutiveMiniSweeps = 0;
unsigned long goDeadlineMs = 0;
unsigned long lastScanDoneMs = 0;
unsigned long lastLogMs = 0;
const char *activeModeStr = "INIT";

// =================== HARDWARE ISRs ===================
static inline void IRAM_ATTR handleIrEdgeISR(int idx, int pin) {
  int64_t now = esp_timer_get_time();
  int level = digitalRead(pin);

  portENTER_CRITICAL_ISR(&sensorMux);
  if (level == LOW) {
    irFallUs[idx] = now;
  } else if (irFallUs[idx] > 0) {
    int64_t w = now - irFallUs[idx];
    irFallUs[idx] = 0;
    if (w >= IR_MIN_PULSE_US && w <= IR_MAX_PULSE_US) {
      int64_t winDt = now - irWindowStartUs;
      if (irTieredProto) {
        if (winDt >= IR_WINDOW_MIN_US && winDt <= IR_WINDOW_MAX_US) {
          uint8_t t = irWindowTier & 0x03;
          lastIrTierUs[idx][t] = now;
        }
      } else {
        lastIrTierUs[idx][3] = now;
      }
    }
  }
  portEXIT_CRITICAL_ISR(&sensorMux);
}

void IRAM_ATTR onLeftIrChange()  { handleIrEdgeISR(IR_IDX_LEFT,  TSOP_LEFT_PIN);  }
void IRAM_ATTR onRightIrChange() { handleIrEdgeISR(IR_IDX_RIGHT, TSOP_RIGHT_PIN); }
void IRAM_ATTR onBackIrChange()  { handleIrEdgeISR(IR_IDX_BACK,  TSOP_BACK_PIN);  }

void IRAM_ATTR onBeaconEchoChange() {
  int64_t nowUs = esp_timer_get_time();
  int level = digitalRead(ECHO_BEACON_RX);
  portENTER_CRITICAL_ISR(&sensorMux);
  if (level == HIGH) {
    beaconEchoRiseUs = nowUs;
  } else {
    if (beaconEchoRiseUs > 0 && !beaconEchoDone) {
      beaconEchoFallUs = nowUs;
      beaconEchoDone = true;
    }
  }
  portEXIT_CRITICAL_ISR(&sensorMux);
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

// Active L298N electromagnetic brake: stops forward momentum immediately before bumping!
void hardBrake(int brakeMs = 35) {
  digitalWrite(IN1_PIN, HIGH); digitalWrite(IN2_PIN, HIGH);
  digitalWrite(IN3_PIN, HIGH); digitalWrite(IN4_PIN, HIGH);
  SET_SPEED_A(255);
  SET_SPEED_B(255);
  delay(brakeMs);
  stopCar();
}

void driveForward(int spd) {
  digitalWrite(IN1_PIN, LOW);  digitalWrite(IN2_PIN, HIGH);
  digitalWrite(IN3_PIN, LOW);  digitalWrite(IN4_PIN, HIGH);
  SET_SPEED_A(spd);
  SET_SPEED_B(spd);
}

void driveDiff(int leftSpd, int rightSpd) {
  leftSpd  = constrain(leftSpd,  0, 255);
  rightSpd = constrain(rightSpd, 0, 255);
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

// =================== IR STRENGTH & SMOOTHING ===================
uint8_t getIrTierMask(int idx) {
  int64_t now = esp_timer_get_time();
  int64_t holdUs = (int64_t)IR_HOLD_MS * 1000LL;
  uint8_t mask = 0;

  portENTER_CRITICAL(&sensorMux);
  for (int t = 0; t < NUM_IR_TIERS; t++) {
    int64_t ts = lastIrTierUs[idx][t];
    if (ts > 0 && (now - ts) < holdUs) {
      mask |= (1 << t);
    }
  }
  portEXIT_CRITICAL(&sensorMux);
  return mask;
}

int getIrScore(int idx) {
  uint8_t mask = getIrTierMask(idx);
  int score = 0;
  for (int t = 0; t < NUM_IR_TIERS; t++) {
    if (mask & (1 << t)) score += IR_TIER_WEIGHT[t];
  }
  return score; // 0..10
}

void getAllIrScores(int &scoreL, int &scoreR, int &scoreB) {
  scoreL = getIrScore(IR_IDX_LEFT);
  scoreR = getIrScore(IR_IDX_RIGHT);
  scoreB = getIrScore(IR_IDX_BACK);
}

void updateFilteredIr() {
  unsigned long now = millis();
  if (now - lastIrFilterMs < IR_FILTER_INTERVAL_MS) return;
  lastIrFilterMs = now;

  int sL, sR, sB;
  getAllIrScores(sL, sR, sB);
  filtL = (IR_EMA_ALPHA * (float)sL) + ((1.0f - IR_EMA_ALPHA) * filtL);
  filtR = (IR_EMA_ALPHA * (float)sR) + ((1.0f - IR_EMA_ALPHA) * filtR);
  filtB = (IR_EMA_ALPHA * (float)sB) + ((1.0f - IR_EMA_ALPHA) * filtB);
}

void clearIrHistory() {
  portENTER_CRITICAL(&sensorMux);
  for (int i = 0; i < 3; i++) {
    irFallUs[i] = 0;
    for (int t = 0; t < NUM_IR_TIERS; t++) {
      lastIrTierUs[i][t] = 0;
    }
  }
  portEXIT_CRITICAL(&sensorMux);
  filtL = 0.0f;
  filtR = 0.0f;
  filtB = 0.0f;
}

bool isFrontIrDominant() {
  float maxFront = (filtL > filtR) ? filtL : filtR;
  if (maxFront < 1.2f) return false;
  if (maxFront > filtB + 0.5f) return true;
  return (maxFront >= filtB - 0.5f) && beaconUsValid;
}

// Never triggers Rear-IR turnaround while forward ultrasonic confirms beacon is in front
// or during cooldown, except fast close-range near-miss recovery when car slips past beacon!
bool isRearIrDominant() {
  if (beaconUsValid) return false;
  float maxFront = (filtL > filtR) ? filtL : filtR;
  unsigned long sinceScan = millis() - lastScanDoneMs;

  // Fast near-miss recovery when very close (stops passing by & running to opposite wall!)
  if (smoothed_rssi > -48.0f && sinceScan >= 1000 &&
      filtB >= 4.5f && filtB >= maxFront + 2.0f) {
    return true;
  }

  if (sinceScan < 4000) return false;
  if (filtB < 4.0f) return false;
  return (filtB >= maxFront + 3.5f);
}

// Reset US + RSSI gradient baselines whenever starting a new straight leg
void resetMotionTrends() {
  usTrendRefCm   = beaconUsValid ? dist_beacon_cm : 999.0f;
  usTrendDeltaCm = 0.0f;
  lastUsTrendMs  = millis();
  usDivergeCount = 0;

  rssiTrendRef    = smoothed_rssi;
  rssiTrendDelta  = 0.0f;
  lastRssiTrendMs = millis();
}

// =================== ULTRASONIC SENSORS ===================
float measureObstacleSafe(int trigPin, int echoPin, unsigned long timeoutUs) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, timeoutUs);
  if (duration <= 100 || duration > (long)timeoutUs) return 200.0f;

  float dist = (duration * 0.0343f) / 2.0f;
  if (dist < 2.0f || dist > 200.0f) return 200.0f;
  return dist;
}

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

void processSyncedBeaconUltrasonic() {
  bool pending, done;
  int64_t riseUs, fallUs, armUs;

  portENTER_CRITICAL(&sensorMux);
  pending = usResultPending;
  done    = beaconEchoDone;
  riseUs  = beaconEchoRiseUs;
  fallUs  = beaconEchoFallUs;
  armUs   = lastUsArmUs;
  portEXIT_CRITICAL(&sensorMux);

  if (!pending) return;

  int64_t nowUs = esp_timer_get_time();
  if (done) {
    portENTER_CRITICAL(&sensorMux);
    usResultPending = false;
    portEXIT_CRITICAL(&sensorMux);

    if (fallUs > riseUs) {
      int64_t pulseWidthUs = fallUs - riseUs;
      if (pulseWidthUs > 250) {
        int64_t tofUs = (fallUs - armUs) - BEACON_US_OFFSET_US;
        if (tofUs >= 60 && tofUs <= 16000) {
          float measuredCm = (float)tofUs * 0.0343f;
          // Reject single-sample room-reflection spikes (> 85 cm jump) unless confirmed twice
          if (beaconUsValid && fabsf(measuredCm - dist_beacon_cm) > 85.0f) {
            if (fabsf(measuredCm - lastRawUsCm) < 35.0f) {
              usOutlierCount++;
            } else {
              usOutlierCount = 1;
            }
            lastRawUsCm = measuredCm;
            if (usOutlierCount < 2) return;
          }
          usOutlierCount = 0;
          lastRawUsCm = measuredCm;

          if (beaconUsValid) {
            dist_beacon_cm = (0.45f * measuredCm) + (0.55f * dist_beacon_cm);
          } else {
            dist_beacon_cm = measuredCm;
          }
          lastBeaconUsValidMs = millis();
          beaconUsValid = true;
        }
      }
    }
  } else if (nowUs - armUs > BEACON_US_WAIT_US) {
    portENTER_CRITICAL(&sensorMux);
    usResultPending = false;
    portEXIT_CRITICAL(&sensorMux);
  }
}

void refreshSensorTimers() {
  unsigned long now = millis();
  unsigned long lastRxMs;
  bool pending;
  int64_t armUs;

  portENTER_CRITICAL(&sensorMux);
  lastRxMs = lastBeaconTimeMs;
  pending  = usResultPending;
  armUs    = lastUsArmUs;
  portEXIT_CRITICAL(&sensorMux);

  if (now - lastRxMs > BEACON_TIMEOUT_MS) {
    beaconConnected = false;
  }
  if (now - lastBeaconUsValidMs > BEACON_US_HOLD_MS) {
    beaconUsValid = false;
  }

  processSyncedBeaconUltrasonic();
  updateFilteredIr();

  int64_t sinceUsArm = esp_timer_get_time() - armUs;
  if (!pending && sinceUsArm > 22000 && (now - lastObstacleReadMs >= OBS_POLL_INTERVAL_MS)) {
    readObstacleSensors();
  }
}

// Measure clean motor-off RSSI + capture fresh 4-tier IR & US_Bcn at current angle
float sampleHeadingClean(int waitMs, int &peakL, int &peakR, int &peakB, bool &sawUs) {
  clearIrHistory();
  portENTER_CRITICAL(&sensorMux);
  rssiSampleSum = 0.0f;
  rssiSampleCount = 0;
  sampleModeActive = true;
  portEXIT_CRITICAL(&sensorMux);

  peakL = 0;
  peakR = 0;
  peakB = 0;
  sawUs = false;

  unsigned long start = millis();
  while (millis() - start < (unsigned long)waitMs) {
    refreshSensorTimers();
    int sL, sR, sB;
    getAllIrScores(sL, sR, sB);
    if (sL > peakL) peakL = sL;
    if (sR > peakR) peakR = sR;
    if (sB > peakB) peakB = sB;
    if (beaconUsValid) sawUs = true;
    delay(4);
  }

  float sum;
  int count;
  float fallback;
  portENTER_CRITICAL(&sensorMux);
  sampleModeActive = false;
  sum = rssiSampleSum;
  count = rssiSampleCount;
  fallback = smoothed_rssi;
  portEXIT_CRITICAL(&sensorMux);

  // Prime filtered IR with the clean sampled heading so loop() starts smoothly
  filtL = (float)peakL;
  filtR = (float)peakR;
  filtB = (float)peakB;

  if (count > 0) return sum / (float)count;
  return fallback;
}

float computeFusedHeadingScore(float rssi, int sL, int sR, int sB, bool sUs) {
  int frontPeak = (sL > sR) ? sL : sR;
  int frontMin  = (sL < sR) ? sL : sR;
  // Synced forward US cone gets highest trust (+22), balanced Front IR up to +38,
  // strong Rear IR penalizes -20, Foil RSSI provides continuous all-range baseline.
  return rssi
         + (sUs ? 22.0f : 0.0f)
         + ((float)frontPeak * 2.6f)
         + ((float)frontMin  * 1.2f)
         - ((float)sB        * 2.0f);
}

// =================== ESP-NOW RECEIVE CALLBACK ===================
void handleValidBeaconPacket(float rawRssi, const uint8_t *data, int len) {
  if (len != sizeof(BeaconPacket)) return;
  const BeaconPacket *p = (const BeaconPacket *)data;
  if (memcmp(p->magic, "STARX_V2", 8) != 0) return;

  int64_t nowUs = esp_timer_get_time();
  unsigned long nowMs = millis();
  bool shouldArmUs = false;

  portENTER_CRITICAL(&sensorMux);
  if (rawRssi < -10.0f && rawRssi > -105.0f) {
    current_rssi = rawRssi;
    smoothed_rssi = (0.25f * rawRssi) + (0.75f * smoothed_rssi);
    if (sampleModeActive) {
      rssiSampleSum += rawRssi;
      rssiSampleCount++;
    }
  }

  irWindowStartUs = nowUs;
  irTieredProto   = (p->flags & FLAG_TIERED_IR) != 0;
  irWindowTier    = p->flags & 0x03;

  if (p->msgType == MSG_US_SYNC_PING && !obstacleReadInProgress) {
    if (nowUs - lastUsArmUs > 40000) {
      beaconEchoDone = false;
      beaconEchoRiseUs = 0;
      beaconEchoFallUs = 0;
      lastUsArmUs = nowUs;
      usResultPending = true;
      shouldArmUs = true;
    }
  }

  lastBeaconTimeMs = nowMs;
  beaconConnected = true;
  portEXIT_CRITICAL(&sensorMux);

  if (shouldArmUs) {
    digitalWrite(TRIG_BEACON_RX, LOW);
    delayMicroseconds(2);
    digitalWrite(TRIG_BEACON_RX, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG_BEACON_RX, LOW);
  }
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
  bool frontDom = isFrontIrDominant();
  float maxFront = (filtL > filtR) ? filtL : filtR;

  // Primary: Synced Ultrasonic confirms physical distance to beacon (<= 55 cm)
  if (beaconUsValid) {
    if (dist_beacon_cm <= TARGET_STOP_CM) {
      parkConfirmCount++;
      if (parkConfirmCount >= 2) return PARK_BEACON_US;
      return PARK_NONE;
    }
    parkConfirmCount = 0;
    return PARK_NONE;
  }

  // Fallback when US_Bcn is unavailable: ONLY point-blank RSSI + strong direct Front IR
  // (Never uses dist_center alone so walls between the car and beacon cannot trigger PLAY_HOLD!)
  if (smoothed_rssi >= -36.0f && frontDom && maxFront >= 8.0f) {
    parkConfirmCount++;
    if (parkConfirmCount >= 2) return PARK_CLOSE_BACKUP;
    return PARK_NONE;
  }

  parkConfirmCount = 0;
  return PARK_NONE;
}

bool shouldResumeFromPark() {
  if (parkReason == PARK_CLOSE_BACKUP) {
    if (dist_center <= 36.0f && isFrontIrDominant() && smoothed_rssi >= RSSI_RESUME_DBM) {
      resumeConfirmCount = 0;
      return false;
    }
  }

  bool rawAway = false;
  if (beaconUsValid) {
    rawAway = (dist_beacon_cm > TARGET_RESUME_CM);
  } else {
    rawAway = (dist_center > TARGET_RESUME_CM) && (smoothed_rssi < RSSI_RESUME_DBM);
  }

  if (rawAway) resumeConfirmCount++;
  else resumeConfirmCount = 0;

  return resumeConfirmCount >= 5;
}

bool smartDelay(unsigned long durationMs, bool stopOnBackIr,
                bool stopOnForwardDanger, float frontStopCm);

bool handleObstacles(float frontStopCm) {
  if (dist_center < frontStopCm) {
    hardBrake(35);
    obstacleReadInProgress = true;
    dist_right = measureObstacleSafe(TRIG_RIGHT, ECHO_RIGHT, 6000);
    delay(3);
    dist_left  = measureObstacleSafe(TRIG_LEFT, ECHO_LEFT, 6000);
    obstacleReadInProgress = false;

    // Reverse at most ONCE per obstacle encounter so the car NEVER backs up forever!
    if (dist_center < OBS_FRONT_REV_CM && consecutiveObsReverses == 0) {
      Serial.printf("[OBS] Very close front (%.0f cm) -> Reverse once & turn\n", dist_center);
      driveBackward(SPEED_REVERSE);
      delay(200);
      softStop(35);
      consecutiveObsReverses = 1;
    } else {
      Serial.printf("[OBS] Front obstacle (%.0f cm) -> Stop & turn to open side\n", dist_center);
    }

    if (dist_right < 30.0f && dist_left >= 30.0f) turnLeft(SPEED_OBS_PIVOT);
    else if (dist_left < 30.0f && dist_right >= 30.0f) turnRight(SPEED_OBS_PIVOT);
    else if (dist_left >= dist_right) turnLeft(SPEED_OBS_PIVOT);
    else turnRight(SPEED_OBS_PIVOT);

    delay(280);
    softStop(35);

    // CRITICAL FIX: Always re-measure dist_center after turning so stale <20cm never repeats reverse!
    obstacleReadInProgress = true;
    dist_center = measureObstacleSafe(TRIG_CENTER, ECHO_CENTER, 6000);
    obstacleReadInProgress = false;
    lastObstacleReadMs = millis();

    // If path is now clear, roll forward WITH live obstacle guard (never blind delay!)
    if (dist_center >= frontStopCm) {
      consecutiveObsReverses = 0;
      driveForward(SPEED_APPROACH);
      smartDelay(260, false, true, frontStopCm);
      softStop(25);
      obstacleReadInProgress = true;
      dist_center = measureObstacleSafe(TRIG_CENTER, ECHO_CENTER, 6000);
      obstacleReadInProgress = false;
      lastObstacleReadMs = millis();
      headingLocked = true;
      goDeadlineMs = millis() + 2200;
      resetMotionTrends();
    }
    return true;
  }

  consecutiveObsReverses = 0;

  if (rightSideHits >= 1 && leftSideHits >= 1) {
    Serial.printf("[OBS] Corner/narrow (L:%.0f R:%.0f) -> Brake, reverse & turn open\n", dist_left, dist_right);
    hardBrake(35);
    driveBackward(SPEED_REVERSE);
    delay(220);
    softStop(30);
    if (dist_left >= dist_right) turnLeft(SPEED_OBS_PIVOT);
    else turnRight(SPEED_OBS_PIVOT);
    delay(320);
    softStop(35);
    rightSideHits = 0;
    leftSideHits = 0;
    resetMotionTrends();
    return true;
  }

  if (rightSideHits >= 1 && leftSideHits == 0) {
    Serial.printf("[OBS] Right obstacle (%.0f cm) -> Steer Left\n", dist_right);
    hardBrake(25);
    turnLeft(SPEED_OBS_PIVOT);
    delay(160);
    softStop(25);
    rightSideHits = 0;
    resetMotionTrends();
    return true;
  }

  if (leftSideHits >= 1 && rightSideHits == 0) {
    Serial.printf("[OBS] Left obstacle (%.0f cm) -> Steer Right\n", dist_left);
    hardBrake(25);
    turnRight(SPEED_OBS_PIVOT);
    delay(160);
    softStop(25);
    leftSideHits = 0;
    resetMotionTrends();
    return true;
  }

  return false;
}

bool smartDelay(unsigned long durationMs, bool stopOnBackIr,
                bool stopOnForwardDanger, float frontStopCm) {
  unsigned long start = millis();
  while (millis() - start < durationMs) {
    refreshSensorTimers();
    if (!beaconConnected) {
      stopCar();
      return true;
    }
    if (stopOnBackIr && isRearIrDominant()) return true;
    if (stopOnForwardDanger) {
      bool sideDanger = (rightSideHits >= 1) || (leftSideHits >= 1);
      bool targetHit = !inSurvivalMode && (checkTargetReached() != PARK_NONE);
      if (dist_center < frontStopCm || sideDanger || targetHit) {
        hardBrake(30);
        return true;
      }
    }
    delay(2);
  }
  return false;
}

// Rear-IR Turnaround: beacon is BEHIND car -> turn 180 deg with fresh fused sampling
void performRearIrTurnaround() {
  Serial.println("[REAR-IR] Strong Rear IR beats Front -> Turning 180 deg...");
  softStop(40);
  headingLocked = false;

  bool turnDirLeft = (lastIrSide <= 0);
  int halfCircleSteps = SWEEP_STEPS / 2;

  for (int s = 0; s < halfCircleSteps; s++) {
    if (turnDirLeft) turnLeft(SPEED_SEARCH_PIVOT);
    else turnRight(SPEED_SEARCH_PIVOT);
    delay(SWEEP_PIVOT_MS);
    softStop(45);

    int sL = 0, sR = 0, sB = 0;
    bool sUs = false;
    sampleHeadingClean(ALIGN_SAMPLE_MS, sL, sR, sB, sUs);

    if (!beaconConnected || checkTargetReached() != PARK_NONE) return;

    int maxFront = (sL > sR) ? sL : sR;
    if (sUs || (maxFront >= 4 && maxFront > sB)) {
      Serial.printf("[REAR-IR] Front locked after step %d (US=%s, L/R/B=%d/%d/%d) -> GO!\n",
                    s + 1, sUs ? "OK" : "--", sL, sR, sB);
      lastScanDoneMs = millis();
      headingLocked = true;
      consecutiveMiniSweeps = 0;
      goDeadlineMs = millis() + GO_SPRINT_MS;
      resetMotionTrends();
      return;
    }
  }
  // Completed ~180 deg turn: commit to driving forward instead of chaining another spin!
  lastScanDoneMs = millis();
  headingLocked = true;
  consecutiveMiniSweeps = 0;
  goDeadlineMs = millis() + GO_SPRINT_MS;
  resetMotionTrends();
}

// FAST 3-POINT MINI-SWEEP (+-45 deg, ~1.6s) to re-center without a 7-second 360 spin!
// Returns true if a clear forward heading was locked; false -> escalate to Full 360 Scan.
bool performMiniSweep() {
  softStop(40);
  Serial.println("\n[MINI-SWEEP] Checking Center / Left(-45) / Right(+45)...");

  int sL, sR, sB;
  bool sUs;

  // 1. Sample CENTER
  float rC = sampleHeadingClean(200, sL, sR, sB, sUs);
  float scC = computeFusedHeadingScore(rC, sL, sR, sB, sUs);
  bool  usC = sUs;
  int   irC = (sL > sR) ? sL : sR;
  Serial.printf("  [CENTER] RSSI=%.1f | US=%s | IR=%d/%d/%d | Score=%.1f\n",
                rC, sUs ? "OK" : "--", sL, sR, sB, scC);

  if (!beaconConnected || checkTargetReached() != PARK_NONE) return true;

  // Golden Lock right at Center -> go immediately!
  if (usC && sL >= 4 && sR >= 4 && sL > sB && sR > sB) {
    Serial.println("[MINI-SWEEP] Center Golden Lock -> GO!");
    headingLocked = true;
    goDeadlineMs = millis() + GO_SPRINT_MS;
    lastScanDoneMs = millis();
    resetMotionTrends();
    return true;
  }

  // 2. Pivot LEFT ~45 deg & sample
  turnLeft(SPEED_SEARCH_PIVOT);
  delay(MINI_SWEEP_PIVOT_MS);
  softStop(45);
  float rL = sampleHeadingClean(220, sL, sR, sB, sUs);
  float scL = computeFusedHeadingScore(rL, sL, sR, sB, sUs);
  bool  usL = sUs;
  int   irL = (sL > sR) ? sL : sR;
  Serial.printf("  [LEFT  ] RSSI=%.1f | US=%s | IR=%d/%d/%d | Score=%.1f\n",
                rL, sUs ? "OK" : "--", sL, sR, sB, scL);

  if (!beaconConnected || checkTargetReached() != PARK_NONE) return true;

  // 3. Pivot RIGHT ~90 deg (to +45 deg from original) & sample
  turnRight(SPEED_SEARCH_PIVOT);
  delay(MINI_SWEEP_PIVOT_MS * 2);
  softStop(45);
  float rR = sampleHeadingClean(220, sL, sR, sB, sUs);
  float scR = computeFusedHeadingScore(rR, sL, sR, sB, sUs);
  bool  usR = sUs;
  int   irR = (sL > sR) ? sL : sR;
  Serial.printf("  [RIGHT ] RSSI=%.1f | US=%s | IR=%d/%d/%d | Score=%.1f\n",
                rR, sUs ? "OK" : "--", sL, sR, sB, scR);

  if (!beaconConnected || checkTargetReached() != PARK_NONE) return true;

  // Pick best of Left / Center / Right
  int best = 0; // -1 = L, 0 = C, +1 = R
  float bestSc = scC;
  if (scL > bestSc) { bestSc = scL; best = -1; }
  if (scR > bestSc) { bestSc = scR; best =  1; }

  float minRssi = fminf(rC, fminf(rL, rR));
  float maxRssi = fmaxf(rC, fmaxf(rL, rR));
  bool hasStrongSignal = usC || usL || usR || (irC >= 4) || (irL >= 4) || (irR >= 4) || ((maxRssi - minRssi) >= 2.2f);

  if (!hasStrongSignal) {
    Serial.println("[MINI-SWEEP] No clear forward peak -> Escalating to Full 360 Scan!");
    return false;
  }

  // Currently pointing at RIGHT (+45 deg). Align to winner:
  if (best == 0) {
    turnLeft(SPEED_SEARCH_PIVOT);
    delay(MINI_SWEEP_PIVOT_MS);
    softStop(45);
  } else if (best == -1) {
    turnLeft(SPEED_SEARCH_PIVOT);
    delay(MINI_SWEEP_PIVOT_MS * 2);
    softStop(45);
  }

  Serial.printf("[MINI-SWEEP] Winner: %s (Score=%.1f) -> FAST GO!\n",
                (best == -1) ? "LEFT" : ((best == 1) ? "RIGHT" : "CENTER"), bestSc);
  lastScanDoneMs = millis();
  headingLocked = true;
  goDeadlineMs = millis() + GO_SPRINT_MS;
  resetMotionTrends();
  return true;
}

// FULL 360-DEGREE FUSED RADAR SCAN (with Golden-Lock Early Exit!)
void performFull360Scan() {
  softStop(60);
  Serial.println("\n[SCAN 360] Starting 10-step fused 360 scan (US + Foil RSSI + 4-Tier IR)...");

  float stepRssi[SWEEP_STEPS];
  float stepScore[SWEEP_STEPS];
  int   stepScoreL[SWEEP_STEPS];
  int   stepScoreR[SWEEP_STEPS];
  int   stepScoreB[SWEEP_STEPS];
  bool  stepSawUs[SWEEP_STEPS];

  for (int i = 0; i < SWEEP_STEPS; i++) {
    stepScore[i]  = -999.0f;
    stepRssi[i]   = -100.0f;
    stepScoreL[i] = 0;
    stepScoreR[i] = 0;
    stepScoreB[i] = 0;
    stepSawUs[i]  = false;
  }

  for (int step = 0; step < SWEEP_STEPS; step++) {
    refreshSensorTimers();
    if (!beaconConnected) return;
    if (checkTargetReached() != PARK_NONE) {
      startupScanDone = true;
      return;
    }

    int sL = 0, sR = 0, sB = 0;
    bool sUs = false;
    float r = sampleHeadingClean(SWEEP_SETTLE_MS, sL, sR, sB, sUs);

    stepRssi[step]   = r;
    stepScoreL[step] = sL;
    stepScoreR[step] = sR;
    stepScoreB[step] = sB;
    stepSawUs[step]  = sUs;

    float score = computeFusedHeadingScore(r, sL, sR, sB, sUs);
    stepScore[step] = score;

    Serial.printf("  [STEP %d/%d] RSSI=%.1f | US=%s | IR(L/R/B)=%2d/%2d/%2d | Score=%.1f\n",
                  step, SWEEP_STEPS - 1, r, sUs ? "OK" : "--", sL, sR, sB, score);

    // GOLDEN LOCK EARLY EXIT: Forward US cone + centered strong Front IR -> zero slip!
    if (sUs && sL >= 5 && sR >= 5 && sL > sB && sR > sB) {
      Serial.printf("[SCAN 360] GOLDEN LOCK at Step %d (US=OK, IR=%d/%d/%d) -> Immediate GO!\n",
                    step, sL, sR, sB);
      lastScanDoneMs = millis();
      startupScanDone = true;
      headingLocked = true;
      consecutiveMiniSweeps = 0;
      goDeadlineMs = millis() + GO_SPRINT_MS;
      resetMotionTrends();
      return;
    }

    if (step < SWEEP_STEPS - 1) {
      turnRight(SPEED_SEARCH_PIVOT);
      delay(SWEEP_PIVOT_MS);
      softStop(45);
    }
  }

  // Boost 180-deg opposite heading whenever Rear IR was strong
  for (int i = 0; i < SWEEP_STEPS; i++) {
    if (stepScoreB[i] >= 3) {
      int opposite = (i + (SWEEP_STEPS / 2)) % SWEEP_STEPS;
      stepScore[opposite] += (float)stepScoreB[i] * 2.0f;
    }
  }

  int bestStep = 0;
  float bestScore = stepScore[0];
  float minRssi = stepRssi[0];
  float maxRssi = stepRssi[0];
  bool anyUs = false;
  int maxFrontIr = 0;
  for (int i = 0; i < SWEEP_STEPS; i++) {
    if (stepRssi[i] < minRssi) minRssi = stepRssi[i];
    if (stepRssi[i] > maxRssi) maxRssi = stepRssi[i];
    if (stepSawUs[i]) anyUs = true;
    int fPeak = (stepScoreL[i] > stepScoreR[i]) ? stepScoreL[i] : stepScoreR[i];
    if (fPeak > maxFrontIr) maxFrontIr = fPeak;
    if (stepScore[i] > bestScore) {
      bestScore = stepScore[i];
      bestStep  = i;
    }
  }

  // If RSSI spread is flat (< 3.0 dBm) with no US or Front IR peak, don't chase random noise:
  // skip turning and drive forward cleanly out of the indoor multipath dead-spot!
  int stepsToMove = 0;
  bool goLeft = true;
  if (!anyUs && maxFrontIr < 3 && (maxRssi - minRssi) < 3.0f) {
    Serial.printf("[SCAN DONE] Flat RF spread (%.1f dBm) & no IR/US peak -> Driving forward to clear dead-spot!\n",
                  maxRssi - minRssi);
  } else {
    int backSteps = (SWEEP_STEPS - 1) - bestStep;
    int fwdSteps  = bestStep + 1;
    goLeft = (backSteps <= fwdSteps);
    stepsToMove = goLeft ? backSteps : fwdSteps;

    Serial.printf("[SCAN DONE] Winner: Step %d (RSSI=%.1f vs min=%.1f, IR=%d/%d/%d, US=%s, Score=%.1f) -> %d steps %s\n",
                  bestStep, stepRssi[bestStep], minRssi,
                  stepScoreL[bestStep], stepScoreR[bestStep], stepScoreB[bestStep],
                  stepSawUs[bestStep] ? "OK" : "--", bestScore,
                  stepsToMove, goLeft ? "LEFT" : "RIGHT");
  }

  for (int s = 0; s < stepsToMove; s++) {
    if (goLeft) turnLeft(SPEED_SEARCH_PIVOT);
    else turnRight(SPEED_SEARCH_PIVOT);
    delay(SWEEP_PIVOT_MS);
    softStop(45);

    int sL = 0, sR = 0, sB = 0;
    bool sUs = false;
    sampleHeadingClean(ALIGN_SAMPLE_MS, sL, sR, sB, sUs);

    if (!beaconConnected || checkTargetReached() != PARK_NONE) return;

    int frontMin = (sL < sR) ? sL : sR;
    if ((sUs && frontMin >= 3) || (frontMin >= 5 && frontMin >= sB + 2)) {
      Serial.printf("[ALIGN] Locked early (US=%s, L/R/B=%d/%d/%d)!\n", sUs ? "OK" : "--", sL, sR, sB);
      break;
    }
  }

  lastScanDoneMs = millis();
  startupScanDone = true;
  headingLocked = true;
  consecutiveMiniSweeps = 0;
  goDeadlineMs = millis() + GO_SPRINT_MS;
  resetMotionTrends();
  Serial.println("[SCAN->GO] Locked! Entering Fused FAST GO mode!");
}

// Smooth proportional forward drive with 3-stage speed ramp (0=GO, 1=APPROACH, 2=CREEP)
void executeFusedForwardDrive(int speedTier, float activeFrontStop) {
  int baseSpd  = (speedTier == 2) ? SPEED_CREEP     : ((speedTier == 1) ? SPEED_APPROACH     : SPEED_GO);
  int minInSpd = (speedTier == 2) ? SPEED_CREEP_MIN : ((speedTier == 1) ? SPEED_APPROACH_MIN : SPEED_CURVE_MIN);

  bool frontIrOk = isFrontIrDominant();
  float irErr = filtR - filtL; // + = beacon is Right, - = beacon is Left

  // Mode tagging for telemetry
  if (beaconUsValid && frontIrOk) activeModeStr = "US+IR";
  else if (beaconUsValid)         activeModeStr = "US-LOCK";
  else if (frontIrOk)             activeModeStr = "IR-SMOOTH";
  else                            activeModeStr = "RF-HILL";

  // Full steering authority in final close homing (speedTier == 2) so car snaps straight to beacon
  float steerScale = (speedTier < 2 && beaconUsValid && usTrendDeltaCm <= 2.0f) ? 0.50f : 1.0f;
  float enterThresh = (speedTier == 2) ? 2.0f : IR_STEER_ENTER;
  float exitThresh  = (speedTier == 2) ? 1.0f : IR_STEER_EXIT;

  // Hysteresis + hold timer eliminates rapid left-right-left oscillation at 5 ft!
  unsigned long now = millis();
  if (!frontIrOk) {
    activeSteerDir = 0;
  } else {
    float absErr = fabsf(irErr);
    if (activeSteerDir == 0) {
      if (absErr >= enterThresh) {
        activeSteerDir = (irErr < 0.0f) ? -1 : 1;
        lastSteerFlipMs = now;
      }
    } else {
      if (absErr <= exitThresh) {
        activeSteerDir = 0;
      } else if (((activeSteerDir == -1 && irErr > enterThresh) ||
                  (activeSteerDir ==  1 && irErr < -enterThresh)) &&
                 (now - lastSteerFlipMs >= IR_STEER_HOLD_MS)) {
        activeSteerDir = (irErr < 0.0f) ? -1 : 1;
        lastSteerFlipMs = now;
      }
    }
  }

  // Close-range off-angle snap: micro-pivot nose onto beacon instead of driving past it!
  if (speedTier == 2 && activeSteerDir != 0 && fabsf(irErr) >= 4.0f) {
    if (activeSteerDir < 0) {
      lastIrSide = -1;
      turnLeft(SPEED_SEARCH_PIVOT);
    } else {
      lastIrSide = 1;
      turnRight(SPEED_SEARCH_PIVOT);
    }
    delay(85);
    softStop(25);
    return;
  }

  if (activeSteerDir != 0) {
    float mag = (fabsf(irErr) - exitThresh) / 6.0f;
    if (mag > 1.0f) mag = 1.0f;
    if (mag < 0.0f) mag = 0.0f;
    mag *= steerScale;

    int insideSpd = baseSpd - (int)(mag * (float)(baseSpd - minInSpd));
    if (activeSteerDir < 0) {
      lastIrSide = -1;
      driveDiff(insideSpd, baseSpd);
    } else {
      lastIrSide = 1;
      driveDiff(baseSpd, insideSpd);
    }
  } else {
    // Inside hysteresis deadband (or US-only / RF-hill cruise) -> DEAD STRAIGHT!
    lastIrSide = 0;
    driveForward(baseSpd);
  }

  smartDelay(GO_SLICE_MS, true, true, activeFrontStop);
}

// Evaluate active US distance trend & Foil RSSI hill-climbing while driving
void evaluateMotionTrends() {
  unsigned long now = millis();

  // 1. Synced Ultrasonic Distance Gradient (every 700 ms)
  if (beaconUsValid && (now - lastUsTrendMs >= 700)) {
    if (usTrendRefCm < 900.0f) {
      usTrendDeltaCm = dist_beacon_cm - usTrendRefCm; // negative = getting closer!
      // Ignore huge reflection spikes (> 40 cm jump in 0.7s) instead of aborting!
      if (fabsf(usTrendDeltaCm) > 40.0f) {
        usTrendRefCm = dist_beacon_cm;
        lastUsTrendMs = now;
        usDivergeCount = 0;
      } else if (usTrendDeltaCm <= -3.0f) {
        // Actively closing in on beacon via ultrasonic -> extend GO continuously!
        goDeadlineMs = now + 2500;
        usDivergeCount = 0;
      } else if (usTrendDeltaCm >= 30.0f) {
        usDivergeCount++;
        if (usDivergeCount >= 3) {
          Serial.printf("[US-TREND] Sustained distance increase (+%.1f cm) -> Re-scanning!\n", usTrendDeltaCm);
          headingLocked = false;
          usDivergeCount = 0;
        }
      } else {
        usDivergeCount = 0;
      }
    }
    usTrendRefCm = dist_beacon_cm;
    lastUsTrendMs = now;
  }

  // 2. Foil-Shielded RSSI Hill-Climbing (every 2500 ms so motor-start EMI dips don't abort driving)
  if (now - lastRssiTrendMs >= 2500) {
    rssiTrendDelta = smoothed_rssi - rssiTrendRef; // positive = getting closer!
    if (rssiTrendDelta >= 0.8f) {
      // Signal getting stronger -> keep cruising straight without wasting time scanning!
      goDeadlineMs = now + 3000;
    } else if (!beaconUsValid && !isFrontIrDominant() && rssiTrendDelta <= -5.5f) {
      // Sustained RSSI drop -> stop and re-scan!
      Serial.printf("[RF-HILL] Sustained RSSI drop (%.1f dBm) -> Re-scanning!\n", rssiTrendDelta);
      softStop(40);
      headingLocked = false;
    }
    rssiTrendRef = smoothed_rssi;
    lastRssiTrendMs = now;
  }
}

// =================== SETUP ===================
void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
  Serial.begin(115200);
  delay(300);

  Serial.println("\n=============================================================");
  Serial.println(" SMART CAR V4 - TRUE 3-SENSOR FUSION (US + FOIL RF + IR)     ");
  Serial.println("=============================================================");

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

  pinMode(TSOP_LEFT_PIN, INPUT);
  pinMode(TSOP_RIGHT_PIN, INPUT);
  pinMode(TSOP_BACK_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(TSOP_LEFT_PIN),  onLeftIrChange,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(TSOP_RIGHT_PIN), onRightIrChange, CHANGE);
  attachInterrupt(digitalPinToInterrupt(TSOP_BACK_PIN),  onBackIrChange,  CHANGE);

  pinMode(STATUS_LED, OUTPUT);
  digitalWrite(STATUS_LED, LOW);

  pinMode(CAR_PARKED_PIN, OUTPUT);
  digitalWrite(CAR_PARKED_PIN, LOW);
  pinMode(SURVIVAL_CMD_PIN, INPUT_PULLDOWN); // Safe LOW when UNO D12 is LOW or unwired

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

// SURVIVAL / RUNAWAY MODE: Pivots away from beacon and flees while dodging obstacles!
void runSurvivalStep(unsigned long now) {
  digitalWrite(CAR_PARKED_PIN, LOW);
  activeModeStr = "SURVIVAL";

  if (!inSurvivalMode) {
    inSurvivalMode = true;
    isParkedAtTarget = false;
    parkConfirmCount = 0;
    headingLocked = false;
    Serial.println("\n[SURVIVAL] UNO Toy UP (TX2=HIGH) -> Pivoting 180 deg & RUNNING AWAY!");
    hardBrake(40);

    // Pivot ~180 deg away from the person/beacon
    bool turnRightAway = (filtL >= filtR);
    for (int s = 0; s < 5; s++) {
      if (turnRightAway) turnRight(SPEED_SEARCH_PIVOT);
      else turnLeft(SPEED_SEARCH_PIVOT);
      delay(SWEEP_PIVOT_MS);
      softStop(30);
      refreshSensorTimers();
      if (digitalRead(SURVIVAL_CMD_PIN) == LOW) return;
    }

    // Clear stale 1-ft arrival readings so the car IMMEDIATELY sprints instead of re-spinning!
    clearIrHistory();
    beaconUsValid = false;
    dist_beacon_cm = 999.0f;
    obstacleReadInProgress = true;
    dist_center = measureObstacleSafe(TRIG_CENTER, ECHO_CENTER, 6000);
    obstacleReadInProgress = false;
    lastObstacleReadMs = millis();
    survivalEvadeCooldownUntilMs = millis() + 2400;
    return;
  }

  // 1. Top priority: dodge walls & furniture with full 54 cm buffer (never drops to 38 cm!)
  if (handleObstacles(OBS_FLEE_STOP_CM)) {
    return;
  }

  // 2. After initial sprint cooldown, evade if person steps directly in front of the fleeing car
  float maxFrontIr = (filtL > filtR) ? filtL : filtR;
  if ((long)(now - survivalEvadeCooldownUntilMs) >= 0 &&
      ((beaconUsValid && dist_beacon_cm < 95.0f) ||
       (isFrontIrDominant() && maxFrontIr >= 6.5f && filtB < 3.0f))) {
    Serial.println("[SURVIVAL] Beacon ahead -> Evading 140 deg away!");
    hardBrake(35);
    bool turnRightAway = (filtL >= filtR);
    for (int s = 0; s < 4; s++) {
      if (turnRightAway) turnRight(SPEED_OBS_PIVOT);
      else turnLeft(SPEED_OBS_PIVOT);
      delay(SWEEP_PIVOT_MS);
      softStop(25);
      refreshSensorTimers();
      if (digitalRead(SURVIVAL_CMD_PIN) == LOW) return;
    }
    clearIrHistory();
    beaconUsValid = false;
    dist_beacon_cm = 999.0f;
    survivalEvadeCooldownUntilMs = millis() + 2200;
    return;
  }

  // 3. Flee forward at controlled speed (pre-slowing < 85 cm center / < 45 cm sides)
  bool obsAhead = (dist_center < 85.0f) || (dist_left < 45.0f) || (dist_right < 45.0f);
  int fleeSpd = obsAhead ? SPEED_FLEE_SLOW : SPEED_FLEE;
  int fleeCurveIn = obsAhead ? SPEED_FLEE_SLOW_CURVE : SPEED_FLEE_CURVE;

  if ((long)(now - survivalEvadeCooldownUntilMs) >= 0 &&
      filtL >= 3.5f && filtL > filtR + 2.0f) {
    driveDiff(fleeSpd, fleeCurveIn); // Curve RIGHT (away from Left IR)
  } else if ((long)(now - survivalEvadeCooldownUntilMs) >= 0 &&
             filtR >= 3.5f && filtR > filtL + 2.0f) {
    driveDiff(fleeCurveIn, fleeSpd); // Curve LEFT (away from Right IR)
  } else {
    driveForward(fleeSpd);           // Sprint straight away!
  }

  // Responsive 80 ms check during flee (hard-brakes immediately on obstacle or end of Survival)
  unsigned long start = millis();
  while (millis() - start < 80) {
    refreshSensorTimers();
    if (digitalRead(SURVIVAL_CMD_PIN) == LOW) {
      hardBrake(40);
      return;
    }
    bool sideDanger = (rightSideHits >= 1) || (leftSideHits >= 1);
    if (dist_center < OBS_FLEE_STOP_CM || sideDanger) {
      hardBrake(40);
      return;
    }
    delay(2);
  }
}

// =================== MAIN NAVIGATION LOOP ===================
void loop() {
  refreshSensorTimers();
  unsigned long now = millis();

  // Check if UNO commanded SURVIVAL / RUNAWAY MODE (Toy Servo at 90 deg -> TX2 == HIGH)
  bool survivalCmd = (digitalRead(SURVIVAL_CMD_PIN) == HIGH);
  if (survivalCmd) {
    digitalWrite(STATUS_LED, ((now / 150) % 2) ? HIGH : LOW); // Fast blink in Survival Mode
    if (now - lastLogMs > 400) {
      Serial.printf("[SURVIVAL] US:%s(%.0fcm) | IR(L/R/B):%.1f/%.1f/%.1f | Obs:%.0f/%.0f/%.0f\n",
                    beaconUsValid ? "OK" : "--", dist_beacon_cm,
                    filtL, filtR, filtB, dist_left, dist_center, dist_right);
      lastLogMs = now;
    }
    runSurvivalStep(now);
    return;
  } else if (inSurvivalMode) {
    // UNO lowered toy back to 0 deg & cleared D12 -> stop cleanly & reset for next Track cycle!
    hardBrake(45);
    inSurvivalMode = false;
    isParkedAtTarget = false;
    parkReason = PARK_NONE;
    parkConfirmCount = 0;
    headingLocked = false;
    startupScanDone = false;
    Serial.println("[SURVIVAL] Ended (TX2=LOW) -> Resetting to TRACK MODE!");
    delay(300);
    return;
  }

  digitalWrite(STATUS_LED, beaconConnected ? HIGH : LOW);

  // 0. Failsafe: No beacon signal
  if (!beaconConnected) {
    stopCar();
    digitalWrite(CAR_PARKED_PIN, LOW);
    isParkedAtTarget = false;
    parkReason = PARK_NONE;
    parkConfirmCount = 0;
    resumeConfirmCount = 0;
    headingLocked = false;
    startupScanDone = false;
    activeModeStr = "WAIT";
    if (now - lastLogMs > 600) {
      Serial.println("[WAIT] Beacon disconnected...");
      lastLogMs = now;
    }
    delay(30);
    return;
  }

  // Periodic fused telemetry
  if (now - lastLogMs > 350) {
    Serial.printf("[FUSE] %s | US:%s(%.0fcm,d:%+.0f) | IR(L/R/B):%.1f/%.1f/%.1f | RSSI:%.1f(d:%+.1f) | Obs:%.0f/%.0f/%.0f\n",
                  activeModeStr,
                  beaconUsValid ? "OK" : "--", dist_beacon_cm, usTrendDeltaCm,
                  filtL, filtR, filtB,
                  smoothed_rssi, rssiTrendDelta,
                  dist_left, dist_center, dist_right);
    lastLogMs = now;
  }

  // 1. Target Arrival Lock (PLAY_HOLD) -> Stays parked while UNO runs 6-ball Fetch & Treat!
  if (isParkedAtTarget) {
    activeModeStr = "PLAY_HOLD";
    digitalWrite(CAR_PARKED_PIN, HIGH); // Keep UNO D7 HIGH during entire Fetch & Treat session

    // Stay locked in place during fetch so car doesn't chase the person while they grab the ball!
    // Only unlock if PLAY_HOLD_TIMEOUT_MS (90s) expires AND person has left.
    if ((now - parkStartMs >= PLAY_HOLD_TIMEOUT_MS) && shouldResumeFromPark()) {
      digitalWrite(CAR_PARKED_PIN, LOW);
      isParkedAtTarget = false;
      parkReason = PARK_NONE;
      parkConfirmCount = 0;
      resumeConfirmCount = 0;
      headingLocked = false;
      consecutiveMiniSweeps = 0;
      Serial.println("[RESUME] Play-hold timeout & beacon away -> Resuming TRACK MODE!");
    } else {
      stopCar();
      delay(35);
      return;
    }
  } else {
    digitalWrite(CAR_PARKED_PIN, LOW);
  }

  int reachedReason = checkTargetReached();
  if (reachedReason != PARK_NONE) {
    hardBrake(45);
    digitalWrite(CAR_PARKED_PIN, HIGH); // Notify UNO immediately on arrival
    isParkedAtTarget = true;
    parkStartMs = now;
    parkReason = reachedReason;
    parkConfirmCount = 0;
    resumeConfirmCount = 0;
    headingLocked = false;
    activeModeStr = "PLAY_HOLD";
    Serial.printf("[PARKED] Entering PLAY_HOLD (US_Bcn: %.1f cm, C: %.0f cm, RSSI: %.1f dBm)\n",
                  dist_beacon_cm, dist_center, smoothed_rssi);
    delay(40);
    return;
  }

  // 2. Mandatory Startup 360-Deg Scan
  if (!startupScanDone) {
    stopCar();
    delay(400);
    performFull360Scan();
    return;
  }

  // 3-Stage Speed Ramp: slows down early near beacon OR near any obstacle (< 70 cm)!
  float maxFrontIr = (filtL > filtR) ? filtL : filtR;
  bool veryCloseBeacon = (beaconUsValid && dist_beacon_cm < 85.0f) ||
                         (smoothed_rssi > -43.0f) ||
                         (isFrontIrDominant() && maxFrontIr >= 7.0f);
  bool approachingTargetOrObs = (beaconUsValid && dist_beacon_cm < 145.0f) ||
                                (smoothed_rssi > -48.0f) ||
                                (isFrontIrDominant() && maxFrontIr >= 5.0f) ||
                                (dist_center < 70.0f) ||
                                (dist_left < 40.0f) ||
                                (dist_right < 40.0f);
  int speedTier = veryCloseBeacon ? 2 : (approachingTargetOrObs ? 1 : 0);
  float activeFrontStop = (speedTier > 0) ? OBS_FRONT_STOP_SLOW_CM : OBS_FRONT_STOP_FAST_CM;

  // 3. Fast Interleaved 3-Sensor Obstacle Avoidance
  if (handleObstacles(activeFrontStop)) {
    return;
  }

  // 4. Rear IR Turnaround (only when US_Bcn is NOT locked in front AND Rear clearly beats Front)
  if (isRearIrDominant()) {
    performRearIrTurnaround();
    return;
  }

  // 5. Re-acquisition when heading is not locked (no Left-Right-Left mini-sweep dancing!)
  if (!headingLocked) {
    performFull360Scan();
    return;
  }

  // 6. Active Motion Trend Evaluation (US distance gradient + Foil RSSI hill-climbing)
  evaluateMotionTrends();
  if (!headingLocked) {
    return;
  }

  // Keep extending cruise while Front IR or Forward US is actively locked
  if (beaconUsValid || isFrontIrDominant()) {
    if ((long)(goDeadlineMs - now) < 1500) {
      goDeadlineMs = now + 1500;
    }
  }

  // 7. Sprint deadline reached: only stop to re-scan if RSSI isn't holding/improving
  if ((long)(now - goDeadlineMs) >= 0) {
    if (rssiTrendDelta > -3.0f && consecutiveMiniSweeps == 0) {
      goDeadlineMs = now + 3000;
      consecutiveMiniSweeps = 1;
    } else {
      Serial.println("[GO->SCAN] Long cruise check -> Running fresh 360 scan...");
      softStop(40);
      headingLocked = false;
      return;
    }
  }

  // 8. Execute Smooth Fused Forward Drive (3-stage speed ramp + US cone + smoothed IR)
  executeFusedForwardDrive(speedTier, activeFrontStop);
}
