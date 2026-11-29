// ============================================================================
// COLLAR / BEACON TRANSMITTER (ESP32) - MULTI-TIER 38-44.5kHz IR + SYNCED US
// ============================================================================
// Key Fix for Rear-Leakage / Wall-Bounce IR:
//   Instead of blasting a single max-power 38kHz double-burst every cycle
//   (which floods the room and triggers front TSOPs via wall reflections),
//   the beacon cycles through 4 calibrated IR power tiers every 128ms and
//   tags each ESP-NOW packet with pkt.flags = tier (0..3):
//     - Tier 0 (ULTRA-LOW): 44.5 kHz, duty 16/255,  700 us -> Direct LOS only
//     - Tier 1 (LOW)      : 42.0 kHz, duty 32/255,  800 us -> Direct med-range
//     - Tier 2 (MEDIUM)   : 40.0 kHz, duty 64/255,  900 us -> Medium/far range
//     - Tier 3 (HIGH)     : 38.0 kHz, duty 104/255, 1000 us -> Full range
//   The Car scores each TSOP (Left/Right/Back) from 0..10 so direct hits
//   always outscore wall reflections.
//
// Hardware Wiring (ESP32 DevKit V1) - SAME AS EXISTING DIAGRAM:
//   - Status LED (Onboard) : GPIO 2 (SOLID BLUE = transmitting, 1Hz dip)
//   - 3x IR LEDs (NPN)     : D4 (GPIO 4) -> 1k ohm -> Transistor Base (B)
//                            VIN (5V) -> 3 parallel [R -> + LED -] -> Collector (C)
//                            Transistor Emitter (E) -> GND
//                            (Recommended R = 150-220 ohm for BC547 safety &
//                             less indoor bounce; works with 47 ohm too!)
//   - HC-SR04 Ultrasonic   : TRIG -> GPIO 5 (D5), VCC -> VIN (5V), GND -> GND
//                            ECHO -> Unplugged (Transmit-only beacon)
// ============================================================================

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "esp_timer.h"
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

// =================== PIN ASSIGNMENTS ===================
#define STATUS_LED   2
#define IR_PIN       4   // D4: IR LED driver (PWM -> 1k ohm -> NPN Base)
#define TRIG_PIN     5   // D5: HC-SR04 TRIG (ECHO unplugged)

// =================== MULTI-TIER IR CONFIG ===================
#define IR_BASE_FREQ_HZ  38000
#define IR_PWM_RES       8
#define IR_CHANNEL       0   // Used on ESP32 Core 2.x
#define NUM_IR_TIERS     4

// Tier 0 = weakest effective IR (needs strongest direct hit at TSOP)
// Tier 3 = strongest effective IR (38 kHz peak sensitivity, long range)
// If wall bounces STILL trigger Tier 0 with 47 ohm resistors, raise
// IR_TIER_FREQ[0] to 46000 and/or lower IR_TIER_DUTY[0] to 10.
static const uint32_t IR_TIER_FREQ[NUM_IR_TIERS] = { 45500, 43000, 40500, 38000 };
static const uint8_t  IR_TIER_DUTY[NUM_IR_TIERS] = {    16,    28,    56,    96 };
static const uint16_t IR_TIER_US[NUM_IR_TIERS]   = {   600,   700,   800,   950 };

#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  #define INIT_IR_PWM() do { \
    ledcAttach(IR_PIN, IR_BASE_FREQ_HZ, IR_PWM_RES); \
    ledcWrite(IR_PIN, 0); \
  } while (0)
  #define SET_IR_CARRIER(freqHz, dutyVal) do { \
    ledcChangeFrequency(IR_PIN, (freqHz), IR_PWM_RES); \
    ledcWrite(IR_PIN, (dutyVal)); \
  } while (0)
  #define IR_OFF() ledcWrite(IR_PIN, 0)
#else
  #define INIT_IR_PWM() do { \
    ledcSetup(IR_CHANNEL, IR_BASE_FREQ_HZ, IR_PWM_RES); \
    ledcAttachPin(IR_PIN, IR_CHANNEL); \
    ledcWrite(IR_CHANNEL, 0); \
  } while (0)
  #define SET_IR_CARRIER(freqHz, dutyVal) do { \
    ledcSetup(IR_CHANNEL, (freqHz), IR_PWM_RES); \
    ledcWrite(IR_CHANNEL, (dutyVal)); \
  } while (0)
  #define IR_OFF() ledcWrite(IR_CHANNEL, 0)
#endif

// =================== TIMING CONFIG ===================
// Keep BEACON_PRE_TRIG_US = 1800 so Car's calibrated BEACON_US_OFFSET_US (2950) stays valid.
// IR burst fires 3000 us after esp_now_send() so Car's onDataRecv always opens the IR gate first.
#define BEACON_PRE_TRIG_US   1800
#define BEACON_IR_DELAY_US   3000
#define CYCLE_INTERVAL_MS    32    // 4 tiers = 128 ms full strength sweep (~7.8 Hz)
#define US_EVERY_N_CYCLES    3     // Ultrasonic ping every 96 ms (~10.4 Hz, coprime with 4 tiers)

// =================== PACKET STRUCTURE ===================
// Must match car_20-11_fixed.ino byte-for-byte
#define MSG_RF_IR_FAST   0
#define MSG_US_SYNC_PING 1

typedef struct __attribute__((packed)) {
  char magic[8];      // "STARX_V2"
  uint8_t msgType;    // 0 = Fast RF+IR, 1 = Ultrasonic Sync Ping
  uint16_t seq;
  uint8_t flags;      // Bits 0..1 = IR power tier (0=UltraLow .. 3=High), Bit 7 = V3 tiered flag
} BeaconPacket;

#define FLAG_TIERED_IR   0x80

uint8_t broadcastAddress[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
BeaconPacket pkt;
uint16_t seqCounter = 0;
unsigned long lastHeartbeatMs = 0;

void sendIrBurstTier(uint8_t tier) {
  if (tier >= NUM_IR_TIERS) tier = NUM_IR_TIERS - 1;
  SET_IR_CARRIER(IR_TIER_FREQ[tier], IR_TIER_DUTY[tier]);
  delayMicroseconds(IR_TIER_US[tier]);
  IR_OFF();
}

void triggerBeaconUltrasonic() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
}

void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0); // Prevent WiFi+IR peak brownout resets
  Serial.begin(115200);
  delay(300);

  pinMode(STATUS_LED, OUTPUT);
  digitalWrite(STATUS_LED, LOW);

  pinMode(TRIG_PIN, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);

  INIT_IR_PWM();

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  // Lock to Channel 1 (must match Car)
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);

  WiFi.setTxPower(WIFI_POWER_19_5dBm);

  if (esp_now_init() != ESP_OK) {
    Serial.println("[ERROR] ESP-NOW Init Failed!");
    while (true) {
      digitalWrite(STATUS_LED, !digitalRead(STATUS_LED));
      delay(100);
    }
  }

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, broadcastAddress, 6);
  peerInfo.channel = 1;
  peerInfo.ifidx = WIFI_IF_STA;
  peerInfo.encrypt = false;

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("[ERROR] Failed to add broadcast peer!");
  }

  memcpy(pkt.magic, "STARX_V2", 8);
  pkt.flags = FLAG_TIERED_IR;

  Serial.println("[READY] Collar Beacon V3 (ESP-NOW Ch 1 + 4-Tier IR on D4 + Synced US on D5)");
  digitalWrite(STATUS_LED, HIGH);
}

void loop() {
  unsigned long cycleStart = millis();
  uint16_t curSeq = seqCounter++;
  bool isUsPing = (curSeq % US_EVERY_N_CYCLES == 0);
  uint8_t irTier = curSeq % NUM_IR_TIERS;

  pkt.msgType = isUsPing ? MSG_US_SYNC_PING : MSG_RF_IR_FAST;
  pkt.seq = curSeq;
  pkt.flags = FLAG_TIERED_IR | (irTier & 0x03);

  int64_t txStartUs = esp_timer_get_time();
  esp_err_t res = esp_now_send(broadcastAddress, (uint8_t *)&pkt, sizeof(pkt));

  if (isUsPing) {
    // Allow ESP-NOW packet to reach Car and let Car arm its taped-TX HC-SR04 first
    delayMicroseconds(BEACON_PRE_TRIG_US);
    triggerBeaconUltrasonic();
  }

  // Wait until BEACON_IR_DELAY_US (3.0 ms) after esp_now_send so Car's IR gate is open
  int64_t elapsedUs = esp_timer_get_time() - txStartUs;
  if (elapsedUs < BEACON_IR_DELAY_US) {
    delayMicroseconds((uint32_t)(BEACON_IR_DELAY_US - elapsedUs));
  }

  // Send single-burst IR at current power tier (0=UltraLow .. 3=High)
  sendIrBurstTier(irTier);

  // Status LED: solid ON when TX OK, brief 1x/sec dip as alive heartbeat
  if (res != ESP_OK) {
    digitalWrite(STATUS_LED, LOW);
  } else {
    bool heartbeatDip = (cycleStart % 1000) < 40;
    digitalWrite(STATUS_LED, heartbeatDip ? LOW : HIGH);
  }

  if (cycleStart - lastHeartbeatMs >= 1000) {
    lastHeartbeatMs = cycleStart;
    Serial.printf("[COLLAR TX] seq=%u | tier=%u (%luHz, duty=%u) | ESP-NOW=%s\n",
                  pkt.seq, irTier, (unsigned long)IR_TIER_FREQ[irTier],
                  IR_TIER_DUTY[irTier], (res == ESP_OK) ? "OK" : "ERR");
  }

  unsigned long elapsedMs = millis() - cycleStart;
  if (elapsedMs < CYCLE_INTERVAL_MS) {
    delay(CYCLE_INTERVAL_MS - elapsedMs);
  }
}
