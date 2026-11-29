// ============================================================================
// COLLAR / BEACON TRANSMITTER (ESP32) - HYBRID RF + 38kHz IR + SYNCED US
// ============================================================================
// Hardware Wiring (ESP32 DevKit V1):
//   - Status LED (Onboard) : GPIO 2 (SOLID BLUE = actively transmitting)
//   - 3x IR LEDs (NPN)     : D4 (GPIO 4) -> 1k ohm -> Transistor Base (B)
//                            VIN (5V) -> 3 parallel [47 ohm -> + LED -] -> Collector (C)
//                            Transistor Emitter (E) -> GND
//   - HC-SR04 Ultrasonic   : TRIG -> GPIO 5 (D5), VCC -> VIN (5V), GND -> GND
//                            ECHO -> Unplugged (Transmit-only beacon)
//
// Transmission Schedule (~35ms cycle, ~105ms ultrasonic super-cycle):
//   - Every 35ms: Sends ESP-NOW packet + 38kHz IR burst (1.2ms ON / 1.2ms OFF / 1.2ms ON)
//   - Every 3rd cycle (~105ms): Fires Ultrasonic TRIG 1.8ms after ESP-NOW send
//     so the Car's taped-TX ultrasonic receiver has time to arm ECHO first.
// ============================================================================

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

// =================== PIN ASSIGNMENTS ===================
#define STATUS_LED   2
#define IR_PIN       4   // D4: IR LED driver (38 kHz modulated -> 1k ohm -> NPN Base)
#define TRIG_PIN     5   // D5: HC-SR04 TRIG (ECHO unplugged)

// =================== IR CARRIER CONFIG ===================
#define IR_FREQ_HZ   38000
#define IR_PWM_RES   8
#define IR_CHANNEL   0   // Used on ESP32 Core 2.x

#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  #define INIT_IR_PWM() do { \
    ledcAttach(IR_PIN, IR_FREQ_HZ, IR_PWM_RES); \
    ledcWrite(IR_PIN, 0); \
  } while(0)
  #define IR_ON()  ledcWrite(IR_PIN, 128)
  #define IR_OFF() ledcWrite(IR_PIN, 0)
#else
  #define INIT_IR_PWM() do { \
    ledcSetup(IR_CHANNEL, IR_FREQ_HZ, IR_PWM_RES); \
    ledcAttachPin(IR_PIN, IR_CHANNEL); \
    ledcWrite(IR_CHANNEL, 0); \
  } while(0)
  #define IR_ON()  ledcWrite(IR_CHANNEL, 128)
  #define IR_OFF() ledcWrite(IR_CHANNEL, 0)
#endif

// =================== TIMING CONFIG ===================
// Wait after esp_now_send() so the Car's RX callback & TRIG fire first
#define BEACON_PRE_TRIG_US   1800
#define CYCLE_INTERVAL_MS    35
#define US_EVERY_N_CYCLES    3    // Ultrasonic ping every ~105 ms (~9.5 Hz)

// =================== PACKET STRUCTURE ===================
// Must match 20-11.ino byte-for-byte
#define MSG_RF_IR_FAST   0
#define MSG_US_SYNC_PING 1

typedef struct __attribute__((packed)) {
  char magic[8];      // "STARX_V2"
  uint8_t msgType;    // 0 = Fast RF+IR, 1 = Ultrasonic Sync Ping
  uint16_t seq;
  uint8_t flags;
} BeaconPacket;

uint8_t broadcastAddress[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
BeaconPacket pkt;
uint16_t seqCounter = 0;
unsigned long lastHeartbeatMs = 0;

void sendIrBurst() {
  // Double 1.2ms burst (~45 cycles of 38kHz each) hits TSOP18238 peak sensitivity
  // while keeping total LED duty cycle ~6.8% (safe for transistor & prevents TSOP AGC drop).
  IR_ON();
  delayMicroseconds(1200);
  IR_OFF();
  delayMicroseconds(1200);
  IR_ON();
  delayMicroseconds(1200);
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
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0); // Prevent IR+WiFi peak brownout resets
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
  pkt.flags = 0x01;

  Serial.println("[READY] Collar Beacon (ESP-NOW Ch 1 + 38kHz IR on D4 + US TRIG on D5)");
  digitalWrite(STATUS_LED, HIGH); // Keep Blue LED clearly ON when transmitting
}

void loop() {
  unsigned long cycleStart = millis();
  bool isUsPing = (seqCounter % US_EVERY_N_CYCLES == 0);

  pkt.msgType = isUsPing ? MSG_US_SYNC_PING : MSG_RF_IR_FAST;
  pkt.seq = seqCounter++;

  esp_err_t res = esp_now_send(broadcastAddress, (uint8_t *)&pkt, sizeof(pkt));

  if (isUsPing) {
    // Allow ESP-NOW packet to reach Car and let Car arm its taped-TX HC-SR04 first
    delayMicroseconds(BEACON_PRE_TRIG_US);
    triggerBeaconUltrasonic();
  }

  // Send 38 kHz optical burst every cycle (~28 Hz)
  sendIrBurst();

  // Keep Blue LED SOLID ON when ESP-NOW TX succeeds (briefly blinks off 1x/sec as alive heartbeat)
  if (res != ESP_OK) {
    digitalWrite(STATUS_LED, LOW);
  } else {
    bool heartbeatDip = (cycleStart % 1000) < 40;
    digitalWrite(STATUS_LED, heartbeatDip ? LOW : HIGH);
  }

  if (cycleStart - lastHeartbeatMs >= 1000) {
    lastHeartbeatMs = cycleStart;
    Serial.printf("[COLLAR TX] seq=%u | ESP-NOW=%s\n", pkt.seq, (res == ESP_OK) ? "OK" : "ERR");
  }

  unsigned long elapsed = millis() - cycleStart;
  if (elapsed < CYCLE_INTERVAL_MS) {
    delay(CYCLE_INTERVAL_MS - elapsed);
  }
}
