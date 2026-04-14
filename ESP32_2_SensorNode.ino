/*
  ================================================================
  ESP32 #2 — Sensor + Violation Detection Node
  ================================================================
  Hardware:
    4 × IR sensors    (GPIO34, 35, 36, 39 — input only)
    4 × Ultrasonic    TRIG: GPIO25,26,27,33
                      ECHO: GPIO18,19,21,22
                      (ECHO via 1kΩ/2kΩ voltage divider → 3.3V safe)
    1 × Buzzer        GPIO32 (violation alert)

  ESP-NOW Receiver:
    Receives TrafficBroadcast { int activeLane; int remainingTime; }
    from ESP32 #1 broadcast.

  Violation detection:
    - IR sensor falling edge detected
    - If that lane is currently RED → VIOLATION
    - Buzzer beep + serial log + violation counter incremented

  Ultrasonic:
    - Non-blocking state-machine (one sensor per cycle)
    - Distance < 50 cm → HIGH density
    - Distance 50-150 cm → MEDIUM density
    - Distance > 150 cm → LOW density

  Libraries needed:
    esp_now.h + WiFi.h (built-in ESP32 core)
  ================================================================
*/

#include <Arduino.h>
#include <esp_now.h>
#include <WiFi.h>

// ── IR sensor pins (input only — no pull-up/pull-down on 34/35/36/39) ──
#define IR_NORTH  34
#define IR_SOUTH  35
#define IR_WEST   36
#define IR_EAST   39

const uint8_t IR_PINS[4] = {IR_NORTH, IR_SOUTH, IR_WEST, IR_EAST};

// ── Ultrasonic TRIG pins ──────────────────────────────────────
#define TRIG_NORTH 25
#define TRIG_SOUTH 26
#define TRIG_WEST  27
#define TRIG_EAST  33

const uint8_t TRIG_PINS[4] = {TRIG_NORTH, TRIG_SOUTH, TRIG_WEST, TRIG_EAST};

// ── Ultrasonic ECHO pins (via 1kΩ + 2kΩ voltage divider) ──────
#define ECHO_NORTH 18
#define ECHO_SOUTH 19
#define ECHO_WEST  21
#define ECHO_EAST  22

const uint8_t ECHO_PINS[4] = {ECHO_NORTH, ECHO_SOUTH, ECHO_WEST, ECHO_EAST};

// ── Violation buzzer ──────────────────────────────────────────
#define VIOLATION_BUZZER 32

// ── Lane names ────────────────────────────────────────────────
#define NUM_LANES 4
const char* LANE_NAMES[NUM_LANES] = {"NORTH","SOUTH","WEST","EAST"};

// ── Distance thresholds (cm) ──────────────────────────────────
#define DIST_HIGH_THRESH   50    // < 50 cm → HIGH density
#define DIST_MEDIUM_THRESH 150   // 50-150 cm → MEDIUM, >150 cm → LOW

// ── ESP-NOW received data ─────────────────────────────────────
typedef struct {
  int activeLane;
  int remainingTime;
} TrafficBroadcast;

volatile TrafficBroadcast rxData = {-1, 0};
volatile bool newDataReceived    = false;

// ── State ─────────────────────────────────────────────────────
int activeLane         = -1;
int violationCount[4]  = {0, 0, 0, 0};
bool lastIrState[4]    = {HIGH, HIGH, HIGH, HIGH};

// Ultrasonic non-blocking state machine
uint8_t  ultraIdx       = 0;   // which sensor is next
uint8_t  ultraState     = 0;   // 0=idle, 1=trig, 2=wait_echo
unsigned long trigTime  = 0;
unsigned long echoStart = 0;
float    distance_cm[4] = {999, 999, 999, 999};
unsigned long lastUltraTime = 0;

// Buzzer timer
unsigned long buzzerOffTime = 0;
bool buzzerActive = false;

// Report timer
unsigned long lastReportTime = 0;

// ════════════════════════════════════════════════════════
//  ESP-NOW RECEIVE CALLBACK
// ════════════════════════════════════════════════════════

void onDataRecv(const uint8_t *mac, const uint8_t *data, int len) {
  if (len == sizeof(TrafficBroadcast)) {
    memcpy((void*)&rxData, data, sizeof(TrafficBroadcast));
    newDataReceived = true;
  }
}

// ════════════════════════════════════════════════════════
//  BUZZER HELPERS
// ════════════════════════════════════════════════════════

void beepViolation() {
  tone(VIOLATION_BUZZER, 1200);
  buzzerOffTime = millis() + 500;
  buzzerActive  = true;
}

// ════════════════════════════════════════════════════════
//  DENSITY CLASSIFIER
// ════════════════════════════════════════════════════════

const char* densityLabel(float dist) {
  if (dist < DIST_HIGH_THRESH)   return "HIGH";
  if (dist < DIST_MEDIUM_THRESH) return "MEDIUM";
  return "LOW";
}

// ════════════════════════════════════════════════════════
//  ULTRASONIC  (non-blocking state machine)
//  Cycles through all 4 sensors, one per 500 ms slot
// ════════════════════════════════════════════════════════

void ultrasonicUpdate() {
  unsigned long now = millis();

  switch (ultraState) {
    case 0:  // Idle — wait 500 ms between cycles
      if (now - lastUltraTime >= 500) {
        // Start trigger pulse
        digitalWrite(TRIG_PINS[ultraIdx], HIGH);
        trigTime   = now;
        ultraState = 1;
      }
      break;

    case 1:  // Trigger pulse high for 10 µs
      if (now - trigTime >= 1) {  // 1 ms > 10 µs — safe for millis()
        digitalWrite(TRIG_PINS[ultraIdx], LOW);
        echoStart  = micros();
        ultraState = 2;
      }
      break;

    case 2:  // Wait for echo pulse
      {
        uint8_t echo = digitalRead(ECHO_PINS[ultraIdx]);
        unsigned long elapsed = micros() - echoStart;

        if (echo == HIGH && elapsed < 30000) {
          // Echo still incoming — keep waiting (non-blocking: return and come back)
          return;
        }

        // Echo received or timeout
        if (echo == LOW) {
          float dur_us  = (float)elapsed;
          distance_cm[ultraIdx] = dur_us * 0.0343f / 2.0f;
        } else {
          distance_cm[ultraIdx] = 999.0f;  // timeout
        }

        lastUltraTime = now;

        // Advance to next sensor
        ultraIdx = (ultraIdx + 1) % NUM_LANES;
        ultraState   = 0;
      }
      break;
  }
}

// ════════════════════════════════════════════════════════
//  IR VIOLATION DETECTOR
// ════════════════════════════════════════════════════════

void checkIRSensors() {
  for (int i = 0; i < NUM_LANES; i++) {
    bool current = digitalRead(IR_PINS[i]);

    // Falling edge (HIGH→LOW) = object crossed sensor
    if (current == LOW && lastIrState[i] == HIGH) {
      // Check if this lane has RED signal
      bool laneIsRed = (activeLane != i);   // all lanes except active are RED

      if (laneIsRed) {
        violationCount[i]++;
        beepViolation();
        Serial.print("[VIOLATION] Lane ");
        Serial.print(LANE_NAMES[i]);
        Serial.print(" | Red-light run! Count=");
        Serial.println(violationCount[i]);
      } else {
        Serial.print("[IR] Vehicle in ");
        Serial.print(LANE_NAMES[i]);
        Serial.println(" (GREEN lane — normal)");
      }
    }

    lastIrState[i] = current;
  }
}

// ════════════════════════════════════════════════════════
//  PERIODIC STATUS REPORT
// ════════════════════════════════════════════════════════

void reportStatus() {
  Serial.println("--- Sensor Report ---");
  Serial.print("Active lane: ");
  if (activeLane >= 0) Serial.println(LANE_NAMES[activeLane]);
  else Serial.println("ALL-RED");

  for (int i = 0; i < NUM_LANES; i++) {
    Serial.print("  ");
    Serial.print(LANE_NAMES[i]);
    Serial.print(": dist=");
    Serial.print(distance_cm[i], 1);
    Serial.print("cm [");
    Serial.print(densityLabel(distance_cm[i]));
    Serial.print("]  violations=");
    Serial.println(violationCount[i]);
  }
  Serial.println("---------------------");
}

// ════════════════════════════════════════════════════════
//  SETUP
// ════════════════════════════════════════════════════════

void setup() {
  Serial.begin(115200);
  Serial.println("[ESP32-2] Sensor Node booting...");

  // IR sensors — input only (no pinMode pull-up, these are input-only pins)
  // GPIO 34, 35, 36, 39 are input only by default

  // Ultrasonic
  for (int i = 0; i < NUM_LANES; i++) {
    pinMode(TRIG_PINS[i], OUTPUT);
    digitalWrite(TRIG_PINS[i], LOW);
    pinMode(ECHO_PINS[i], INPUT);
  }

  // Buzzer
  pinMode(VIOLATION_BUZZER, OUTPUT);
  noTone(VIOLATION_BUZZER);

  // ESP-NOW
  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) {
    Serial.println("[ESP32-2] ESP-NOW init FAILED");
    return;
  }
  esp_now_register_recv_cb(onDataRecv);
  Serial.println("[ESP32-2] ESP-NOW ready — listening for broadcasts");

  Serial.println("[ESP32-2] Ready");
}

// ════════════════════════════════════════════════════════
//  LOOP  (fully non-blocking)
// ════════════════════════════════════════════════════════

void loop() {
  unsigned long now = millis();

  // ── Process new ESP-NOW data ────────────────────────────
  if (newDataReceived) {
    newDataReceived = false;
    activeLane = rxData.activeLane;
    // (rxData.remainingTime available for future use)
  }

  // ── IR violation checks ─────────────────────────────────
  checkIRSensors();

  // ── Ultrasonic measurement (non-blocking) ───────────────
  ultrasonicUpdate();

  // ── Buzzer off timer ─────────────────────────────────────
  if (buzzerActive && now >= buzzerOffTime) {
    noTone(VIOLATION_BUZZER);
    buzzerActive = false;
  }

  // ── Periodic serial report (every 5 s) ──────────────────
  if (now - lastReportTime >= 5000) {
    reportStatus();
    lastReportTime = now;
  }
}
