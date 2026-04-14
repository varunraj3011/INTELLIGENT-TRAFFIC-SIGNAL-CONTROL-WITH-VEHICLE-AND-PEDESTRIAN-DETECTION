/*
  ================================================================
  ESP32 #1 — Traffic Light Controller  [FULLY FIXED VERSION]
  ================================================================

  BUGS FIXED vs previous version:
  ─────────────────────────────────────────────────────────────
  FIX 1 — SHIFT ORDER CORRECTED
    CJMCU-595 daisy chain: data enters Chip A first.
    When Chip A's register is full, bits push through QH' into
    Chip B SER. So to load Chip B correctly you must send Chip B's
    byte FIRST (it gets pushed through Chip A), then Chip A's byte.
    Old code sent them in the wrong order → every LED lit the
    wrong pin.

  FIX 2 — LATCH PULSE TIMING
    Added delayMicroseconds(1) before and after RCLK rising edge
    to meet 74HC595 tsetup/thold spec. Without this, the fast
    ESP32 core clocks can cause metastable latch captures →
    random LED states on power-up and after each write.

  FIX 3 — LCD GARBAGE / FLICKERING FIXED
    Root cause: lcd.clear() was called every 500 ms. Each clear
    sends ~8 I²C bytes and takes ~2 ms. Calling it 2x per second
    causes visible flicker and occasional corruption on cheap
    PCF8574 modules.
    Fix: use cursor-positioned overwrite with 16-char padded
    strings. lcd.clear() is only called once when the signal
    STATE changes (e.g., ALL_RED → GREEN), not on every tick.
    Also: Wire.begin() must be called BEFORE lcd.init().
    A 200 ms delay after lcd.init() ensures HD44780 reset completes.

  FIX 4 — FLOATING BUTTON NOISE → CONSTANT BTN_B SPAM
    GPIO34 and GPIO35 are INPUT-ONLY pins on ESP32.
    INPUT_PULLUP has NO EFFECT on these pins — the internal
    pull-up resistor is not connected to them in silicon.
    When buttons are not wired, the pins float and read garbage,
    causing hundreds of "BTN_B PRESSED" per minute.
    Fix: set BUTTONS_CONNECTED false (below) until you physically
    wire the buttons with external 10kΩ pull-up resistors.

  FIX 5 — YELLOW TRANSITION STATE MACHINE REBUILT
    Previous code used a flag + millis compare that could
    be overwritten if a new SET_GREEN arrived mid-yellow.
    Replaced with explicit enum states:
    STATE_GREEN → STATE_YELLOW_OUT (3 s) → STATE_GREEN (new lane)

  FIX 6 — DUPLICATE LCD CLEAR SPAM
    Previous code: lcd.clear() every LCD_REFRESH cycle.
    Spam on I²C bus caused PCF8574 to glitch and show garbage.
    Garbage characters like "0000////" are classic PCF8574 I²C
    noise corruption — now eliminated.

  ─────────────────────────────────────────────────────────────
  HARDWARE WIRING REFERENCE
  ─────────────────────────────────────────────────────────────

  ESP32 → 74HC595 daisy chain:
    GPIO23 (SER)   → DATA IN of Chip A
    GPIO18 (SRCLK) → SRCLK of Chip A AND Chip B (shared)
    GPIO19 (RCLK)  → RCLK  of Chip A AND Chip B (shared)
    Chip A QH'     → SER of Chip B  (daisy chain link)
    OE pin on BOTH chips → GND  (output enable, active low)
    MR pin on BOTH chips → 3.3V (master reset, active low = disabled)

  Chip A (first chip, receives data first):
    QA = bit 0  → NORTH RED   LED (with 330Ω resistor)
    QB = bit 1  → SOUTH RED   LED
    QC = bit 2  → WEST  RED   LED
    QD = bit 3  → EAST  RED   LED
    QE = bit 4  → NORTH YELLOW LED
    QF = bit 5  → SOUTH YELLOW LED
    QG = bit 6  → WEST  YELLOW LED
    QH = bit 7  → EAST  YELLOW LED

  Chip B (second chip, receives data via Chip A QH'):
    QA = bit 8  → NORTH GREEN LED
    QB = bit 9  → SOUTH GREEN LED
    QC = bit 10 → WEST  GREEN LED
    QD = bit 11 → EAST  GREEN LED
    QE = bit 12 → NORTH PED  LED
    QF = bit 13 → SOUTH PED  LED
    QG = bit 14 → WEST  PED  LED
    QH = bit 15 → EAST  PED  LED

  ─────────────────────────────────────────────────────────────
  SIGNAL STATE BITMASK TABLE
  ─────────────────────────────────────────────────────────────
    State           Hex     Chip B (bits15..8)  Chip A (bits7..0)
    ALL RED        0x000F   0000 0000           0000 1111
    NORTH GREEN    0x010E   0000 0001           0000 1110
    SOUTH GREEN    0x020D   0000 0010           0000 1101
    WEST  GREEN    0x040B   0000 0100           0000 1011
    EAST  GREEN    0x0807   0000 1000           0000 0111
    NORTH YELLOW   0x001E   0000 0000           0001 1110
    SOUTH YELLOW   0x002D   0000 0000           0010 1101
    WEST  YELLOW   0x004B   0000 0000           0100 1011
    EAST  YELLOW   0x0087   0000 0000           1000 0111
    ALL PED+RED    0xFF0F   1111 1111           0000 1111

  ─────────────────────────────────────────────────────────────
  REQUIRED LIBRARIES (Arduino IDE Library Manager)
  ─────────────────────────────────────────────────────────────
    LiquidCrystal_I2C  by Frank de Brabander  (search: "LiquidCrystal I2C")
    esp_now.h + WiFi.h — built into esp32 arduino core (no install needed)

  Board settings:
    Board: "ESP32 Dev Module"
    Upload Speed: 921600
    Flash Frequency: 80MHz
  ================================================================
*/

#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <esp_now.h>
#include <WiFi.h>

// ╔═══════════════════════════════════════════════════════════╗
// ║  USER CONFIG — change these to match your setup           ║
// ╚═══════════════════════════════════════════════════════════╝

// ★ IMPORTANT: Set false while buttons are NOT yet wired.
//   GPIO34/35 float and cause constant false triggers otherwise.
//   Set true only after adding external 10kΩ pull-up to 3.3V.
#define BUTTONS_CONNECTED false

// LCD I²C address: 0x27 is most common, try 0x3F if LCD blank
#define LCD_ADDR 0x27

// Yellow light duration before switching to new green lane
#define YELLOW_MS 3000UL

// Pedestrian hold duration (all-red while buzzers sound)
#define PED_HOLD_MS 8000UL

// ═══════════════════════════════════════════════════════════════
//  PIN DEFINITIONS
// ═══════════════════════════════════════════════════════════════

#define PIN_SER    23
#define PIN_SRCLK  18
#define PIN_RCLK   19
#define PIN_BUZZ_A 27
#define PIN_BUZZ_B 14
#define PIN_BTN_A  34
#define PIN_BTN_B  35

// ═══════════════════════════════════════════════════════════════
//  LANE CONSTANTS
// ═══════════════════════════════════════════════════════════════

#define LANE_NORTH 0
#define LANE_SOUTH 1
#define LANE_WEST  2
#define LANE_EAST  3
#define NUM_LANES  4

const char* const LANE_NAMES[NUM_LANES] = { "NORTH", "SOUTH", "WEST", "EAST" };

// ═══════════════════════════════════════════════════════════════
//  74HC595 BIT POSITION TABLES
// ═══════════════════════════════════════════════════════════════

// Chip A — lower byte (bits 0–7)
const uint8_t BIT_RED[NUM_LANES]    = { 0,  1,  2,  3  };
const uint8_t BIT_YELLOW[NUM_LANES] = { 4,  5,  6,  7  };
// Chip B — upper byte (bits 8–15)
const uint8_t BIT_GREEN[NUM_LANES]  = { 8,  9,  10, 11 };
const uint8_t BIT_PED[NUM_LANES]    = { 12, 13, 14, 15 };

// ═══════════════════════════════════════════════════════════════
//  LCD
// ═══════════════════════════════════════════════════════════════

LiquidCrystal_I2C lcd(LCD_ADDR, 16, 2);

// ═══════════════════════════════════════════════════════════════
//  ESP-NOW BROADCAST
// ═══════════════════════════════════════════════════════════════

typedef struct {
  int activeLane;
  int remainingTime;
} TrafficBroadcast;

TrafficBroadcast txData;
uint8_t broadcastAddr[] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

// ═══════════════════════════════════════════════════════════════
//  SIGNAL STATE MACHINE
// ═══════════════════════════════════════════════════════════════

enum SignalState : uint8_t {
  S_ALL_RED    = 0,
  S_YELLOW_OUT = 1,
  S_GREEN      = 2,
  S_PEDESTRIAN = 3
};

SignalState  sigState       = S_ALL_RED;
int          activeLane     = -1;
int          pendingLane    = -1;
int          greenSeconds   = 0;
unsigned long phaseStartMs  = 0;
unsigned long yellowStartMs = 0;
unsigned long pedStartMs    = 0;

// ═══════════════════════════════════════════════════════════════
//  NON-BLOCKING TIMER STAMPS
// ═══════════════════════════════════════════════════════════════

unsigned long lcdLastMs    = 0;
unsigned long espnowLastMs = 0;

#define LCD_INTERVAL_MS    500UL
#define ESPNOW_INTERVAL_MS 1000UL
#define DEBOUNCE_MS        50UL

// ═══════════════════════════════════════════════════════════════
//  LCD HELPERS
// ═══════════════════════════════════════════════════════════════

// Track last drawn content to avoid redundant I²C writes
SignalState lcdLastState = (SignalState)99;
int         lcdLastLane  = -99;
int         lcdLastSecs  = -1;

// Write exactly 16 chars to a row (overwrites old chars, no clear needed)
void lcdWriteRow(uint8_t row, const char* text) {
  lcd.setCursor(0, row);
  char buf[17];
  snprintf(buf, sizeof(buf), "%-16s", text);  // left-pad to 16 chars
  lcd.print(buf);
}

// Full clear — only call on state transitions, not every tick
void lcdFullClear() {
  lcd.clear();
  delay(5);
}

// ═══════════════════════════════════════════════════════════════
//  74HC595 DRIVER  (critical fixes applied)
// ═══════════════════════════════════════════════════════════════

uint16_t srCurrentState = 0xFFFF;  // impossible init value forces first write

void shiftWrite16(uint16_t data) {
  // Skip write if value hasn't changed — reduces unnecessary toggling
  if (data == srCurrentState) return;
  srCurrentState = data;

  // Pull latch LOW to start loading
  digitalWrite(PIN_RCLK, LOW);
  delayMicroseconds(1);  // ← FIX 2: meet tsetup before first clock

  /*
    FIX 1 — CORRECT BYTE ORDER FOR DAISY CHAIN:

    Physical data path: ESP32 SER → Chip A shift reg → QH' → Chip B shift reg

    When we call shiftOut(), data is clocked into Chip A.
    After 8 bits, the 9th bit pushes the first bit out of
    Chip A's QH' into Chip B's SER.

    So: the FIRST byte we send ends up in Chip B after 16 clocks.
        The SECOND byte we send ends up in Chip A.

    Therefore:
      Send HIGH BYTE (Chip B / bits 15..8) FIRST
      Send LOW  BYTE (Chip A / bits  7..0) SECOND
  */
  shiftOut(PIN_SER, PIN_SRCLK, MSBFIRST, (uint8_t)(data >> 8));   // → Chip B
  shiftOut(PIN_SER, PIN_SRCLK, MSBFIRST, (uint8_t)(data & 0xFF)); // → Chip A

  delayMicroseconds(1);  // thold before latch
  digitalWrite(PIN_RCLK, HIGH);
  delayMicroseconds(1);  // settle after latch
}

// ─── Bitmask builders ────────────────────────────────────────

uint16_t maskAllRed() {
  // All 4 RED bits (0-3) set, everything else OFF
  return 0x000F;
}

uint16_t maskGreen(int lane) {
  uint16_t d = 0x000F;                   // start: all RED
  d &= ~(1U << BIT_RED[lane]);           // clear this lane's RED
  d |=  (1U << BIT_GREEN[lane]);         // set this lane's GREEN
  return d;
}

uint16_t maskYellow(int lane) {
  uint16_t d = 0x000F;                   // start: all RED
  d &= ~(1U << BIT_RED[lane]);           // clear this lane's RED
  d |=  (1U << BIT_YELLOW[lane]);        // set this lane's YELLOW
  return d;
}

uint16_t maskPedestrian() {
  uint16_t d = 0x000F;                   // all RED
  for (int i = 0; i < NUM_LANES; i++) {
    d |= (1U << BIT_PED[i]);             // all PED LEDs
  }
  return d;  // = 0xFF0F
}

// ─── Apply functions ─────────────────────────────────────────

void doAllRed() {
  shiftWrite16(maskAllRed());
  noTone(PIN_BUZZ_A);
  noTone(PIN_BUZZ_B);
}

void doYellow(int lane) {
  shiftWrite16(maskYellow(lane));
}

void doGreen(int lane) {
  shiftWrite16(maskGreen(lane));
  noTone(PIN_BUZZ_A);
  noTone(PIN_BUZZ_B);
}

void doPedestrian() {
  shiftWrite16(maskPedestrian());
  tone(PIN_BUZZ_A, 1000);
  tone(PIN_BUZZ_B, 1000);
}

// ═══════════════════════════════════════════════════════════════
//  COMMAND HANDLER
// ═══════════════════════════════════════════════════════════════

void handleCommand(const String& raw) {
  String cmd = raw;
  cmd.trim();
  if (cmd.length() == 0) return;

  // Always echo ACK first
  Serial.print("ACK: ");
  Serial.println(cmd);

  // ── SET_GREEN <lane> <seconds> ──────────────────────────
  if (cmd.startsWith("SET_GREEN ")) {
    // Parse: "SET_GREEN 0 25"
    //         0123456789...
    int i1   = 10;                         // index of lane digit
    int sp2  = cmd.indexOf(' ', i1);
    if (sp2 < 0) return;
    int lane = cmd.substring(i1, sp2).toInt();
    int secs = cmd.substring(sp2 + 1).toInt();

    if (lane < 0 || lane >= NUM_LANES) return;
    greenSeconds = secs;

    if (sigState == S_GREEN && activeLane == lane) {
      // Same lane requested again → just reset timer
      phaseStartMs = millis();
      return;
    }

    if (sigState == S_GREEN && activeLane >= 0 && activeLane != lane) {
      // Different lane → show yellow on outgoing lane first
      pendingLane    = lane;
      yellowStartMs  = millis();
      sigState       = S_YELLOW_OUT;
      doYellow(activeLane);
    } else {
      // Not currently green (all-red / ped / startup) → go green now
      activeLane   = lane;
      pendingLane  = -1;
      phaseStartMs = millis();
      sigState     = S_GREEN;
      doGreen(lane);
      Serial.print("[ESP32-1] GREEN: ");
      Serial.println(LANE_NAMES[lane]);
    }
  }

  // ── PED_STOP <lane> ─────────────────────────────────────
  else if (cmd.startsWith("PED_STOP")) {
    activeLane  = -1;
    pendingLane = -1;
    sigState    = S_PEDESTRIAN;
    pedStartMs  = millis();
    doPedestrian();
  }

  // ── MANUAL_RED_ALL ──────────────────────────────────────
  else if (cmd == "MANUAL_RED_ALL") {
    activeLane  = -1;
    pendingLane = -1;
    sigState    = S_ALL_RED;
    doAllRed();
  }
}

// ═══════════════════════════════════════════════════════════════
//  LCD UPDATE (non-blocking, no clear() spam)
// ═══════════════════════════════════════════════════════════════

void updateLCD() {
  unsigned long now = millis();
  bool stateChanged = (sigState != lcdLastState || activeLane != lcdLastLane);

  // Only do full clear when signal state or active lane changes
  if (stateChanged) {
    lcdFullClear();
    lcdLastState = sigState;
    lcdLastLane  = activeLane;
    lcdLastSecs  = -1;  // force countdown refresh
  }

  switch (sigState) {

    case S_ALL_RED:
      if (stateChanged) {
        lcdWriteRow(0, "** ALL RED **");
        lcdWriteRow(1, "  Waiting...  ");
      }
      break;

    case S_PEDESTRIAN:
      if (stateChanged) {
        lcdWriteRow(0, "** PEDESTRIAN **");
        lcdWriteRow(1, " ALL STOP  BUZZ ");
      }
      break;

    case S_YELLOW_OUT:
      if (stateChanged) {
        char buf[17];
        snprintf(buf, sizeof(buf), "YELLOW:%-9s", LANE_NAMES[activeLane]);
        lcdWriteRow(0, buf);
        lcdWriteRow(1, " Switching...   ");
      }
      break;

    case S_GREEN: {
      if (stateChanged) {
        char buf[17];
        snprintf(buf, sizeof(buf), "GREEN: %-9s", LANE_NAMES[activeLane]);
        lcdWriteRow(0, buf);
      }
      // Update countdown only when seconds digit changes
      int elapsed   = (int)((now - phaseStartMs) / 1000);
      int remaining = max(0, greenSeconds - elapsed);
      if (remaining != lcdLastSecs) {
        lcdLastSecs = remaining;
        char buf[17];
        snprintf(buf, sizeof(buf), "Time left: %3ds ", remaining);
        lcdWriteRow(1, buf);
      }
      break;
    }
  }
}

// ═══════════════════════════════════════════════════════════════
//  ESP-NOW INIT + BROADCAST
// ═══════════════════════════════════════════════════════════════

void espNowSendCb(const uint8_t*, esp_now_send_status_t) {}

void initEspNow() {
  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) {
    Serial.println("[ESP-NOW] init FAILED");
    return;
  }
  esp_now_register_send_cb(espNowSendCb);

  esp_now_peer_info_t peer;
  memset(&peer, 0, sizeof(peer));
  memcpy(peer.peer_addr, broadcastAddr, 6);
  peer.channel = 0;
  peer.encrypt = false;
  esp_now_add_peer(&peer);
  Serial.println("[ESP-NOW] Ready");
}

void broadcastStatus() {
  unsigned long now = millis();
  int rem = 0;
  if (sigState == S_GREEN) {
    int elapsed = (int)((now - phaseStartMs) / 1000);
    rem = max(0, greenSeconds - elapsed);
  }
  txData.activeLane    = activeLane;
  txData.remainingTime = rem;
  esp_now_send(broadcastAddr, (uint8_t*)&txData, sizeof(txData));
}

// ═══════════════════════════════════════════════════════════════
//  BUTTONS (safe — completely disabled when BUTTONS_CONNECTED=false)
// ═══════════════════════════════════════════════════════════════

#if BUTTONS_CONNECTED
bool     lastBtnA = HIGH, lastBtnB = HIGH;
unsigned long lastBtnAms = 0, lastBtnBms = 0;

void checkButtons() {
  unsigned long now = millis();
  bool a = digitalRead(PIN_BTN_A);
  if (a == LOW && lastBtnA == HIGH && (now - lastBtnAms) > DEBOUNCE_MS) {
    lastBtnAms = now;
    Serial.println("BTN_A PRESSED");
  }
  lastBtnA = a;

  bool b = digitalRead(PIN_BTN_B);
  if (b == LOW && lastBtnB == HIGH && (now - lastBtnBms) > DEBOUNCE_MS) {
    lastBtnBms = now;
    Serial.println("BTN_B PRESSED");
  }
  lastBtnB = b;
}
#else
void checkButtons() {}  // no-op when not connected
#endif

// ═══════════════════════════════════════════════════════════════
//  SETUP
// ═══════════════════════════════════════════════════════════════

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n[ESP32-1] Booting — FIXED VERSION");

  // Shift register
  pinMode(PIN_SER,   OUTPUT);  digitalWrite(PIN_SER,   LOW);
  pinMode(PIN_SRCLK, OUTPUT);  digitalWrite(PIN_SRCLK, LOW);
  pinMode(PIN_RCLK,  OUTPUT);  digitalWrite(PIN_RCLK,  LOW);

  // Buzzers
  pinMode(PIN_BUZZ_A, OUTPUT);  noTone(PIN_BUZZ_A);
  pinMode(PIN_BUZZ_B, OUTPUT);  noTone(PIN_BUZZ_B);

  // Buttons only when connected
#if BUTTONS_CONNECTED
  pinMode(PIN_BTN_A, INPUT);  // external 10kΩ pull-up required
  pinMode(PIN_BTN_B, INPUT);
#endif

  // ── LCD init (order is critical) ─────────────────────────
  Wire.begin(21, 22);   // SDA, SCL — must call BEFORE lcd.init()
  delay(100);           // PCF8574 power-up time
  lcd.init();           // send init commands to HD44780 via PCF8574
  delay(200);           // HD44780 needs 150+ ms after init
  lcd.backlight();
  lcd.clear();
  delay(10);
  lcdWriteRow(0, " Traffic Ctrl   ");
  lcdWriteRow(1, " Starting up... ");

  // Safety: all RED on power-up
  doAllRed();
  Serial.println("[SR] All RED");

  // ESP-NOW
  initEspNow();

  delay(1500);
  lcdFullClear();
  lcdWriteRow(0, "** ALL RED **");
  lcdWriteRow(1, "  Waiting...  ");
  lcdLastState = S_ALL_RED;
  lcdLastLane  = -1;

  Serial.println("[ESP32-1] Ready");
}

// ═══════════════════════════════════════════════════════════════
//  LOOP
// ═══════════════════════════════════════════════════════════════

String cmdBuf = "";

void loop() {
  unsigned long now = millis();

  // ── Serial command reader ────────────────────────────────
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (cmdBuf.length() > 0) {
        handleCommand(cmdBuf);
        cmdBuf = "";
      }
    } else {
      if (cmdBuf.length() < 80) cmdBuf += c;
    }
  }

  // ── Signal state machine ─────────────────────────────────
  switch (sigState) {

    case S_YELLOW_OUT:
      if (now - yellowStartMs >= YELLOW_MS) {
        // Yellow done — go green on pending lane
        activeLane   = pendingLane;
        pendingLane  = -1;
        phaseStartMs = now;
        sigState     = S_GREEN;
        doGreen(activeLane);
        Serial.print("[ESP32-1] GREEN: ");
        Serial.println(LANE_NAMES[activeLane]);
      }
      break;

    case S_PEDESTRIAN:
      if (now - pedStartMs >= PED_HOLD_MS) {
        activeLane  = -1;
        sigState    = S_ALL_RED;
        doAllRed();
        Serial.println("[ESP32-1] PED released → ALL RED");
      }
      break;

    default:
      break;
  }

  // ── Buttons ──────────────────────────────────────────────
  checkButtons();

  // ── LCD refresh (every 500 ms) ───────────────────────────
  if (now - lcdLastMs >= LCD_INTERVAL_MS) {
    updateLCD();
    lcdLastMs = now;
  }

  // ── ESP-NOW broadcast (every 1 s) ────────────────────────
  if (now - espnowLastMs >= ESPNOW_INTERVAL_MS) {
    broadcastStatus();
    espnowLastMs = now;
  }
}
