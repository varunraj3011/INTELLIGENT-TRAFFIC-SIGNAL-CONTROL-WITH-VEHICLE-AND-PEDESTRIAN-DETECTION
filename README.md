# INTELLIGENT-TRAFFIC-SIGNAL-CONTROL-WITH-VEHICLE-AND-PEDESTRIAN-DETECTION

A fully functional, real-time adaptive traffic signal controller for a 4-lane intersection. A Python AI controller uses YOLOv8n object detection on live camera feed to count vehicles per lane and dynamically compute green signal durations. Hardware control is achieved via ESP32 #1 driving 16 LEDs through two daisy-chained 74HC595 shift registers. ESP32 #2 handles red-light violation detection (IR sensors) and traffic density measurement (HC-SR04 ultrasonic), synchronized via ESP-NOW protocol. All data is streamed to ThingSpeak cloud for real-time monitoring.


Quick Start
1. Install Python dependencies

# Install Python packages
pip install ultralytics opencv-python pyserial requests numpy

# Run in simulation mode (no ESP32 required)
python python/traffic_controller.py --no-serial

# Run with ESP32 connected (auto-detects COM port)
python python/traffic_controller.py


2. Flash ESP32 #1 (Arduino IDE)
arduino settings
Board    : ESP32 Dev Module
Upload   : 921600 baud
Library 1: LiquidCrystal_I2C  (by Frank de Brabander)
Library 2: esp_now.h + WiFi.h  (built-in with esp32 core)

Open and upload:
  esp32_1_traffic_controller/esp32_1_traffic_controller.ino

  
3. Configure ThingSpeak API key
python/traffic_controller.py (line 22)
THINGSPEAK_API_KEY = "YOUR_WRITE_API_KEY_HERE"  # Replace with your key
THINGSPEAK_URL    = "https://api.thingspeak.com/update"
THINGSPEAK_INTERVAL = 15  # seconds (free tier minimum)


Core Algorithm


Adaptive green time formula
python/traffic_controller.py
def compute_green_time(count: int) -> int:
    """
    Green Time = BASE + count × FACTOR
    Clamped to [MIN_GREEN, MAX_GREEN]

    Examples:
      0 vehicles  →  15 s  (base)
      3 vehicles  →  30 s
      9 vehicles  →  60 s  (capped)
    """
    return max(MIN_GREEN, min(MAX_GREEN, BASE_GREEN + count * TIMING_FACTOR))

# Constants
BASE_GREEN    = 15   # seconds
TIMING_FACTOR = 5    # extra seconds per vehicle
MIN_GREEN     = 10   # absolute minimum
MAX_GREEN     = 60   # absolute maximum
74HC595 shift register write (ESP32 #1)
esp32_1_traffic_controller.ino
void shiftWrite16(uint16_t data) {
    if (data == srCurrentState) return;   // skip if unchanged
    srCurrentState = data;
    digitalWrite(PIN_RCLK, LOW);
    delayMicroseconds(1);                 // tsetup — critical!
    shiftOut(SER, SRCLK, MSBFIRST, (uint8_t)(data >> 8));   // Chip B first!
    shiftOut(SER, SRCLK, MSBFIRST, (uint8_t)(data & 0xFF)); // Chip A second
    delayMicroseconds(1);
    digitalWrite(PIN_RCLK, HIGH);
    delayMicroseconds(1);
}

// Signal states (bitmasks):
// ALL RED      = 0x000F  (bits 0-3)
// NORTH GREEN  = 0x010E  (bit 8 + bits 1,2,3)
// SOUTH GREEN  = 0x020D  (bit 9 + bits 0,2,3)
Hardware Pin Mapping
ESP32 #1 — Traffic Light Controller
GPIO	Direction	Connected To	Notes
23	OUT	74HC595 SER	Chip A serial data input
18	OUT	74HC595 SRCLK	Shared to both chips
19	OUT	74HC5
Technologies & Dependencies

Python stack

ultralytics ≥8.0 — YOLOv8 inference
opencv-python — camera capture + overlay
pyserial — ESP32 serial communication
requests — ThingSpeak HTTP upload
threading — non-blocking upload daemon

Arduino / ESP32 stack

LiquidCrystal_I2C (Frank de Brabander)
esp_now.h + WiFi.h (built-in)
Wire.h — I²C for LCD
esp32 arduino core v2.x
74HC595 — 16-bit shift register chain
