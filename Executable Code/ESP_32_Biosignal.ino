/* =========================================================================
 * Project: Biosensors & Signal Processing - Live Pulse Monitor
 * Author: UNB Robotics Club
 * Workshop: Workshop 2
 * ========================================================================= */

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <WiFi.h>
#include <WebServer.h>
#include <NimBLEDevice.h>

// =========================================================================
// 🛠️ WORKSHOP ATTENDEES: DYNAMIC VARIABLES
// =========================================================================

// --- 1. Signal Processing ---
const int window_size = 8; 
const int max_intervals = 5; 

// --- 2. Initial Thresholds & Timers ---
const int detect_threshold = 2000;      
const int remove_threshold = 30000;     
const unsigned long cooldown_ms = 300; // Lowered to allow higher BPMs  
const unsigned long remove_delay_ms = 1200; 

// =========================================================================
// SYSTEM VARIABLES & HARDWARE SETUP
// =========================================================================

#define PULSE_PIN 34 
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1 

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

bool finger_present = false;
bool beat_active = false;
unsigned long remove_start = 0;
unsigned long last_beat_time = 0;

int samples[window_size] = {0};
int sample_index = 0;
int current_bpm = 0;

int intervals[max_intervals];
int interval_count = 0;

// Dynamic Tracking Variables
int signal_max = 0;
int signal_min = 65535;
int amplitude = 0;
int dynamic_threshold = 30000; 
unsigned long last_interval = 0; 

// Visuals & Waveform Data
const int wave_width = 128;
uint8_t wave[wave_width] = {0}; 
unsigned long last_loop_time = 0;

const unsigned char heart_bmp[] PROGMEM = {
  0b01100110,
  0b11111111,
  0b11111111,
  0b01111110,
  0b00111100,
  0b00011000
};

// WiFi & Web Server
const char* ssid = "UNB_Robotics_Pulse"; 
WebServer server(80);

const char* html_page = R"=====(
<!DOCTYPE html>
<html>
<head>
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>UNB Robotics Pulse Monitor</title>
  <style>
    body { background-color: #121212; color: #00ffcc; font-family: sans-serif; text-align: center; }
    canvas { background-color: #1e1e1e; border: 2px solid #333; border-radius: 10px; margin-top: 20px; width: 90%; max-width: 600px; }
    h1 { font-size: 2.5rem; margin-bottom: 0; }
    .status { font-size: 1.2rem; color: #888; }
  </style>
</head>
<body>
  <h1>Pulse: <span id="bpm">--</span> BPM</h1>
  <div class="status" id="status">Waiting for finger...</div>
  <canvas id="pulseGraph" width="600" height="200"></canvas>
  <script>
    const canvas = document.getElementById('pulseGraph');
    const ctx = canvas.getContext('2d');
    let dataPoints = new Array(100).fill(0);

    function drawGraph() {
      ctx.clearRect(0, 0, canvas.width, canvas.height);
      ctx.beginPath();
      ctx.strokeStyle = '#00ffcc';
      ctx.lineWidth = 2;
      for (let i = 0; i < dataPoints.length; i++) {
        let x = (i / 100) * canvas.width;
        let y = canvas.height - ((dataPoints[i] / 65535) * canvas.height);
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.stroke();
    }

    setInterval(() => {
      fetch('/data').then(res => res.json()).then(data => {
        document.getElementById('bpm').innerText = data.bpm > 0 ? data.bpm : "--";
        document.getElementById('status').innerText = data.finger ? "Tracking..." : "Finger Removed";
        dataPoints.push(data.raw);
        dataPoints.shift();
        drawGraph();
      });
    }, 50);
  </script>
</body>
</html>
)=====";

// NimBLE Setup
NimBLEServer *pServer = NULL;
NimBLECharacteristic *pHeartRateChar = NULL;
bool deviceConnected = false;
#define HEART_RATE_SERVICE_UUID        "180D"
#define HEART_RATE_MEASUREMENT_UUID    "2A37"

class MyServerCallbacks: public NimBLEServerCallbacks {
    void onConnect(NimBLEServer* pServer) { deviceConnected = true; }
    void onDisconnect(NimBLEServer* pServer) { deviceConnected = false; }
};

// =========================================================================
// MAIN SETUP FUNCTION
// =========================================================================
void setup() {
  Serial.begin(115200);
  
  if(!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println(F("SSD1306 allocation failed"));
    for(;;);
  }
  
  // Startup Animation
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(10, 20);
  display.println(F("UNB Robotics"));
  display.setCursor(10, 40);
  display.println(F("Biosensor Booting..."));
  display.display();
  delay(2000);

  // Initialize WiFi
  WiFi.softAP(ssid);
  
  server.on("/", []() { server.send(200, "text/html", html_page); });
  server.on("/data", []() {
    String json = "{\"raw\":" + String(samples[sample_index == 0 ? window_size - 1 : sample_index - 1]) + 
                  ",\"bpm\":" + String(current_bpm) + 
                  ",\"finger\":" + String(finger_present ? "true" : "false") + "}";
    server.send(200, "application/json", json);
  });
  server.begin();

  // Initialize NimBLE
  NimBLEDevice::init("UNB_Pulse");
  pServer = NimBLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());
  NimBLEService *pService = pServer->createService(HEART_RATE_SERVICE_UUID);
  pHeartRateChar = pService->createCharacteristic(HEART_RATE_MEASUREMENT_UUID, NIMBLE_PROPERTY::NOTIFY);
  pService->start();
  NimBLEAdvertising *pAdvertising = NimBLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(HEART_RATE_SERVICE_UUID);
  pAdvertising->start();
}

// =========================================================================
// MAIN LOOP FUNCTION
// =========================================================================
void loop() {
  unsigned long now = millis();

  if (now - last_loop_time >= 10) {
    last_loop_time = now;

    int raw = analogRead(PULSE_PIN) * 16; 

    // Moving Average Filter
    samples[sample_index] = raw;
    sample_index = (sample_index + 1) % window_size;
    long sum = 0;
    for(int i = 0; i < window_size; i++) sum += samples[i];
    int value = sum / window_size;

    // Shift waveform for OLED
    for (int i = 0; i < wave_width - 5; i++) wave[i] = wave[i + 1];
    wave[wave_width - 6] = map(value, signal_min, signal_max, 0, 40); 

    // --- Finger Detection ---
    if (!finger_present && value < detect_threshold) {
        finger_present = true;
        remove_start = 0; last_beat_time = 0; beat_active = false;
        interval_count = 0; current_bpm = 0; signal_max = value; signal_min = value;
    } 
    else if (finger_present) {
        if (value > remove_threshold) {
            if (remove_start == 0) remove_start = now;
            else if (now - remove_start >= remove_delay_ms) {
                finger_present = false;
            }
        } else remove_start = 0;
    }

    // --- Dynamic Thresholding & Peak Detection ---
    if (finger_present) {
        if (value > signal_max) signal_max = value;
        if (value < signal_min) signal_min = value;
        
        amplitude = signal_max - signal_min;
        dynamic_threshold = signal_min + (amplitude * 0.6);

        signal_max -= 10; 
        signal_min += 10; 

        if (!beat_active && value > dynamic_threshold) {
            if (now - last_beat_time > cooldown_ms) {
                if (last_beat_time != 0) {
                    last_interval = now - last_beat_time;
                    int bpm = 60000 / last_interval;

                    if (bpm >= 40 && bpm <= 200) {
                        if (interval_count < max_intervals) intervals[interval_count++] = last_interval;
                        else {
                            for (int i = 0; i < max_intervals - 1; i++) intervals[i] = intervals[i + 1];
                            intervals[max_intervals - 1] = last_interval;
                        }

                        long interval_sum = 0;
                        for (int i = 0; i < interval_count; i++) interval_sum += intervals[i];
                        current_bpm = 60000 / (interval_sum / interval_count);

                        Serial.print("BPM:"); Serial.println(current_bpm);

                        if (deviceConnected) {
                          uint8_t hr_data[2] = {0, (uint8_t)current_bpm};
                          pHeartRateChar->setValue(hr_data, 2);
                          pHeartRateChar->notify();
                        }
                    }
                }
                last_beat_time = now;
                beat_active = true;
            }
        } else if (beat_active && value < (dynamic_threshold - (amplitude * 0.2))) {
            beat_active = false;
        }
    }

    // =========================================================================
    // OLED RENDERING
    // =========================================================================
    display.clearDisplay();
    
    if (finger_present) {
      display.drawLine(0, 20, 128, 20, SSD1306_WHITE);

      for (int i = 0; i < wave_width - 6; i++) {
        int y1 = constrain(63 - wave[i], 22, 63);
        int y2 = constrain(63 - wave[i + 1], 22, 63);
        display.drawLine(i, y1, i + 1, y2, SSD1306_WHITE);
      }

      int bar_height = map(constrain(amplitude, 0, 10000), 0, 10000, 0, 40);
      display.drawRect(123, 22, 5, 41, SSD1306_WHITE); 
      display.fillRect(123, 63 - bar_height, 5, bar_height, SSD1306_WHITE); 

      display.setTextSize(2);
      display.setCursor(20, 0);
      display.print(current_bpm);

      display.setTextSize(1);
      display.setCursor(75, 0);
      display.print("IBI:");
      display.setCursor(75, 10);
      display.print(last_interval);
      display.print("ms");

      if (beat_active) display.drawBitmap(2, 2, heart_bmp, 8, 6, SSD1306_WHITE);

    } else {
      display.setTextSize(1);
      display.setCursor(5, 20);
      display.print("Awaiting Signal...");
      display.drawRect(0, 0, 128, 64, SSD1306_WHITE); 
    }
    
    display.display();
  }

  server.handleClient();
}