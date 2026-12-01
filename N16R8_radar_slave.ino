#include <WiFi.h>
#include <HTTPClient.h>
#include <HardwareSerial.h>
#include <math.h>

// ==========================================
// BOTTOM RADAR (SLAVE) - ESP32-S3 N16R8
// Connects to Master Radar360_Net
// ==========================================

const char* ap_ssid = "enter SSID created";
const char* ap_pass = "password";

// Built safely so copy-paste never truncates the URL
String getMasterUrl() {
  return String("http://") + "192.168.4.1" + "/update_bottom";
}

// UART Pins on ESP32-S3 N16R8 Expansion Board
// Power RD-03D VCC from Expansion Board 5V pin
#define RADAR_RX_PIN 18  // Connect to RD-03D TX
#define RADAR_TX_PIN 17  // Connect to RD-03D RX
#define RADAR_BAUD   256000

#define MAX_TARGETS  3
#define FRAME_SIZE   30

struct Target {
  float fx = 0.0f;
  float fy = 0.0f;
  int16_t x = 0;
  int16_t y = 0;
  int16_t speed = 0;
  uint16_t dist = 0;
  uint8_t missCount = 0;
  bool active = false;
};

Target botTargets[3];
uint8_t rxBuffer[30];
int rxIndex = 0;

uint32_t uartByteCount = 0;
uint32_t validFrameCount = 0;
unsigned long lastPostTime = 0;
unsigned long lastPrintTime = 0;
int lastHttpCode = -99;

// Official 3-Step RD-03D Multi-Target Protocol Commands (Matches Master)
const uint8_t CMD_ENABLE_CONFIG[]  = { 0xFD, 0xFC, 0xFB, 0xFA, 0x04, 0x00, 0xFF, 0x00, 0x01, 0x00, 0x04, 0x03, 0x02, 0x01 };
const uint8_t CMD_MULTI_TARGET[]   = { 0xFD, 0xFC, 0xFB, 0xFA, 0x02, 0x00, 0x90, 0x00, 0x04, 0x03, 0x02, 0x01 };
const uint8_t CMD_DISABLE_CONFIG[] = { 0xFD, 0xFC, 0xFB, 0xFA, 0x02, 0x00, 0xFE, 0x00, 0x04, 0x03, 0x02, 0x01 };

int16_t parseCoord(uint8_t low, uint8_t high) {
  uint16_t raw = (uint16_t)low | ((uint16_t)high << 8);
  int16_t magnitude = (int16_t)(raw & 0x7FFF);
  return (raw & 0x8000) ? magnitude : -magnitude;
}

void sendMultiTargetCmd() {
  Serial1.write(CMD_ENABLE_CONFIG, sizeof(CMD_ENABLE_CONFIG));
  Serial1.flush(); delay(50);
  Serial1.write(CMD_MULTI_TARGET, sizeof(CMD_MULTI_TARGET));
  Serial1.flush(); delay(50);
  Serial1.write(CMD_DISABLE_CONFIG, sizeof(CMD_DISABLE_CONFIG));
  Serial1.flush();
}

void processFrame(const uint8_t* frame) {
  validFrameCount++;
  const float emaAlpha = 0.55f;

  for (int i = 0; i < MAX_TARGETS; i++) {
    int offset = 4 + (i * 8);
    bool isEmpty = true;
    for (int b = 0; b < 8; b++) {
      if (frame[offset + b] != 0) { isEmpty = false; break; }
    }

    if (isEmpty) {
      if (botTargets[i].active && botTargets[i].missCount < 3) {
        botTargets[i].missCount++;
      } else {
        botTargets[i].active = false;
        botTargets[i].x = 0; botTargets[i].y = 0;
        botTargets[i].speed = 0; botTargets[i].dist = 0;
        botTargets[i].missCount = 0;
      }
      continue;
    }

    int16_t rawX = parseCoord(frame[offset], frame[offset + 1]);
    int16_t rawY = parseCoord(frame[offset + 2], frame[offset + 3]);
    int16_t speed = parseCoord(frame[offset + 4], frame[offset + 5]);

    if (!botTargets[i].active) {
      botTargets[i].fx = (float)rawX;
      botTargets[i].fy = (float)rawY;
    } else {
      botTargets[i].fx += ((float)rawX - botTargets[i].fx) * emaAlpha;
      botTargets[i].fy += ((float)rawY - botTargets[i].fy) * emaAlpha;
    }

    botTargets[i].x = (int16_t)lroundf(botTargets[i].fx);
    botTargets[i].y = (int16_t)lroundf(botTargets[i].fy);
    botTargets[i].speed = speed;
    botTargets[i].dist = (uint16_t)lroundf(hypotf(botTargets[i].fx, botTargets[i].fy));
    botTargets[i].missCount = 0;
    botTargets[i].active = true;
  }
}

void readRadar() {
  while (Serial1.available()) {
    uint8_t b = Serial1.read();
    uartByteCount++;

    if (rxIndex == 0 && b != 0xAA) continue;
    if (rxIndex == 1 && b != 0xFF) { rxIndex = (b == 0xAA) ? 1 : 0; continue; }
    if (rxIndex == 2 && b != 0x03) { rxIndex = (b == 0xAA) ? 1 : 0; continue; }
    if (rxIndex == 3 && b != 0x00) { rxIndex = (b == 0xAA) ? 1 : 0; continue; }

    rxBuffer[rxIndex++] = b;
    if (rxIndex == FRAME_SIZE) {
      if (rxBuffer[FRAME_SIZE - 2] == 0x55 && rxBuffer[FRAME_SIZE - 1] == 0xCC) {
        processFrame(rxBuffer);
      }
      rxIndex = 0;
    }
  }
}

void sendToMaster() {
  if (WiFi.status() != WL_CONNECTED) {
    lastHttpCode = -99;
    return;
  }

  HTTPClient http;
  http.begin(getMasterUrl());
  http.setTimeout(250);
  http.addHeader("Content-Type", "application/x-www-form-urlencoded");

  String body = "";
  for (int i = 0; i < MAX_TARGETS; i++) {
    if (i > 0) body += "&";
    String p = "t" + String(i);
    body += p + "a=" + String(botTargets[i].active ? "1" : "0") + "&" +
            p + "x=" + String(botTargets[i].x) + "&" +
            p + "y=" + String(botTargets[i].y) + "&" +
            p + "s=" + String(botTargets[i].speed) + "&" +
            p + "d=" + String(botTargets[i].dist);
  }

  lastHttpCode = http.POST(body);
  http.end();
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("\n--- BOTTOM RADAR (N16R8) STARTING ---");
  Serial.print("Target URL: ");
  Serial.println(getMasterUrl());

  Serial1.setRxBufferSize(1024);
  Serial1.begin(RADAR_BAUD, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
  delay(300);
  sendMultiTargetCmd();

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_POWER_15dBm);
  WiFi.begin(ap_ssid, ap_pass);

  Serial.printf("Connecting to %s...\n", ap_ssid);
}

void loop() {
  readRadar();

  if (WiFi.status() != WL_CONNECTED) {
    static unsigned long lastRetry = 0;
    if (millis() - lastRetry > 5000) {
      lastRetry = millis();
      WiFi.disconnect();
      WiFi.begin(ap_ssid, ap_pass);
    }
  }

  if (millis() - lastPostTime >= 80) {
    lastPostTime = millis();
    sendToMaster();
  }

  if (millis() - lastPrintTime >= 2000) {
    lastPrintTime = millis();
    Serial.printf("WiFi:%d | IP:%s | HTTP:%d | Bytes:%u | Frames:%u\n",
                  WiFi.status(), WiFi.localIP().toString().c_str(), lastHttpCode, uartByteCount, validFrameCount);

    if (validFrameCount == 0) {
      sendMultiTargetCmd();
    }
    uartByteCount = 0;
    validFrameCount = 0;
  }
}
