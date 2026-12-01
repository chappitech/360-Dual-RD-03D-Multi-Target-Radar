#include <WiFi.h>
#include <WiFiUdp.h>
#include <HardwareSerial.h>
#include <math.h>

// ==========================================
// BOTTOM RADAR (SLAVE) - ESP32-S3 N16R8
// Connects to Master chappi_tech-RADAR via UDP
// ==========================================

const char* ap_ssid = "enter master ssid";
const char* ap_pass = "enter master password";

const char* master_ip = "192.168.4.1";
#define UDP_PORT       4210

// UART Pins on ESP32-S3 N16R8 Expansion Board
// Power RD-03D VCC from Expansion Board 5V pin
#define RADAR_RX_PIN 18  // Connect to RD-03D TX
#define RADAR_TX_PIN 17  // Connect to RD-03D RX
#define RADAR_BAUD   256000

#define MAX_TARGETS  3
#define FRAME_SIZE   30

WiFiUDP udp;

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

// Packed struct matching Master ESP32-S3 exactly
struct __attribute__((packed)) TargetPacket {
  uint8_t active;
  int16_t x;
  int16_t y;
  int16_t speed;
  uint16_t dist;
};

struct __attribute__((packed)) RadarUdpPayload {
  uint32_t magic; // 0x52443336 ("RD36")
  TargetPacket targets[MAX_TARGETS];
};

Target botTargets[MAX_TARGETS];
uint8_t rxBuffer[FRAME_SIZE];
int rxIndex = 0;

uint32_t uartByteCount = 0;
uint32_t validFrameCount = 0;
uint32_t udpSentCount = 0;
unsigned long lastSendTime = 0;
unsigned long lastPrintTime = 0;

// Official 3-Step RD-03D Multi-Target Protocol Commands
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

void sendToMasterUdp() {
  if (WiFi.status() != WL_CONNECTED) return;

  RadarUdpPayload payload;
  payload.magic = 0x52443336;

  for (int i = 0; i < MAX_TARGETS; i++) {
    payload.targets[i].active = botTargets[i].active ? 1 : 0;
    payload.targets[i].x      = botTargets[i].x;
    payload.targets[i].y      = botTargets[i].y;
    payload.targets[i].speed  = botTargets[i].speed;
    payload.targets[i].dist   = botTargets[i].dist;
  }

  udp.beginPacket(master_ip, UDP_PORT);
  udp.write((uint8_t*)&payload, sizeof(RadarUdpPayload));
  if (udp.endPacket() == 1) {
    udpSentCount++;
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("\n--- BOTTOM RADAR (N16R8 UDP) STARTING ---");

  Serial1.setRxBufferSize(1024);
  Serial1.begin(RADAR_BAUD, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
  delay(300);
  sendMultiTargetCmd();

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_POWER_15dBm);
  WiFi.begin(ap_ssid, ap_pass);

  udp.begin(UDP_PORT);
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

  // Push non-blocking UDP packet every 35ms (~28 Hz)
  if (millis() - lastSendTime >= 35) {
    lastSendTime = millis();
    sendToMasterUdp();
  }

  if (millis() - lastPrintTime >= 2000) {
    lastPrintTime = millis();
    Serial.printf("WiFi:%d | IP:%s | UDP_Pkts:%u | Bytes:%u | Frames:%u\n",
                  WiFi.status(), WiFi.localIP().toString().c_str(), udpSentCount, uartByteCount, validFrameCount);

    if (validFrameCount == 0) {
      sendMultiTargetCmd();
    }
    udpSentCount = 0;
    uartByteCount = 0;
    validFrameCount = 0;
  }
}
