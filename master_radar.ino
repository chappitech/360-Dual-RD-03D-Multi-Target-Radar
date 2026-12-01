#include <WiFi.h>
#include <WebServer.h>
#include <WiFiUdp.h>
#include <HardwareSerial.h>
#include <math.h>

// Home Wi-Fi Credentials (2.4GHz only)
const char* ssid = "";
const char* password = "";

// Hotspot Credentials (Must match Slave N16R8, password >= 8 chars)
const char* ap_ssid = "create ssid";
const char* ap_pass = "create password";

// Locked UART Pins for Physical D2 (GPIO 3) and D3 (GPIO 4)
#define RADAR_RX_PIN 3  // Physical D2 <- RD-03D TX
#define RADAR_TX_PIN 4  // Physical D3 -> RD-03D RX
#define RADAR_BAUD   256000

#define UDP_PORT     4210
#define MAX_TARGETS  3
#define FRAME_SIZE   30

WebServer server(80);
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

Target topTargets[MAX_TARGETS];
Target botTargets[MAX_TARGETS];
unsigned long lastBotUpdate = 0;

uint8_t rxBuffer[FRAME_SIZE];
int rxIndex = 0;
unsigned long lastPrint = 0;
uint32_t uartByteCount = 0;
uint32_t validFrameCount = 0;

// RD-03D Protocol Commands
const uint8_t CMD_ENABLE_CONFIG[]  = { 0xFD, 0xFC, 0xFB, 0xFA, 0x04, 0x00, 0xFF, 0x00, 0x01, 0x00, 0x04, 0x03, 0x02, 0x01 };
const uint8_t CMD_MULTI_TARGET[]   = { 0xFD, 0xFC, 0xFB, 0xFA, 0x02, 0x00, 0x90, 0x00, 0x04, 0x03, 0x02, 0x01 };
const uint8_t CMD_DISABLE_CONFIG[] = { 0xFD, 0xFC, 0xFB, 0xFA, 0x02, 0x00, 0xFE, 0x00, 0x04, 0x03, 0x02, 0x01 };

const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>360° Dual RD-03D Radar</title>
  <style>
    body { background: #0b0f14; color: #00ff88; font-family: monospace; text-align: center; margin: 0; padding: 15px; }
    canvas { background: #05080b; border: 1px solid #00ff8844; border-radius: 8px; max-width: 100%; }
    .stats { margin-top: 8px; font-size: 13px; color: #88ccaa; min-height: 18px; }
    .bot-stats { color: #66b3ff; }
    .controls { margin-top: 10px; display: flex; justify-content: center; align-items: center; gap: 10px; flex-wrap: wrap; }
    button { background: #00ff8822; color: #00ff88; border: 1px solid #00ff8866; padding: 6px 14px; border-radius: 4px; cursor: pointer; font-family: monospace; }
    button:hover { background: #00ff8844; }
    label { font-size: 13px; color: #88ccaa; display: flex; align-items: center; gap: 6px; }
    input[type=range] { accent-color: #00ff88; cursor: pointer; }
  </style>
</head>
<body>
  <h2>360° Dual RD-03D Multi-Target Radar</h2>
  <canvas id="radar" width="660" height="660"></canvas>
  <div class="stats" id="topInfo">Top Radar: Initializing...</div>
  <div class="stats bot-stats" id="botInfo">Bottom Radar: Waiting for N16R8...</div>
  <div class="controls">
    <button onclick="mirrorX = !mirrorX">Flip Left / Right</button>
    <button onclick="clearTrails()">Clear Trails</button>
    <button id="rangeBtn" onclick="toggleRange()">Scale: 8m</button>
    <label>Glide Smoothness:
      <input type="range" id="smoothSlider" min="4" max="22" value="11">
    </label>
  </div>

  <script>
    const canvas = document.getElementById('radar');
    const ctx = canvas.getContext('2d');
    const smoothSlider = document.getElementById('smoothSlider');
    const rangeBtn = document.getElementById('rangeBtn');
    let maxRange = 8000;
    let mirrorX = false;
    let lastFrameTime = performance.now();

    function toggleRange() {
      maxRange = (maxRange === 8000) ? 10000 : 8000;
      rangeBtn.innerText = `Scale: ${maxRange / 1000}m`;
    }

    const topColors = ['#ff3355', '#ff9900', '#ffee00'];
    const botColors = ['#00ddff', '#aa66ff', '#00ffaa'];

    const createTrackers = () => Array.from({length: 3}, () => ({
      active: false, x: 0, y: 0, tx: 0, ty: 0, vx: 0, vy: 0, speed: 0, dist: 0, lastUpdate: 0
    }));

    const topSmooth = createTrackers();
    const botSmooth = createTrackers();
    let topTrails = [[], [], []];
    let botTrails = [[], [], []];

    function clearTrails() {
      topTrails = [[], [], []];
      botTrails = [[], [], []];
    }

    function drawGrid() {
      ctx.clearRect(0, 0, canvas.width, canvas.height);
      const cx = canvas.width / 2;
      const cy = canvas.height / 2;
      const scale = (canvas.width / 2 - 28) / maxRange;

      ctx.strokeStyle = '#00ff8828';
      ctx.fillStyle = '#00ff8866';
      ctx.font = '11px monospace';
      ctx.lineWidth = 1;

      const step = 2000;
      for (let r = step; r <= maxRange; r += step) {
        ctx.beginPath();
        ctx.arc(cx, cy, r * scale, 0, Math.PI * 2);
        ctx.stroke();
        ctx.fillText(`${(r/1000).toFixed(0)}m`, cx + 4, cy - (r * scale) + 12);
      }

      for (let deg = 0; deg < 360; deg += 30) {
        const rad = (deg - 90) * Math.PI / 180;
        ctx.beginPath();
        ctx.moveTo(cx, cy);
        ctx.lineTo(cx + Math.cos(rad) * maxRange * scale, cy + Math.sin(rad) * maxRange * scale);
        ctx.stroke();
      }

      ctx.strokeStyle = '#ffffff33';
      ctx.setLineDash([6, 6]);
      ctx.beginPath();
      ctx.moveTo(20, cy);
      ctx.lineTo(canvas.width - 20, cy);
      ctx.stroke();
      ctx.setLineDash([]);
    }

    function drawTargetGroup(smoothArr, trailsArr, colors, prefix, isBottom, dt, alpha, cx, cy, scale) {
      let statusText = [];

      smoothArr.forEach((t, i) => {
        if (!t.active) return;

        t.tx += t.vx * dt * 0.55;
        t.ty += t.vy * dt * 0.55;
        t.x += (t.tx - t.x) * alpha;
        t.y += (t.ty - t.y) * alpha;

        let worldX = isBottom ? -t.x : t.x;
        let worldY = isBottom ? -t.y : t.y;
        if (mirrorX) worldX = -worldX;

        const px = cx + (worldX * scale);
        const py = cy - (worldY * scale);

        const lastPt = trailsArr[i][trailsArr[i].length - 1];
        if (!lastPt || Math.hypot(worldX - lastPt.x, worldY - lastPt.y) > 25) {
          trailsArr[i].push({ x: worldX, y: worldY });
          if (trailsArr[i].length > 45) trailsArr[i].shift();
        }

        if (trailsArr[i].length > 1) {
          ctx.strokeStyle = colors[i] + '55';
          ctx.lineWidth = 2;
          ctx.beginPath();
          trailsArr[i].forEach((pt, idx) => {
            const tx = cx + (pt.x * scale);
            const ty = cy - (pt.y * scale);
            if (idx === 0) ctx.moveTo(tx, ty);
            else ctx.lineTo(tx, ty);
          });
          ctx.stroke();
        }

        ctx.fillStyle = colors[i];
        ctx.beginPath();
        ctx.arc(px, py, 7, 0, Math.PI * 2);
        ctx.fill();

        ctx.fillStyle = '#ffffff';
        ctx.font = '12px monospace';
        ctx.fillText(`${prefix}${i+1}: ${(t.dist/1000).toFixed(2)}m`, px + 10, py + 4);

        statusText.push(`${prefix}${i+1}: (${Math.round(worldX)}, ${Math.round(worldY)}) ${(t.dist/1000).toFixed(2)}m ${t.speed}cm/s`);
      });

      return statusText;
    }

    function renderLoop(now) {
      const dt = Math.min((now - lastFrameTime) / 1000, 0.1);
      lastFrameTime = now;

      const responsiveness = 26 - parseFloat(smoothSlider.value);
      const alpha = 1 - Math.exp(-responsiveness * dt);

      drawGrid();
      const cx = canvas.width / 2;
      const cy = canvas.height / 2;
      const scale = (canvas.width / 2 - 28) / maxRange;

      const topStatus = drawTargetGroup(topSmooth, topTrails, topColors, 'T', false, dt, alpha, cx, cy, scale);
      const botStatus = drawTargetGroup(botSmooth, botTrails, botColors, 'B', true, dt, alpha, cx, cy, scale);

      document.getElementById('topInfo').innerText = topStatus.length ? 'TOP: ' + topStatus.join(' | ') : 'TOP: No targets';
      document.getElementById('botInfo').innerText = botStatus.length ? 'BOT: ' + botStatus.join(' | ') : 'BOT: No targets';
      requestAnimationFrame(renderLoop);
    }

    function updateTrackerArray(rawArr, smoothArr, trailsArr, now) {
      rawArr.forEach((d, i) => {
        const st = smoothArr[i];
        if (d.active) {
          if (!st.active) {
            st.x = d.x; st.y = d.y; st.vx = 0; st.vy = 0;
            st.lastUpdate = now;
            trailsArr[i] = [];
          } else if (d.x !== st.tx || d.y !== st.ty) {
            const actualDt = Math.max((now - st.lastUpdate) / 1000, 0.03);
            const rawVx = (d.x - st.tx) / actualDt;
            const rawVy = (d.y - st.ty) / actualDt;
            st.vx = Math.max(-2500, Math.min(2500, st.vx * 0.4 + rawVx * 0.6));
            st.vy = Math.max(-2500, Math.min(2500, st.vy * 0.4 + rawVy * 0.6));
            st.lastUpdate = now;
          }
          st.tx = d.x; st.ty = d.y;
          st.speed = d.speed; st.dist = d.dist;
          st.active = true;
        } else {
          st.active = false; st.vx = 0; st.vy = 0;
          trailsArr[i] = [];
        }
      });
    }

    async function pollRadar() {
      try {
        const res = await fetch('/data', { cache: 'no-store' });
        const payload = await res.json();
        const now = performance.now();

        updateTrackerArray(payload.top, topSmooth, topTrails, now);
        updateTrackerArray(payload.bot, botSmooth, botTrails, now);
      } catch (e) {}
      setTimeout(pollRadar, 45);
    }

    requestAnimationFrame(renderLoop);
    pollRadar();
  </script>
</body>
</html>
)rawliteral";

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
      if (topTargets[i].active && topTargets[i].missCount < 3) {
        topTargets[i].missCount++;
      } else {
        topTargets[i].active = false;
        topTargets[i].x = 0; topTargets[i].y = 0;
        topTargets[i].speed = 0; topTargets[i].dist = 0;
        topTargets[i].missCount = 0;
      }
      continue;
    }

    int16_t rawX = parseCoord(frame[offset], frame[offset + 1]);
    int16_t rawY = parseCoord(frame[offset + 2], frame[offset + 3]);
    int16_t speed = parseCoord(frame[offset + 4], frame[offset + 5]);

    if (!topTargets[i].active) {
      topTargets[i].fx = (float)rawX;
      topTargets[i].fy = (float)rawY;
    } else {
      topTargets[i].fx += ((float)rawX - topTargets[i].fx) * emaAlpha;
      topTargets[i].fy += ((float)rawY - topTargets[i].fy) * emaAlpha;
    }

    topTargets[i].x = (int16_t)lroundf(topTargets[i].fx);
    topTargets[i].y = (int16_t)lroundf(topTargets[i].fy);
    topTargets[i].speed = speed;
    topTargets[i].dist = (uint16_t)lroundf(hypotf(topTargets[i].fx, topTargets[i].fy));
    topTargets[i].missCount = 0;
    topTargets[i].active = true;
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

void readUdpBottom() {
  int packetSize = udp.parsePacket();
  while (packetSize > 0) {
    if (packetSize == sizeof(RadarUdpPayload)) {
      RadarUdpPayload payload;
      udp.read((uint8_t*)&payload, sizeof(RadarUdpPayload));

      if (payload.magic == 0x52443336) {
        for (int i = 0; i < MAX_TARGETS; i++) {
          botTargets[i].active = (payload.targets[i].active == 1);
          botTargets[i].x = payload.targets[i].x;
          botTargets[i].y = payload.targets[i].y;
          botTargets[i].speed = payload.targets[i].speed;
          botTargets[i].dist = payload.targets[i].dist;
        }
        lastBotUpdate = millis();
      }
    } else {
      udp.flush();
    }
    packetSize = udp.parsePacket();
  }
}

String serializeTargets(Target* arr) {
  String json = "[";
  for (int i = 0; i < MAX_TARGETS; i++) {
    json += "{\"active\":" + String(arr[i].active ? "true" : "false");
    json += ",\"x\":" + String(arr[i].x);
    json += ",\"y\":" + String(arr[i].y);
    json += ",\"speed\":" + String(arr[i].speed);
    json += ",\"dist\":" + String(arr[i].dist) + "}";
    if (i < MAX_TARGETS - 1) json += ",";
  }
  json += "]";
  return json;
}

void handleRoot() {
  server.send_P(200, "text/html", INDEX_HTML);
}

void handleData() {
  if (millis() - lastBotUpdate > 850) {
    for (int i = 0; i < MAX_TARGETS; i++) botTargets[i].active = false;
  }
  String json = "{\"top\":" + serializeTargets(topTargets) + ",\"bot\":" + serializeTargets(botTargets) + "}";
  server.send(200, "application/json", json);
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial1.setRxBufferSize(1024);
  Serial1.begin(RADAR_BAUD, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
  delay(300);
  sendMultiTargetCmd();

  WiFi.mode(WIFI_AP_STA);
  WiFi.setSleep(false);
  WiFi.softAP(ap_ssid, ap_pass);

  if (strlen(ssid) > 0 && strcmp(ssid, "Enter SSID") != 0) {
    WiFi.begin(ssid, password);
    int attempts = 0;
    while (WiFi.status() != WL_CONNECTED && attempts < 20) {
      delay(500);
      attempts++;
    }
  }

  udp.begin(UDP_PORT);

  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.begin();
}

void loop() {
  readRadar();
  readUdpBottom();
  server.handleClient();

  if (millis() - lastPrint > 2000) {
    lastPrint = millis();
    if (uartByteCount > 0 && validFrameCount == 0) sendMultiTargetCmd();
    uartByteCount = 0;
    validFrameCount = 0;
  }
}
