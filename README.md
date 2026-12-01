# 360° Dual RD-03D Multi-Target Radar

A real-time, 360-degree mmWave radar tracking system powered by two ESP32-S3 boards and two Ai-Thinker RD-03D sensors. By mounting two sensors back-to-back, the system stitches both fields of view into a single, smooth 360° web-based radar display capable of tracking up to 6 targets simultaneously (3 per sensor).

## Features
* **Full 360° Coverage:** Combines a Top (Master) and Bottom (Slave) RD-03D sensor into one unified polar plot.
* **Multi-Target Tracking:** Tracks up to 3 targets per radar with X/Y coordinates, distance, and velocity (`cm/s`).
* **Live Web Interface:** Hosted directly on the Master ESP32-S3 with adjustable range scales (`8m` / `10m`), motion trails, X-axis mirroring, and glide smoothing.
* **Standalone or Home Wi-Fi Mode:** Operates via its own local hotspot (`Radar360_Net`) and can optionally connect to your existing 2.4GHz home network.

---

## Hardware & Wiring

### Components Needed
* 2x **ESP32-S3** Development Boards (e.g., ESP32-S3-DevKitC-1 / N16R8)
* 2x **Ai-Thinker RD-03D** 24GHz mmWave Radar Modules

### Pinout Connections

#### 1. Top Radar (Master — `radar_360_net.ino`)

| RD-03D Pin | ESP32-S3 Pin | Notes |
| :--- | :--- | :--- |
| **VCC** | `5V` | Do not use 3.3V |
| **GND** | `GND` | Common ground |
| **TX** | `GPIO 3` (Physical D2) | Radar TX \(\rightarrow\) ESP32 RX |
| **RX** | `GPIO 4` (Physical D3) | Radar RX \(\leftarrow\) ESP32 TX |

#### 2. Bottom Radar (Slave — `N16R8_radar_slave.ino`)

| RD-03D Pin | ESP32-S3 N16R8 Pin | Notes |
| :--- | :--- | :--- |
| **VCC** | `5V` | Expansion board 5V pin |
| **GND** | `GND` | Common ground |
| **TX** | `GPIO 18` | Radar TX \(\rightarrow\) ESP32 RX |
| **RX** | `GPIO 17` | Radar RX \(\leftarrow\) ESP32 TX |

---

## Setup & Installation

### 1. Configure Wi-Fi Credentials
Before uploading, you can customize the network settings at the top of the `.ino` files:

* **Customizing the Radar Hotspot (Optional):**
  By default, the Master creates a Wi-Fi network named `Radar360_Net` with the password `radar1234`. If you change these values, **you must update them in both files** so the Slave can connect to the Master:
  ```cpp
  const char* ap_ssid = "Radar360_Net"; // Must match in both sketches
  const char* ap_pass = "radar1234";    // Must be at least 8 characters
  ```

* **Connecting to Home Wi-Fi (Optional):**
  In `radar_360_net.ino`, you can add your 2.4GHz router credentials to access the radar UI from your local network. Leave them blank (`""`) to use hotspot-only mode.
  ```cpp
  const char* ssid = "YOUR_2.4GHZ_WIFI";
  const char* password = "YOUR_WIFI_PASSWORD";
  ```

### 2. Flash the Boards
1. Open **Arduino IDE** and select **ESP32S3 Dev Module** under *Tools > Board*.
2. Upload `radar_360_net.ino` to the **Master** ESP32-S3.
3. Upload `N16R8_radar_slave.ino` to the **Slave** ESP32-S3.

---

## Usage
1. Power on both ESP32-S3 boards (mount the two RD-03D sensors facing opposite directions, 180° apart).
2. On your phone or computer, connect to the Wi-Fi network **`create an SSID`** (password: `create a password`).
3. Open a web browser and navigate to:
   ```text
   http://192.168.4.1
   ```
   *(If you configured Home Wi-Fi, you can also check the Serial Monitor at `115200` baud or your router's client list to access it via its local IP address).*

---

## Troubleshooting
* **Bottom Radar says "Waiting for N16R8...":** Make sure `ap_ssid` and `ap_pass` match identically in both sketches, and verify the Slave is powered on within Wi-Fi range of the Master.
* **No Targets Detected:** Ensure the RD-03D modules are powered via the **5V** pin (`3.3V` is often insufficient for the sensor) and that TX/RX wires are crossed (`TX` $\rightarrow$ `RX`).
