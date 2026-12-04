# SpineSense — Renesas BGK-RA6E2 3-MPU 29-Joint Spine Tracker

Real-time **50 Hz**, **29-joint 3D spine posture monitor** powered by a **Renesas BGK-RA6E2** MCU, **3 independent MPU-6050 / MPU-6500 IMUs**, an **SG90 slouch-alert servo**, and a Three.js WebSocket 3D viewer.

---

## Hardware Pin Connections (BGK-RA6E2 Arduino Headers)

All 3 MPU modules can leave **`AD0` → `GND` (or unconnected, `0x68`)**.

### 1. Sensor & Servo Signal Connections (Right Header)

| Device | Spine Position | Wire / Pin | BGK-RA6E2 Header Pin | Arduino Label | MCU Port |
|---|---|---|---|---|---|
| **MPU1** | Lower Lumbar (`L5`) | `SCL` | **Pin 32** | **`D15`** | `P100` (`SCL0`) |
| **MPU1** | Lower Lumbar (`L5`) | `SDA` | **Pin 31** | **`D14`** | `P101` (`SDA0`) |
| **MPU2** | Mid Thoracic (`T7`) | `SCL` | **Pin 15** | **`D0`** | `P410` (`SCL0`) |
| **MPU2** | Mid Thoracic (`T7`) | `SDA` | **Pin 16** | **`D1`** | `P411` (`SDA0`) |
| **MPU3** | Upper Cervical (`C7`) | `SCL` | **Pin 17** | **`D2`** | `P105` (`SW-I2C`) |
| **MPU3** | Upper Cervical (`C7`) | `SDA` | **Pin 18** | **`D3`** | `P408` (`SW-I2C`) |
| **SG90 Servo** | Slouch Alert Motor | **Orange / Yellow** *(PWM)* | **Pin 25** | **`D10`** | `P301` (`50 Hz PWM`) |

### 2. Power & Ground Connections (Left Power Header & Right Header)

| Rail | BGK-RA6E2 Header Pin | Connect To |
|---|---|---|
| **`3V3`** | **Left Header, Pin 11** | `VCC` of **MPU1**, **MPU2**, and **MPU3** |
| **`5V`** | **Left Header, Pin 10** | **SG90 Servo Red wire (`+5V`)** |
| **`GND`** | **Left Header, Pin 8 or Pin 9** *(or Right Header, Pin 29)* | `GND` of **MPU1**, **MPU2**, **MPU3**, and **SG90 Brown/Black wire** |

> **Onboard Status Indicator:** **`LED2`** (`P112`) mirrors the slouch alert — **OFF** when upright, **ON** when slouching > 10 seconds while the SG90 sweeps back and forth (`~0° ↔ 180°`).

---

## Quick Start (One-Click Flash & Run on Windows)

### Prerequisites (One-Time Setup on a New PC)
1. **Python 3.10+** — https://www.python.org/downloads/ *(tick **"Add python.exe to PATH"** during install)*.
2. **SEGGER J-Link Software Pack** — https://www.segger.com/downloads/jlink/
3. Connect the **BGK-RA6E2** board via USB (J-Link OB port).

### Flash & Launch in One Click
Double-click **`flash_and_run.bat`** (or run it from Command Prompt / PowerShell):

```bat
flash_and_run.bat
```

It automatically:
1. Flashes the prebuilt firmware ([sci_i2c_master_ek_ra6e2_ep.hex](e2studio/Debug/sci_i2c_master_ek_ra6e2_ep.hex)) to the BGK-RA6E2 over SWD.
2. Creates `.venv` and installs Python packages (`numpy`, `websockets`, `pyserial`) on the first run.
3. Opens **http://localhost:8080/viewer.html** in your browser and starts `run.py --rtt`.

*(If the board is already flashed and you only want to start the viewer, run `flash_and_run.bat --no-flash`.)*

---

## Using the 3D Spine Viewer & Servo Alert

1. Place/wear the 3 MPUs in your **upright neutral posture**.
2. Click **Calibrate Neutral** in http://localhost:8080/viewer.html.
3. Stationary **ZUPT + gyro bias estimation** keeps the 3D spine steady with zero drift when still.
4. If any sensor (`MPU1`, `MPU2`, or `MPU3`) tilts **`>= 20°`** continuously for **10 seconds**, `LED2` turns **ON** and the **SG90 servo** (`D10` / `P301`) sweeps repeatedly **`~0° ↔ 180°`** (`600 µs ↔ 2400 µs`, every `0.4 s`) until you return upright (`< 15°` for `1.2 s`) or click **Calibrate Neutral**.

---

## Manual / Developer Commands

- **Run simulation (without hardware):**
  ```powershell
  cd spine_viewer
  python run.py --sim
  ```
- **Run unit & drift/slouch regression tests:**
  ```powershell
  cd spine_viewer
  python test_pipeline.py
  ```
- **Firmware source:** [e2studio/src/sci_i2c_ep.c](e2studio/src/sci_i2c_ep.c) and [e2studio/src/sci_i2c_ep.h](e2studio/src/sci_i2c_ep.h)
