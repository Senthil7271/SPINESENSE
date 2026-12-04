# BGK-RA6E2 3-MPU 29-Joint 3D Spine Tracker

Ported from the ESP32/TCA9548A architecture to the **Renesas BGK-RA6E2** board with **3 independent MPU-6050 / MPU-6500 IMUs** streaming at 50 Hz over SEGGER RTT into a Python Mahony fusion + 29-joint forward kinematics pipeline and Three.js 3D viewer.

## Hardware Mapping (BGK-RA6E2 Arduino Headers)

| Sensor / Actuator | Spine Location | Header Pin # | BGK-RA6E2 Label / Port | Peripheral | Joint Anchor |
|---|---|---|---|---|---|
| **MPU1** | Lower Lumbar / Pelvis | **Pin 32 / Pin 31** | `D15` (`P100` SCL) / `D14` (`P101` SDA) | `SW-I2C` | Joint 5 (`L5`) |
| **MPU2** | Mid-Thoracic | **Pin 17 / Pin 18** | `D2` (`P105` SCL) / `D3` (`P408` SDA) | `SW-I2C` | Joint 15 (`T7`) |
| **MPU3** | Upper Thoracic / C7 | **Pin 27 / Pin 26** | `D12` (`P110` SCL9) / `D11` (`P109` SDA9) | `SCI9` | Joint 22 (`C7`) |
| **DA14531 BLE** (`moto123`) | Mobile Phone Stream | **`PMOD2` Header** | `P411` (`PMOD2-2 TXD0`) / `P410` (`PMOD2-3 RXD0`) | `SCI0 UART` | Streams `$SP,...` to Android PWA |
| **SG90 Servo Motor** | Slouch Alert Actuator | **Pin 25** | `D10` (`P301` 50 Hz PWM) + `LED2` (`P112` mirror) | `IOPORT + DWT` | `600 µs` (`0°`) idle → repeated `600↔2400 µs` (`~0°↔180°`) after >10s slouch |

All 3 sensors can keep `AD0 = LOW` (`0x68`), and `0x69` / `WHO_AM_I = 0x68, 0x70, 0x71` are auto-detected.

### SG90 Servo Wiring (`D10` / `P301`)

- **Orange / Yellow wire (PWM Signal)** → **`D10` (`P301`, Right header Pin 25)** *(connect directly — no MOSFET needed)*
- **Red wire (`+5V` Power)** → **`5V` (Left header Pin 10)**
- **Brown / Black wire (`GND`)** → **`GND` (Left header Pin 8/9 or Right header Pin 29)**
- **MPUs Power:** `VCC` → **`3V3` (Left header Pin 11)**, `GND` → **`GND` (Pin 8/9/29)**
- **Trigger Behavior:** Emits steady `50 Hz` (`20 ms`) servo PWM on `D10`: **`600 µs` (`~0°` rest)** while idle, switching to repeated **`600 µs ↔ 2400 µs` (`~0° ↔ 180°` sweep every 0.4 s)** and turning `LED2` **ON** if slouch (`>= 20°`) lasts continuously **> 10 seconds** (returns to rest when upright `< 15°` for `1.2 s`).

## 29-Joint Spine Model

Indices `0..28` (`29` joints):
`Coccyx` → `S3, S2, S1` → `L5..L1` → `T12..T1` → `C7..C1` → `Occiput`

- **Fusion & Drift Lock:** Per-sensor quaternion Mahony filter (`kp = 2.5, ki = 0.05`) with online gyro bias estimation (`±25 °/s`) and standstill ZUPT so stationary sensors never drift or bend continuously.
- **Calibration:** Neutral posture captures `q_cal[i]` and computes `q_rel[i] = q_cal[i]^-1 * q[i]`.
- **Twist drift rejection:** Swing-twist decomposition around `+Y` with a 15 s high-pass filter on relative twist.
- **Forward Kinematics (`_fk`):** SLERP orientation interpolation between `L5`, `T7`, and `C7` across all 29 joints scaled by subject height (`0.42 * height_m`).

## Run

1. Verify core math & 29-joint pipeline:
   ```powershell
   & "C:\Users\linga\Downloads\renesas_fpga\SpineSense\.venv\Scripts\python.exe" test_pipeline.py
   ```
2. Test in simulation (without hardware):
   ```powershell
   & "C:\Users\linga\Downloads\renesas_fpga\SpineSense\.venv\Scripts\python.exe" run.py --sim
   ```
   Then open `http://localhost:8080/viewer.html`.
3. Run live with BGK-RA6E2 over USB (after flashing the 50 Hz firmware):
   ```powershell
   & "C:\Users\linga\Downloads\renesas_fpga\SpineSense\.venv\Scripts\python.exe" run.py --rtt --height 1.75
   ```
   Then open `http://localhost:8080/viewer.html`, sit upright in neutral posture, and click **Calibrate Neutral**.
