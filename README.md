# Custom ESP32/Arduino nano Dual-MCU Automotive Telemetry Dashboard, Smart Alternator Regulator, Push Start System

A production-grade, real-time vehicle telemetry display, software-defined alternator regulator, and smart keyless push-to-start system. This project uses a dual-microcontroller architecture connected via **CAN Bus** to safely monitor engine status, display telemetry on composite video screens, implement a closed-loop CV/CC (Constant Voltage / Constant Current) alternator field regulator tailored for a LiFePO4 start battery, and replace the mechanical ignition lock.

---

## 🛠️ System Architecture

The project is split into two physical microcontrollers:

### 1. Front MCU (Engine Bay Controller - Arduino Nano / ATmega328P)

Located in the engine bay and **powered from Terminal 15 (POS2 / Ignition)**, this controller is active **only in POS2 (`STATE_IGNITION`) and driving/engine states (`STATE_CRANKING`, `STATE_RUNNING`, `STATE_AUTO_STOP`)** — it remains completely unpowered in `SLEEP`, `STANDBY`, and `ACC` (POS1). When powered, it handles raw engine sensor acquisition and primary safety-critical components:

- **RPM, Fuel Consumption & Speed Tracking:** High-frequency pulse counting via hardware interrupts.
- **Thermal Management:** Reads engine coolant temperature and monitors A/C state to dynamically control the electric radiator cooling fan using variable PWM duty cycles.
- **Custom DFCO (Deceleration Fuel Cut Off):** Cuts fuel during deceleration when RPM > 1350, speed >= 10 km/h, throttle closed, and engine warm.
- **Failsafe System:** Features a hardware watchdog timer (`avr/wdt.h`), regulator failsafe hysteresis (preventing relay chatter), and heartbeat frame monitoring from the display unit. If communication is lost, it cuts field voltage to the regulator for safety.
- **CAN Broadcast:** Broadcasts fully unpacked telemetry frames over a 500kbps CAN Bus (staggered >= 4ms): fast engine & motion (`0x02`: RPM, speed, DFCO, eco-cut, idle switch) at 50 Hz, manifold & barometric pressure (`0x05`: 0.01 PSI vacuum, 0.01 PSI baro, filtered MAP ADC, MAP fault) at 50 Hz, cumulative injector/speed counters (`0x04`) at 20 Hz, and thermal/auxiliary status (`0x06`: coolant temp ADC, oil level, A/C state, radiator fan PWM duty) at 10 Hz.

### 2. Display & Regulator MCU (Cabin Controller - ESP32)

Located in the vehicle cabin, this ESP32 manages the display, alternator regulation, and ignition keyless entry on separate FreeRTOS cores:

- **Composite Video Dash UI:** Renders a digital speedometer, digital speed readout, battery charge/discharge telemetry, fuel levels, fuel consumption, and warning systems directly to PAL/NTSC composite video outputs using the `ESP_8_BIT` composite library (leveraging the ESP32’s hardware DACs).
- **Advanced Fuel & Efficiency Telemetry:**
  - **Remaining Distance Range (`REM`):** Continuously calculates remaining driving range (km) based on remaining fuel and real-time average consumption (`avg_l_100km`).
- **Software-Defined Alternator Regulator (Core 0):** A high-priority FreeRTOS task running a closed-loop PID control loop. It samples alternator voltage and current through a high-precision ADS1115 ADC to dynamically drive the alternator field coil via 10-bit PWM. Implements seamless CV/CC regulation (targeting 13.6V max and a 20A current ceiling specifically to protect and optimize charging for a **BMS-less 4S LiFePO4 start battery** — there is no BMS charge-FET disconnect, so this regulator and its physical field safety relay are the sole OV/OC protection) with secondary physical relay emergency overrides for overcurrent/overvoltage protection.
- **Smart Keyless Push-to-Start:** Manages the ignition and engine start sequence via a non-blocking state machine driving 3 physical relays (ACC, IGN, Starter).
- **Cabin Alerts & Warnings:** Non-blocking buzzer tone queue and on-screen HUD flashes (all Front-MCU-derived alerts, gauges, and CAN diagnostics are automatically gated on POS2 / driving states so they never trigger while the Front MCU is unpowered in `STANDBY` or `ACC`):
  - Low Fuel Level & Low Coolant Level (direct cabin inputs)
  - Low Engine Oil Level & Engine Overheating (Front MCU signals, active in POS2 / driving)
  - Intake Vacuum Leak, Air Filter Restriction, Idle Switch & Rich/Lean Fuel Trim Diagnostics (active while running)
  - Battery Low / Charging System Malfunction
  - Front MCU Connection Timeout (monitored only in POS2 / driving)

---

## 🔑 Keyless Push-to-Start & Safety System

The ESP32 manages a smart, keyless push-to-start system designed to replicate and modernize the ignition sequence of the Mercedes W202 chassis:

- **Triple-Relay Control System:** Controls Terminal 15R (ACC), Terminal 15 (IGN), and Terminal 50 (Starter Solenoid) via physical relays.
- **Ultra-Low-Power Deep Sleep with Hardware Pin Hold:**
  To prevent battery drain while parked, the cabin ESP32 automatically shuts down all peripherals (regulator task, I2S/DMA video, CAN, I2C, and Watchdogs) and enters deep sleep:
  - _In Standby (OFF) State:_ After 2 minutes of inactivity.
  - _In ACC (POS1) or IGNITION (POS2) States:_ After **1 hour** of inactivity (preventing battery drain if left on accidentally).
  - _Hardware Pin Hold (`gpio_hold_en`):_ All relay output pins (ACC, IGN, Starter, 5V Gate, Field Relay) are locked LOW during sleep. This prevents floating input states caused by moisture or noise from ghost-engaging the starter or ignition while parked.
  - _Wake-up Mechanism:_ Uses an active-high `ext1` wake trigger tied to the vehicle's central locking unlock line.
- **Non-Blocking Crank & State Machine:**
  - **First Press:** Activates ACC & IGN (Position 2 / `STATE_IGNITION`), powering the brake switch.
  - **Brake Detection:** Checks for the brake signal. If the brake is held, the fuel pump primes for **50ms**, and the starter automatically engages.
  - **Auto-Disengage:** Disengages once engine RPM exceeds **400 RPM**, or cuts out after a **5-second safety limit** if starting fails.
  - **Stall Safety:** Stall detection requires CAN connectivity verification (`lastPacketTime < 2000ms`), ensuring a transient CAN signal loss at highway speed will never cut engine ignition.
- **Double Starting Prevention:** If cranking times out, the system automatically falls back to `STATE_ACC` to prevent gear grinding on a running engine.
- **📱 BLE Phone-as-Keyfob Engine Immobilizer:**
  - **Passive BLE Proximity Detection:** ESP32 scans and advertises with HID appearance (`0x03C1`) on boot/wake and start button presses. No app needed on the phone — standard Bluetooth advertising and background OS auto-reconnection are used.
  - **Multi-Device Support:**
    - **iPhone & Modern Android (Android 6.0 - 15+):** Verified via **IRK (Identity Resolving Key)** cryptographic resolution of rotating Resolvable Private Addresses (`BLE_AUTHORIZED_IRKS` using AES-128-ECB and auto-persisted NVS bonds).
    - **Android 5.0.1 / Legacy Android:** Verified via HID background auto-reconnection and static MAC matching (`BLE_AUTHORIZED_MACS`).
  - **Zero-Interference Auto Radio Shutdown:** The BLE stack and radio are **immediately powered off** once authorization is granted, preventing RF interference with the closed-loop PID alternator regulator or composite video DMA rendering.
  - **HUD Status & Audio Feedback:** Displays `"NO KEY DETECTED"` warning and emits warning beeps when starting is attempted without an authorized phone.
  - **Emergency Bypass:** undisclosed

---

## 🔌 Hardware / Tech Stack

- **Processor Core:** ESP32 (Cabin Display, Regulator & Push Start) & Arduino Nano (Engine Bay Sensor Controller)
- **Communication:** CAN Bus @ 500Kbps — ESP32 built-in TWAI controller + SN65HVD230 3.3V transceiver (cabin), MCP2515 + TJA1050 over SPI (Front MCU)
- **ADC:** Adafruit ADS1115 (16-bit Sigma-Delta ADC for ultra-stable voltage & current reading in noisy engine environments)
- **Current Sensor:** FS500E2T Hall-effect current sensor
- **Display Output:** Native ESP32 composite video out (RCA composite cable connected directly to GPIO25/DAC1)
- **Libraries Used:**
  - `ESP_8_BIT Color Composite Video Library` (NTSC/PAL graphics output)
  - `autowp/autowp-mcp2515` (CAN communication, Front MCU only; ESP32 uses the native `driver/twai.h`)
  - `arminjo/digitalWriteFast` (High-speed GPIO operations)
  - `Adafruit ADS1X15` (I2C high-resolution analog reading)

---

## 📁 Repository Structure

The ESP32 codebase is fully modularized for clean separation of concerns:

- `/src/config.h` - System pin mapping, constants, macros, threshold definitions, and state enums.
- `/src/globals.h` / `/src/globals.cpp` - Shared state variables, RTC persistent data, and peripheral objects (`tv`, `adc`, `dataMux`).
- `/src/display.h` / `/src/display.cpp` - Composite video HUD graphics routines (`drawStaticGauge()`, `warnings()`).
- `/src/regulator.h` / `/src/regulator.cpp` - Closed-loop PID alternator field regulator task (Core 0) & I2C bus recovery logic.
- `/src/pushstart.h` / `/src/pushstart.cpp` - Keyless push-to-start state machine, non-blocking lock/buzzer timers, unlock handler, and deep sleep management.
- `/src/security.h` / `/src/security.cpp` - BLE phone-as-keyfob scanner, iPhone IRK cryptographic resolution, Android MAC matching, and auto-shutdown.
- `/src/can_comm.h` / `/src/can_comm.cpp` - ESP32 TWAI driver lifecycle (`canBegin`/`canEnd`), CAN RX queue drain (`drainCanRxBuffer`), bus-off recovery, and heartbeat transmitter.
- `/src/fuel.h` / `/src/fuel.cpp` - Non-linear fuel tank volume interpolation (`getFuelPercent()`) & trip data reset routines.
- `/src/main.cpp` - Clean ESP32 orchestrator containing `setup()` and `loop()`.
- `/tools/get_irk/main.cpp` - One-time setup tool to extract iPhone IRKs and scan Android Bluetooth MAC addresses (`pio run -e get_irk`).
- `/Front_MCU/main.cpp` - ATmega328P engine bay sensor acquisition, radiator fan PWM control, safety relays, and CAN broadcast loop.
- `/HARDWARE.md` - Complete hardware block diagram, netlist, and pinout schematics.
- `/platformio.ini` - PlatformIO build environments for `esp32dev`, `front_mcu`, and `get_irk`.

---

## 📜 License

This project is licensed under the MIT License - see the [LICENSE](file:///Users/mac/Documents/PlatformIO/Projects/Dashboard/LICENSE) file for details.
