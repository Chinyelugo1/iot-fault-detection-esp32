# IoT-Based Fault Detection, Isolation and Notification System

Final-year project, B.Eng. Electrical/Electronics Engineering, Caritas University (2026).

An ESP32-based system for a household wiring setup. It measures current on four circuits and the supply voltage, trips the affected circuit's relay when an overcurrent is detected, and sends an alert to the user's phone through Blynk.

## Features

- **4 monitored circuits**, each with its own current sensor and relay
- **Overcurrent protection:** the relay for the faulty circuit trips automatically and the circuit is isolated
- **Over- and undervoltage monitoring** with phone alerts
- **Remote monitoring** of current, voltage and relay status in the Blynk app
- **Manual control:** switch each circuit off or on from the app
- **Reset:** restore all circuits from the app or with a physical push button
- **Fault log** terminal in the app, plus push notifications

## Hardware

| Part | Quantity | Purpose |
|------|----------|---------|
| ESP32 development board | 1 | Controller and WiFi |
| ACS712 current sensor | 4 | Current measurement, one per circuit |
| ZMPT101B voltage sensor | 1 | AC supply voltage measurement |
| Relay module (4 relays) | 1 | Isolates a circuit on fault |
| Push button | 1 | Physical reset |

## Pin map

| Function | ESP32 pin |
|----------|-----------|
| ACS712 channel 1 to 4 | 36, 39, 34, 35 |
| ZMPT101B voltage | 32 |
| Relay 1 to 4 | 26, 27, 25, 14 |
| Reset button | 4 (internal pull-up) |

Relay logic: a relay output set LOW energizes the relay, which opens the normally-closed contact and turns that circuit **off**. HIGH leaves the circuit **on**.

## How it works

1. Every 5 seconds the ESP32 samples each current sensor and the voltage sensor, and calculates RMS values.
2. The readings are sent to Blynk.
3. If a circuit's current is above the threshold, its relay trips and a fault alert is sent with the circuit number, current and voltage.
4. If the voltage goes outside the safe range, an alert is sent and logged.

| Setting | Value |
|---------|-------|
| Overcurrent threshold | 1.1 A (set for the test load) |
| Overvoltage threshold | 270 V |
| Undervoltage threshold | 180 V |
| Alert cooldown | 10 s per circuit |

Adjust the thresholds in the sketch to match your load.

## Blynk setup

1. Create a Blynk template and a device.
2. Add an event with the code **`fault_alert`** (the sketch sends alerts using this name).
3. Create these datastreams:

| Virtual pin | Use |
|-------------|-----|
| V0, V1, V9, V10 | Current, circuits 1 to 4 |
| V2 | Voltage |
| V3, V4, V11, V12 | Relay status, circuits 1 to 4 |
| V5 | Fault log terminal |
| V6, V7, V13, V14 | Manual relay control, circuits 1 to 4 |
| V8 | Remote reset |

## Running it

1. Install the Arduino IDE with ESP32 board support and the **Blynk** library.
2. Open `fault_detection_esp32.ino`.
3. Replace the placeholders at the top of the file:
   - `BLYNK_TEMPLATE_ID`
   - `BLYNK_AUTH_TOKEN`
   - `ssid` and `pass` (your WiFi name and password)
4. Upload to the ESP32.

**Never commit your real token or WiFi password.** The values in this repo are placeholders.

## Calibration

The ACS712 and ZMPT101B constants in the sketch (sensitivity, offset, reference voltage) were tuned for the sensors used in this build. Different modules need their own calibration. The sketch also records a zero-load reading for each current channel at start-up and subtracts that noise.

## Limitations

- Voltage faults send alerts only. They do not trip relays.
- A short circuit is detected through the overcurrent threshold, not by separate logic.
- Earth-fault detection is not implemented.
- Fault response time was not measured.
- Built and tested as a prototype on a bench setup, not certified for real installations.

## Mains safety

This project works with mains voltage, which can cause serious injury or death. Only attempt it with proper isolation, enclosures and supervision from a qualified person.

## Author

Egbuniwe Michael Chukwuemeka
[Portfolio](https://chinyelugo1.github.io/) · [LinkedIn](https://www.linkedin.com/in/michael-egbuniwe-456429457)
