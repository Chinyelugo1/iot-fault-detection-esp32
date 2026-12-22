/*
 * IoT-Based Fault Detection, Isolation and Notification System
 * Student: Egbuniwe Michael Chukwuemeka
 * Caritas University
 */
// ── BLYNK CONFIG ──────────────────────────────────────────
#define BLYNK_TEMPLATE_ID   "YOUR_TEMPLATE_ID"
#define BLYNK_TEMPLATE_NAME "Iot based fault detection system"
#define BLYNK_AUTH_TOKEN    "YOUR_BLYNK_AUTH_TOKEN"
#define BLYNK_PRINT Serial

#include <WiFi.h>
#include <BlynkSimpleEsp32.h>

// ── WiFi CREDENTIALS ──────────────────────────────────────
char ssid[] = "YOUR_WIFI_NAME";
char pass[] = "YOUR_WIFI_PASSWORD";

// ── PIN DEFINITIONS ───────────────────────────────────────
#define ACS1_PIN      36
#define ACS2_PIN      39
#define ACS3_PIN      34
#define ACS4_PIN      35
#define ZMPT_PIN      32
#define RELAY1_PIN    26
#define RELAY2_PIN    27
#define RELAY3_PIN    25
#define RELAY4_PIN    14
#define RESET_BTN     4

// ── BLYNK VIRTUAL PINS ────────────────────────────────────
#define VPIN_CURRENT1     V0   // Current CH1 gauge
#define VPIN_CURRENT2     V1   // Current CH2 gauge
#define VPIN_VOLTAGE      V2   // Voltage gauge
#define VPIN_STATUS1      V3   // Relay 1 LED status
#define VPIN_STATUS2      V4   // Relay 2 LED status
#define VPIN_FAULT_LOG    V5   // Fault log terminal
#define VPIN_RELAY1_CTRL  V6   // Manual relay 1 control button
#define VPIN_RELAY2_CTRL  V7   // Manual relay 2 control button
#define VPIN_RESET        V8   // Remote reset button
#define VPIN_CURRENT3     V9   // Current CH3 gauge 
#define VPIN_CURRENT4     V10  // Current CH4 gauge
#define VPIN_STATUS3      V11  // Relay 3 LED Status
#define VPIN_STATUS4      V12  // Relay 4 LED Status
#define VPIN_RELAY3_CTRL  V13  // Manual relay 3 control
#define VPIN_RELAY4_CTRL  V14  // Manual relay 4 control

// ── THRESHOLDS ────────────────────────────────────────────
#define OVERCURRENT_THRESHOLD  1.1    // Amps — set based on your load
#define OVERVOLTAGE_THRESHOLD  270.0  // Volts
#define UNDERVOLTAGE_THRESHOLD 180.0  // Volts

// ── ACS712 CALIBRATION ────────────────────────────────────
#define ACS_SENSITIVITY   0.119
#define ACS_VREF          1.031
#define ADC_RESOLUTION    4095.0
#define ADC_VREF          3.3
// ACS712 zero-load noise calibration
float acsZeroNoise[4] = {0.0, 0.0, 0.0, 0.0};
bool acsZeroSet[4] = {false, false, false, false};


// ── ZMPT101B CALIBRATION ──────────────────────────────────
#define ZMPT_SENSITIVITY  0.00197
#define ZMPT_OFFSET       2.243

// ── GLOBAL VARIABLES ──────────────────────────────────────
float current1 = 0, current2 = 0, current3 = 0, current4 = 0, voltage = 0;
bool fault1 = false, fault2 = false, fault3 = false, fault4 = false;
bool underVoltageFault = false;
bool overVoltageFault = false;
bool manualOverride1 = false, manualOverride2 = false;
bool manualOverride3 = false, manualOverride4 = false;
bool lastResetBtn = HIGH;
unsigned long lastFaultTime1 = 0;
unsigned long lastFaultTime2 = 0;
unsigned long lastFaultTime3 = 0;
unsigned long lastFaultTime4 = 0;
unsigned long debounceDelay  = 100;
unsigned long notifyCooldown = 10000;
unsigned long lastNotify1    = 0;
unsigned long lastNotify2    = 0;
unsigned long lastNotify3    = 0;
unsigned long lastNotify4    = 0;

BlynkTimer timer;

// ── RELAY HELPERS ─────────────────────────────────────────
void tripRelay1() {
  digitalWrite(RELAY1_PIN, LOW);   // LOW = relay energized = NC opens = load OFF
  fault1 = true;
  Blynk.virtualWrite(VPIN_STATUS1, 0);
  Blynk.virtualWrite(VPIN_RELAY1_CTRL, 0);
}

void restoreRelay1() {
  digitalWrite(RELAY1_PIN, HIGH);  // HIGH = relay de-energized = NC closed = load ON
  fault1 = false;
  manualOverride1 = false;
  lastNotify1 =0;
  Blynk.virtualWrite(VPIN_STATUS1, 1);
  Blynk.virtualWrite(VPIN_RELAY1_CTRL, 1);
}

void tripRelay2() {
  digitalWrite(RELAY2_PIN, LOW);
  fault2 = true;
  Blynk.virtualWrite(VPIN_STATUS2, 0);
  Blynk.virtualWrite(VPIN_RELAY2_CTRL, 0);
}

void restoreRelay2() {
  digitalWrite(RELAY2_PIN, HIGH);
  fault2 = false;
  manualOverride2 = false;
  lastNotify2 = 0;
  Blynk.virtualWrite(VPIN_STATUS2, 1);
  Blynk.virtualWrite(VPIN_RELAY2_CTRL, 1);
}

void tripRelay3() {
  digitalWrite(RELAY3_PIN, LOW);
  fault3 = true;
  Blynk.virtualWrite(VPIN_STATUS3, 0);
  Blynk.virtualWrite(VPIN_RELAY3_CTRL, 0);
}

void restoreRelay3() {
  digitalWrite(RELAY3_PIN, HIGH);
  fault3 = false;
  manualOverride3 = false;
  lastNotify3 = 0;
  Blynk.virtualWrite(VPIN_STATUS3, 1);
  Blynk.virtualWrite(VPIN_RELAY3_CTRL, 1);
}

void tripRelay4() {
  digitalWrite(RELAY4_PIN, LOW);
  fault4 = true;
  Blynk.virtualWrite(VPIN_STATUS4, 0);
  Blynk.virtualWrite(VPIN_RELAY4_CTRL, 0);
}

void restoreRelay4() {
  digitalWrite(RELAY4_PIN, HIGH);
  fault4 = false;
  manualOverride4 = false;
  lastNotify4 = 0;
  Blynk.virtualWrite(VPIN_STATUS4, 1);
  Blynk.virtualWrite(VPIN_RELAY4_CTRL, 1);
}

// ── BLYNK REMOTE CONTROL ──────────────────────────────────
// Manual Relay 1 toggle from app
BLYNK_WRITE(V6) {
  int val = param.asInt();
  if (val == 0) {
    // Button OFF = trip relay manually
    manualOverride1 = true;
    tripRelay1();
    Serial.println("MANUAL: Relay 1 tripped from app");
    Blynk.virtualWrite(VPIN_FAULT_LOG, "MANUAL TRIP - Circuit 1\n");
  } else {
    // Button ON = restore relay manually
    manualOverride1 = false;
    restoreRelay1();
    Serial.println("MANUAL: Relay 1 restored from app");
    Blynk.virtualWrite(VPIN_FAULT_LOG, "MANUAL RESTORE - Circuit 1\n");
  }
}

// Manual Relay 2 toggle from app
BLYNK_WRITE(V7) {
  int val = param.asInt();
  if (val == 0) {
    manualOverride2 = true;
    tripRelay2();
    Serial.println("MANUAL: Relay 2 tripped from app");
    Blynk.virtualWrite(VPIN_FAULT_LOG, "MANUAL TRIP - Circuit 2\n");
  } else {
    manualOverride2 = false;
    restoreRelay2();
    Serial.println("MANUAL: Relay 2 restored from app");
    Blynk.virtualWrite(VPIN_FAULT_LOG, "MANUAL RESTORE - Circuit 2\n");
  }
}

// Manual Relay 3 toggle from app
BLYNK_WRITE(V13) {
  int val = param.asInt();
  if (val == 0) {
    manualOverride3 = true;
    tripRelay3();
    Serial.println("MANUAL: Relay 3 tripped from app");
    Blynk.virtualWrite(VPIN_FAULT_LOG, "MANUAL TRIP - Circuit 3\n");
  } else {
    manualOverride3 = false;
    restoreRelay3();
    Serial.println("MANUAL: Relay 3 restored from app");
    Blynk.virtualWrite(VPIN_FAULT_LOG, "MANUAL RESTORE - Circuit 3\n");
  }
}

// Manual Relay 4 toggle from app
BLYNK_WRITE(V14) {
  int val = param.asInt();
  if (val == 0) {
    manualOverride4 = true;
    tripRelay4();
    Serial.println("MANUAL: Relay 4 tripped from app");
    Blynk.virtualWrite(VPIN_FAULT_LOG, "MANUAL TRIP - Circuit 4\n");
  } else {
    manualOverride4 = false;
    restoreRelay4();
    Serial.println("MANUAL: Relay 4 restored from app");
    Blynk.virtualWrite(VPIN_FAULT_LOG, "MANUAL RESTORE - Circuit 4\n");
  }
}

// Remote reset button from app
BLYNK_WRITE(V8) {
  int val = param.asInt();
  if (val == 1) {
    restoreRelay1();
    restoreRelay2();
    restoreRelay3();
    restoreRelay4();
    Serial.println("REMOTE RESET: All circuits restored");
    Blynk.virtualWrite(VPIN_FAULT_LOG, "REMOTE RESET - All circuits restored\n");
    Blynk.virtualWrite(VPIN_RESET, 0); // Reset button back to OFF
  }
}

// ── SETUP ─────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  Serial.println("IoT Fault Detection System Starting...");

  pinMode(RELAY1_PIN, OUTPUT);
  pinMode(RELAY2_PIN, OUTPUT);
  pinMode(RELAY3_PIN, OUTPUT);
  pinMode(RELAY4_PIN, OUTPUT);
  pinMode(RESET_BTN, INPUT_PULLUP);

  // Relays de-energized at startup (HIGH = NC closed = load ON)
  digitalWrite(RELAY1_PIN, HIGH);
  digitalWrite(RELAY2_PIN, HIGH);
  digitalWrite(RELAY3_PIN, HIGH);
  digitalWrite(RELAY4_PIN, HIGH);

  Blynk.begin(BLYNK_AUTH_TOKEN, ssid, pass);
Serial.println("Connected to Blynk!");
timer.setInterval(5000L, sendSensorData);
}

// ── READ CURRENT ──────────────────────────────────────────
float readCurrent(int pin) {

  const int samples = 500;

  float sum = 0.0;
  float sumSquares = 0.0;

  // ── Find ACS712 zero-current midpoint ──
  for (int i = 0; i < samples; i++) {

    float voltage =
      (analogRead(pin) / ADC_RESOLUTION) * ADC_VREF;

    sum += voltage;

    delayMicroseconds(200);
  }

  float zeroVoltage = sum / samples;


  // ── Measure AC RMS component ──
  for (int i = 0; i < samples; i++) {

    float voltage =
      (analogRead(pin) / ADC_RESOLUTION) * ADC_VREF;

    float acVoltage = voltage - zeroVoltage;

    sumSquares += acVoltage * acVoltage;

    delayMicroseconds(200);
  }

  float adcRMS =
    sqrt(sumSquares / samples);


  // ── Compensate 22k / 10k divider ──
  const float dividerRatio =
    10000.0 / (22000.0 + 10000.0);

  float sensorRMS =
    adcRMS / dividerRatio;


  // ── ACS712 current ──
  float rawCurrent =
    sensorRMS / ACS_SENSITIVITY;


  // ── Identify channel ──
  int channel = -1;

  if (pin == ACS1_PIN) channel = 0;
  else if (pin == ACS2_PIN) channel = 1;
  else if (pin == ACS3_PIN) channel = 2;
  else if (pin == ACS4_PIN) channel = 3;


  // ── First reading = zero-load calibration ──
  if (channel >= 0 && !acsZeroSet[channel]) {

    acsZeroNoise[channel] = rawCurrent;
    acsZeroSet[channel] = true;

    Serial.println(
      "C" + String(channel + 1) +
      " ZERO CALIBRATION: " +
      String(rawCurrent, 3) + " A"
    );

    // First reading is calibration only
    rawCurrent = 0.0;
  }


  // ── Remove zero-load noise ──
  if (channel >= 0 && acsZeroSet[channel]) {

    float noise =
      acsZeroNoise[channel];

    float correctedSquared =
      (rawCurrent * rawCurrent) -
      (noise * noise);

    if (correctedSquared < 0) {
      correctedSquared = 0;
    }

    rawCurrent =
      sqrt(correctedSquared);

    // Small residual noise = zero
    if (rawCurrent < 0.20) {
      rawCurrent = 0.0;
    }
  }


  Serial.println(
    "Pin: " + String(pin) +
    " | Current: " +
    String(rawCurrent, 3) + " A"
  );

  return rawCurrent;
}

// ── READ VOLTAGE ──────────────────────────────────────────
float readVoltage() {
  const int samples = 1000;

  float sum = 0;
  float sumSquares = 0;

  // Sample the ZMPT output over about 200 ms
  // This covers roughly 10 cycles of 50 Hz AC.
  for (int i = 0; i < samples; i++) {
    float v = (analogRead(ZMPT_PIN) / ADC_RESOLUTION) * ADC_VREF;

    sum += v;
    sumSquares += v * v;

    delayMicroseconds(200);
  }

  // Calculate the DC midpoint
  float mean = sum / samples;

  // RMS of the AC component
  float rmsSquared = (sumSquares / samples) - (mean * mean);

  if (rmsSquared < 0) {
    rmsSquared = 0;
  }

  float rms = sqrt(rmsSquared);

  float voltage = rms / ZMPT_SENSITIVITY;

  // Temporary no-input noise filter
  if (voltage < 60.0) {
    voltage = 0;
  }

  return voltage;
}

// ── FAULT DETECTION ───────────────────────────────────────
void checkFaults() {
  unsigned long now = millis();

  // Channel 1 — skip if manually overridden
  if (!manualOverride1) {
    if (current1 > OVERCURRENT_THRESHOLD) {
      if (!fault1 && (now - lastFaultTime1 > debounceDelay)) {
        tripRelay1();
        Serial.println("FAULT: Overcurrent on Circuit 1!");
        if (now - lastNotify1 > notifyCooldown) {
          Blynk.logEvent("fault_alert",
            "FAULT ALERT!\nType: OVERCURRENT\nCircuit: 1\nCurrent: " +
            String(current1, 3) + "A\nVoltage: " + String(voltage, 1) +
            "V\nAction: Circuit isolated!");
          lastNotify1 = now;
        }
        Blynk.virtualWrite(VPIN_FAULT_LOG,
          "OVERCURRENT - Circuit 1\nCurrent: " + String(current1, 3) + "A\n");
      }
    } else {
      lastFaultTime1 = now;
    }
  }

  // Channel 2 — skip if manually overridden
  if (!manualOverride2) {
    if (current2 > OVERCURRENT_THRESHOLD) {
      if (!fault2 && (now - lastFaultTime2 > debounceDelay)) {
        tripRelay2();
        Serial.println("FAULT: Overcurrent on Circuit 2!");
        if (now - lastNotify2 > notifyCooldown) {
          Blynk.logEvent("fault_alert",
            "FAULT ALERT!\nType: OVERCURRENT\nCircuit: 2\nCurrent: " +
            String(current2, 3) + "A\nVoltage: " + String(voltage, 1) +
            "V\nAction: Circuit isolated!");
          lastNotify2 = now;
        }
        Blynk.virtualWrite(VPIN_FAULT_LOG,
          "OVERCURRENT - Circuit 2\nCurrent: " + String(current2, 3) + "A\n");
      }
    } else {
      lastFaultTime2 = now;
    }
  }

  // Channel 3 — skip if manually overridden
  if (!manualOverride3) {
    if (current3 > OVERCURRENT_THRESHOLD) {
      if (!fault3 && (now - lastFaultTime3 > debounceDelay)) {
        tripRelay3();
        Serial.println("FAULT: Overcurrent on Circuit 3!");
        if (now - lastNotify3 > notifyCooldown) {
          Blynk.logEvent("fault_alert",
            "FAULT ALERT!\nType: OVERCURRENT\nCircuit: 3\nCurrent: " +
            String(current3, 3) + "A\nVoltage: " + String(voltage, 1) +
            "V\nAction: Circuit isolated!");
          lastNotify3 = now;
        }
        Blynk.virtualWrite(VPIN_FAULT_LOG,
          "OVERCURRENT - Circuit 3\nCurrent: " + String(current3, 3) + "A\n");
      }
    } else {
      lastFaultTime3 = now;
    }
  }

  // Channel 4 — skip if manually overridden
  if (!manualOverride4) {
    if (current4 > OVERCURRENT_THRESHOLD) {
      if (!fault4 && (now - lastFaultTime4 > debounceDelay)) {
        tripRelay4();
        Serial.println("FAULT: Overcurrent on Circuit 4!");
        if (now - lastNotify4 > notifyCooldown) {
          Blynk.logEvent("fault_alert",
            "FAULT ALERT!\nType: OVERCURRENT\nCircuit: 4\nCurrent: " +
            String(current4, 3) + "A\nVoltage: " + String(voltage, 1) +
            "V\nAction: Circuit isolated!");
          lastNotify4 = now;
        }
        Blynk.virtualWrite(VPIN_FAULT_LOG,
          "OVERCURRENT - Circuit 4\nCurrent: " + String(current4, 3) + "A\n");
      }
    } else {
      lastFaultTime4 = now;
    }
  }

  // Voltage faults
  // Send ONE notification when a voltage fault first appears.
  // Re-arm when voltage returns to normal.

  if (voltage > OVERVOLTAGE_THRESHOLD) {
    Serial.println("WARNING: Overvoltage! " + String(voltage) + "V");

    if (!overVoltageFault) {
      Blynk.logEvent("fault_alert",
        "OVERVOLTAGE: " + String(voltage, 1) + "V");

      Blynk.virtualWrite(
        VPIN_FAULT_LOG,
        "OVERVOLTAGE: " + String(voltage, 1) + "V\n"
      );

      overVoltageFault = true;
    }
  } else {
    overVoltageFault = false;
  }

  if (voltage > 10 && voltage < UNDERVOLTAGE_THRESHOLD) {
    Serial.println("WARNING: Undervoltage! " + String(voltage) + "V");

    if (!underVoltageFault) {
      Blynk.logEvent("fault_alert",
        "UNDERVOLTAGE: " + String(voltage, 1) + "V");

      Blynk.virtualWrite(
        VPIN_FAULT_LOG,
        "UNDERVOLTAGE: " + String(voltage, 1) + "V\n"
      );

      underVoltageFault = true;
    }
  } else {
    underVoltageFault = false;
  }
}

// ── PHYSICAL RESET BUTTON ─────────────────────────────────
void checkResetButton() {
  bool btnState = digitalRead(RESET_BTN);
  if (btnState == LOW && lastResetBtn == HIGH) {
    delay(50);
    if (digitalRead(RESET_BTN) == LOW) {
      restoreRelay1();
      restoreRelay2();
      restoreRelay3();
      restoreRelay4();
      Serial.println("PHYSICAL RESET: All circuits restored");
      Blynk.logEvent("fault_alert", "System RESET - All circuits restored.");
      Blynk.virtualWrite(VPIN_FAULT_LOG, "PHYSICAL RESET - Circuits restored\n");
    }
  }
  lastResetBtn = btnState;
}

// ── SEND DATA TO BLYNK ────────────────────────────────────
void sendSensorData() {
  current1 = readCurrent(ACS1_PIN);
  current2 = readCurrent(ACS2_PIN);
  current3 = readCurrent(ACS3_PIN);
  current4 = readCurrent(ACS4_PIN);
  voltage  = readVoltage();

  Blynk.virtualWrite(VPIN_CURRENT1, current1);
  Blynk.virtualWrite(VPIN_CURRENT2, current2);
  Blynk.virtualWrite(VPIN_CURRENT3, current3);
  Blynk.virtualWrite(VPIN_CURRENT4, current4);
  Blynk.virtualWrite(VPIN_VOLTAGE,  voltage);
  Blynk.virtualWrite(VPIN_STATUS1,  fault1 ? 0 : 1);
  Blynk.virtualWrite(VPIN_STATUS2,  fault2 ? 0 : 1);
  Blynk.virtualWrite(VPIN_STATUS3,  fault3 ? 0 : 1);
  Blynk.virtualWrite(VPIN_STATUS4,  fault4 ? 0 : 1);

  Serial.println("=== Sensor Readings ===");
  Serial.println("Current 1: " + String(current1, 3) + "A");
  Serial.println("Current 2: " + String(current2, 3) + "A");
  Serial.println("Current 3: " + String(current3, 3) + "A");
  Serial.println("Current 4: " + String(current4, 3) + "A");
  Serial.println("Voltage:   " + String(voltage, 1) + "V");
  Serial.println("Relay 1:   " + String(fault1 ? "TRIPPED" : "OK"));
  Serial.println("Relay 2:   " + String(fault2 ? "TRIPPED" : "OK"));
  Serial.println("Relay 3:   " + String(fault3 ? "TRIPPED" : "OK"));
  Serial.println("Relay 4:   " + String(fault4 ? "TRIPPED" : "OK"));
  Serial.println("=======================");

  checkFaults();
}

// ── MAIN LOOP ─────────────────────────────────────────────
void loop() {
  Blynk.run();
  timer.run();
  checkResetButton();
}
