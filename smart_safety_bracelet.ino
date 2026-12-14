#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <TinyGPSPlus.h>

// -------------------- Pin Definitions --------------------
#define IMU_SDA_PIN 18  // Dedicated MPU6050 SDA
#define IMU_SCL_PIN 19  // Dedicated MPU6050 SCL
#define BUZZER_PIN  26
#define BUTTON_PIN  27
#define GPS_RX_PIN  16  // Connects to NEO-6M TX
#define GPS_TX_PIN  17  // Connects to NEO-6M RX

// -------------------- Hardware I2C Buses -----------------
TwoWire I2C_MAIN = TwoWire(0); // Dedicated OLED (0x3C) on GPIO 21/22
TwoWire I2C_HR   = TwoWire(1); // Dedicated MAX30100/MAX30102 (0x57) on GPIO 32/33

Adafruit_SSD1306 display(128, 64, &I2C_MAIN, -1);
TinyGPSPlus gps;

// -------------------- Hardware State ---------------------
bool oledOK = false;
bool mpuOK  = false;
uint8_t mpuAddr = 0x68;

bool maxOK        = false;
bool isMAX30100   = false;
uint8_t maxPartID = 0x00;
TwoWire* maxBus   = nullptr;

// -------------------- Motion & Fall State ----------------
enum MotionState {
  MOTION_IDLE,
  MOTION_WALKING,
  MOTION_RUNNING,
  MOTION_JERK,
  MOTION_FALL
};

MotionState currentMotion = MOTION_IDLE;
float currentAccelG = 1.0;
float prevAccelG    = 1.0;
unsigned long lastImuSampleMs = 0;

// Fall 3-phase timestamps
unsigned long freeFallStartMs = 0;
unsigned long impactTimeMs    = 0;
bool inFreeFall      = false;
bool awaitingStill   = false;

// Step cadence tracking (rolling 2.5s window)
const int MAX_STEP_HISTORY = 12;
unsigned long stepTimestamps[MAX_STEP_HISTORY];
int stepCount = 0;
unsigned long lastStepPeakMs = 0;
unsigned long lastJerkTimeMs = 0;

// -------------------- High-Accuracy Heart Rate State -------------------
uint32_t latestIR      = 0;
float ambientIR        = 0.0;
bool fingerDetected    = false;

float irDcBaseline     = 0.0;
float acStage1         = 0.0;
float irAcFiltered     = 0.0;
float prevIrAc         = 0.0;
float prevPrevIrAc     = 0.0;
float acPeakEnvelope   = 20.0;

unsigned long lastBeatMs = 0;
const int IBI_BUF_SIZE   = 4;
unsigned long ibiBuf[IBI_BUF_SIZE];
int ibiCount             = 0;
int ibiWriteIdx          = 0;

int currentBPM           = 0;
bool hrAnomaly           = false;
unsigned long highHrStartMs = 0;

// -------------------- SOS & UI State ---------------------
bool sosActive        = false;
String sosReason      = "";
unsigned long btnDownStartMs   = 0;
bool btnHandledHold   = false;
unsigned long lastOledMs       = 0;
unsigned long lastSerialLogMs  = 0;
unsigned long lastSensorRetry  = 0;

// ==================== Dedicated Open-Drain I2C for IMU (G18/G19) ====================
inline void imuSdaHigh() { pinMode(IMU_SDA_PIN, INPUT_PULLUP); }
inline void imuSdaLow()  { pinMode(IMU_SDA_PIN, OUTPUT); digitalWrite(IMU_SDA_PIN, LOW); }
inline void imuSclHigh() { pinMode(IMU_SCL_PIN, INPUT_PULLUP); }
inline void imuSclLow()  { pinMode(IMU_SCL_PIN, OUTPUT); digitalWrite(IMU_SCL_PIN, LOW); }

void imuBusInit() {
  imuSdaHigh();
  imuSclHigh();
}

void imuStart() {
  imuSdaHigh();
  imuSclHigh();
  delayMicroseconds(5);
  imuSdaLow();
  delayMicroseconds(5);
  imuSclLow();
  delayMicroseconds(5);
}

void imuStop() {
  imuSdaLow();
  delayMicroseconds(5);
  imuSclHigh();
  delayMicroseconds(5);
  imuSdaHigh();
  delayMicroseconds(5);
}

bool imuWriteByte(uint8_t data) {
  for (int i = 7; i >= 0; i--) {
    if ((data >> i) & 0x01) imuSdaHigh();
    else                    imuSdaLow();
    delayMicroseconds(3);
    imuSclHigh();
    delayMicroseconds(5);
    imuSclLow();
    delayMicroseconds(2);
  }
  imuSdaHigh();
  delayMicroseconds(3);
  imuSclHigh();
  delayMicroseconds(5);
  bool ack = (digitalRead(IMU_SDA_PIN) == LOW);
  imuSclLow();
  delayMicroseconds(2);
  return ack;
}

uint8_t imuReadByte(bool sendAck) {
  uint8_t val = 0;
  imuSdaHigh();
  for (int i = 7; i >= 0; i--) {
    delayMicroseconds(3);
    imuSclHigh();
    delayMicroseconds(5);
    val = (val << 1) | (digitalRead(IMU_SDA_PIN) ? 1 : 0);
    imuSclLow();
    delayMicroseconds(2);
  }
  if (sendAck) imuSdaLow();
  else         imuSdaHigh();
  delayMicroseconds(3);
  imuSclHigh();
  delayMicroseconds(5);
  imuSclLow();
  delayMicroseconds(2);
  imuSdaHigh();
  return val;
}

bool imuWriteReg(uint8_t addr, uint8_t reg, uint8_t val) {
  imuStart();
  if (!imuWriteByte((addr << 1) | 0)) { imuStop(); return false; }
  if (!imuWriteByte(reg))             { imuStop(); return false; }
  if (!imuWriteByte(val))             { imuStop(); return false; }
  imuStop();
  return true;
}

bool imuReadBytes(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len) {
  imuStart();
  if (!imuWriteByte((addr << 1) | 0)) { imuStop(); return false; }
  if (!imuWriteByte(reg))             { imuStop(); return false; }
  imuStart(); // Repeated start
  if (!imuWriteByte((addr << 1) | 1)) { imuStop(); return false; }
  for (uint8_t i = 0; i < len; i++) {
    buf[i] = imuReadByte(i < (len - 1));
  }
  imuStop();
  return true;
}

bool wakeDirectMPU(uint8_t addr) {
  if (!imuWriteReg(addr, 0x6B, 0x00)) return false; // Wake internal clock
  if (!imuWriteReg(addr, 0x1C, 0x10)) return false; // +/- 8g range (4096 LSB/g)
  return true;
}

bool initMPU() {
  imuBusInit();
  if (wakeDirectMPU(0x68)) { mpuAddr = 0x68; return true; }
  if (wakeDirectMPU(0x69)) { mpuAddr = 0x69; return true; }
  return false;
}

// ==================== Hardware TwoWire Helpers (OLED & HR) ====================
bool pingI2C(TwoWire &bus, uint8_t addr) {
  bus.beginTransmission(addr);
  return (bus.endTransmission() == 0);
}

void writeReg(TwoWire &bus, uint8_t addr, uint8_t reg, uint8_t val) {
  bus.beginTransmission(addr);
  bus.write(reg);
  bus.write(val);
  bus.endTransmission(true);
}

uint8_t readReg(TwoWire &bus, uint8_t addr, uint8_t reg) {
  bus.beginTransmission(addr);
  bus.write(reg);
  if (bus.endTransmission(false) != 0) return 0;
  if (bus.requestFrom(addr, (uint8_t)1, (uint8_t)true) < 1) return 0;
  return bus.read();
}

bool initOLED() {
  if (pingI2C(I2C_MAIN, 0x3C) && display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) return true;
  if (pingI2C(I2C_MAIN, 0x3D) && display.begin(SSD1306_SWITCHCAPVCC, 0x3D)) return true;
  return false;
}

void resetHeartRateTracker() {
  irDcBaseline   = (float)latestIR;
  acStage1       = 0.0;
  irAcFiltered   = 0.0;
  prevIrAc       = 0.0;
  prevPrevIrAc   = 0.0;
  acPeakEnvelope = 20.0;
  lastBeatMs     = 0;
  ibiCount       = 0;
  ibiWriteIdx    = 0;
  currentBPM     = 0;
  hrAnomaly      = false;
  highHrStartMs  = 0;
}

bool configureDirectMAX(TwoWire &bus) {
  if (!pingI2C(bus, 0x57)) return false;

  maxPartID = readReg(bus, 0x57, 0xFF); // 0x11 = MAX30100, 0x15 = MAX30102
  ambientIR = 0.0;
  fingerDetected = false;
  resetHeartRateTracker();

  if (maxPartID == 0x11) {
    isMAX30100 = true;
    writeReg(bus, 0x57, 0x06, 0x40); // Soft reset
    delay(30);
    writeReg(bus, 0x57, 0x06, 0x03); // Mode: SpO2 (Red + IR LEDs ON)
    writeReg(bus, 0x57, 0x07, 0x47); // 16-bit, 100Hz, 1600us pulse
    writeReg(bus, 0x57, 0x09, 0x99); // Moderate LED current (~27mA)
    writeReg(bus, 0x57, 0x02, 0x00);
    writeReg(bus, 0x57, 0x03, 0x00);
    writeReg(bus, 0x57, 0x04, 0x00);
    delay(10);
    return (readReg(bus, 0x57, 0x06) == 0x03);
  } else {
    isMAX30100 = false;
    writeReg(bus, 0x57, 0x09, 0x40); // Soft reset
    delay(30);
    writeReg(bus, 0x57, 0x08, 0x4F); // FIFO: 4-sample avg, rollover enabled
    writeReg(bus, 0x57, 0x09, 0x03); // Mode: SpO2 (Red + IR LEDs ON)
    writeReg(bus, 0x57, 0x0A, 0x47); // ADC range 8192nA, 100Hz, 411us pulse
    writeReg(bus, 0x57, 0x0C, 0x5F); // Red LED current (~19mA)
    writeReg(bus, 0x57, 0x0D, 0x6F); // IR LED current (~22mA)
    writeReg(bus, 0x57, 0x04, 0x00);
    writeReg(bus, 0x57, 0x05, 0x00);
    writeReg(bus, 0x57, 0x06, 0x00);
    delay(10);
    return (readReg(bus, 0x57, 0x09) == 0x03);
  }
}

bool initMAX() {
  if (configureDirectMAX(I2C_HR)) {
    maxBus = &I2C_HR;
    return true;
  }
  if (configureDirectMAX(I2C_MAIN)) {
    maxBus = &I2C_MAIN;
    return true;
  }
  maxBus = nullptr;
  return false;
}

// ==================== Trigger / Clear SOS ====================
void triggerSOS(const String &reason) {
  if (sosActive) return;
  sosActive = true;
  sosReason = reason;
  Serial.println("\n================ SOS ALERT TRIGGERED ================");
  Serial.print("Reason   : "); Serial.println(sosReason);
  Serial.print("BPM      : "); Serial.println(currentBPM);
  if (gps.location.isValid()) {
    Serial.printf("Location : %.6f, %.6f\n", gps.location.lat(), gps.location.lng());
    Serial.printf("Maps URL : https://maps.google.com/?q=%.6f,%.6f\n", gps.location.lat(), gps.location.lng());
  } else {
    Serial.println("Location : Searching for GPS satellites...");
  }
  Serial.println("=====================================================\n");
}

void clearSOS() {
  sosActive = false;
  sosReason = "";
  awaitingStill = false;
  inFreeFall = false;
  hrAnomaly = false;
  digitalWrite(BUZZER_PIN, LOW);
  Serial.println("[INFO] SOS Alert cleared by user.");
}

// ==================== Motion Processing (50 Hz on G18/G19) ====================
void processMotion() {
  if (!mpuOK) return;

  unsigned long now = millis();
  if (now - lastImuSampleMs < 20) return;
  float dt = (now - lastImuSampleMs) / 1000.0;
  lastImuSampleMs = now;

  uint8_t rawBuf[6];
  if (!imuReadBytes(mpuAddr, 0x3B, rawBuf, 6)) {
    mpuOK = false;
    return;
  }

  int16_t rawX = (rawBuf[0] << 8) | rawBuf[1];
  int16_t rawY = (rawBuf[2] << 8) | rawBuf[3];
  int16_t rawZ = (rawBuf[4] << 8) | rawBuf[5];

  float ax = rawX / 4096.0;
  float ay = rawY / 4096.0;
  float az = rawZ / 4096.0;
  currentAccelG = sqrt(ax * ax + ay * ay + az * az);

  float jerk = fabs(currentAccelG - prevAccelG) / dt;
  float dynAccel = fabs(currentAccelG - 1.0);
  prevAccelG = currentAccelG;

  // Phase 1: Free-fall detection (< 0.45g)
  if (currentAccelG < 0.45) {
    if (!inFreeFall) {
      inFreeFall = true;
      freeFallStartMs = now;
    }
  } else if (inFreeFall && (now - freeFallStartMs > 600)) {
    inFreeFall = false;
  }

  // Phase 2: High-G Impact (> 2.4g) after free-fall
  if (inFreeFall && (now - freeFallStartMs >= 60) && currentAccelG > 2.4) {
    inFreeFall = false;
    awaitingStill = true;
    impactTimeMs = now;
  }

  // Phase 3: Post-fall stillness check (1.5s after impact)
  if (awaitingStill) {
    if (now - impactTimeMs > 350 && dynAccel > 0.35) {
      awaitingStill = false;
    } else if (now - impactTimeMs >= 1500) {
      awaitingStill = false;
      currentMotion = MOTION_FALL;
      triggerSOS("FALL DETECTED");
      return;
    }
  }

  // Rhythmic step counting over 2.5s window
  if (currentAccelG > 1.35 && currentAccelG < 2.4 && (now - lastStepPeakMs > 280)) {
    lastStepPeakMs = now;
    if (stepCount < MAX_STEP_HISTORY) {
      stepTimestamps[stepCount++] = now;
    } else {
      for (int i = 1; i < MAX_STEP_HISTORY; i++) stepTimestamps[i - 1] = stepTimestamps[i];
      stepTimestamps[MAX_STEP_HISTORY - 1] = now;
    }
  }

  int validSteps = 0;
  for (int i = 0; i < stepCount; i++) {
    if (now - stepTimestamps[i] <= 2500) {
      stepTimestamps[validSteps++] = stepTimestamps[i];
    }
  }
  stepCount = validSteps;

  // Abnormal Jerk / Struggle Detection
  if (jerk > 22.0 && stepCount < 4) {
    lastJerkTimeMs = now;
    currentMotion = MOTION_JERK;
    triggerSOS("ABNORMAL JERK");
    return;
  }

  if (now - lastJerkTimeMs < 2000) {
    currentMotion = MOTION_JERK;
  } else if (stepCount >= 4) {
    currentMotion = MOTION_RUNNING;
  } else if (stepCount >= 1 || dynAccel > 0.18) {
    currentMotion = MOTION_WALKING;
  } else {
    currentMotion = MOTION_IDLE;
  }
}

// ==================== Median Filter Helper ====================
unsigned long getMedianIBI() {
  if (ibiCount == 0) return 0;
  unsigned long temp[IBI_BUF_SIZE];
  for (int i = 0; i < ibiCount; i++) temp[i] = ibiBuf[i];

  for (int i = 1; i < ibiCount; i++) {
    unsigned long key = temp[i];
    int j = i - 1;
    while (j >= 0 && temp[j] > key) {
      temp[j + 1] = temp[j];
      j--;
    }
    temp[j + 1] = key;
  }
  return temp[ibiCount / 2];
}

// ==================== Heart Rate Processing ====================
bool readOneSampleMAX(uint32_t &irSample) {
  if (isMAX30100) {
    maxBus->beginTransmission(0x57);
    maxBus->write(0x05);
    if (maxBus->endTransmission(false) != 0) return false;
    if (maxBus->requestFrom((uint8_t)0x57, (uint8_t)4, (uint8_t)true) < 4) return false;

    uint16_t ir16 = ((uint16_t)maxBus->read() << 8) | maxBus->read();
    maxBus->read(); maxBus->read();
    irSample = (uint32_t)ir16;
    return true;
  } else {
    maxBus->beginTransmission(0x57);
    maxBus->write(0x07);
    if (maxBus->endTransmission(false) != 0) return false;
    if (maxBus->requestFrom((uint8_t)0x57, (uint8_t)6, (uint8_t)true) < 6) return false;

    maxBus->read(); maxBus->read(); maxBus->read();
    uint32_t b3 = maxBus->read() & 0x03;
    uint32_t b4 = maxBus->read();
    uint32_t b5 = maxBus->read();
    irSample = (b3 << 16) | (b4 << 8) | b5;
    return true;
  }
}

void processHeartRate() {
  if (!maxOK || !maxBus) return;
  if (!pingI2C(*maxBus, 0x57)) { maxOK = false; return; }

  uint8_t modeReg = isMAX30100 ? 0x06 : 0x09;
  if (readReg(*maxBus, 0x57, modeReg) != 0x03) {
    maxOK = false;
    return;
  }

  uint8_t wrReg = isMAX30100 ? 0x02 : 0x04;
  uint8_t rdReg = isMAX30100 ? 0x04 : 0x06;
  uint8_t mask  = isMAX30100 ? 0x0F : 0x1F;

  uint8_t wrPtr = readReg(*maxBus, 0x57, wrReg) & mask;
  uint8_t rdPtr = readReg(*maxBus, 0x57, rdReg) & mask;
  int numSamples = (wrPtr - rdPtr) & mask;
  if (numSamples == 0) return;

  int toRead = min(numSamples, 8);
  for (int i = 0; i < toRead; i++) {
    uint32_t irSample = 0;
    if (!readOneSampleMAX(irSample)) {
      maxOK = false;
      return;
    }
    latestIR = irSample;

    if (ambientIR == 0.0) {
      ambientIR = (float)latestIR;
    }

    if (!fingerDetected) {
      if ((float)latestIR > ambientIR + 2500.0 && latestIR > 2500) {
        fingerDetected = true;
        resetHeartRateTracker();
      } else {
        ambientIR = 0.90 * ambientIR + 0.10 * (float)latestIR;
        continue;
      }
    } else {
      if ((float)latestIR < ambientIR + 1500.0) {
        fingerDetected = false;
        ambientIR = (float)latestIR;
        resetHeartRateTracker();
        continue;
      }
    }

    irDcBaseline = 0.95 * irDcBaseline + 0.05 * (float)latestIR;
    float rawAc = (float)latestIR - irDcBaseline;

    acStage1     = 0.65 * acStage1 + 0.35 * rawAc;
    irAcFiltered = 0.65 * irAcFiltered + 0.35 * acStage1;

    if (irAcFiltered > acPeakEnvelope) {
      acPeakEnvelope = irAcFiltered;
    } else {
      acPeakEnvelope = max(12.0f, acPeakEnvelope * 0.992f);
    }

    float dynamicThreshold = max(12.0f, acPeakEnvelope * 0.55f);

    unsigned long now = millis();
    if (prevIrAc > dynamicThreshold && prevIrAc > prevPrevIrAc && prevIrAc >= irAcFiltered) {
      unsigned long ibi = now - lastBeatMs;

      if (lastBeatMs > 0 && ibi >= 380 && ibi <= 1500) {
        unsigned long med = getMedianIBI();
        if (ibiCount < 2 || (ibi >= (med * 7) / 10 && ibi <= (med * 13) / 10)) {
          ibiBuf[ibiWriteIdx] = ibi;
          ibiWriteIdx = (ibiWriteIdx + 1) % IBI_BUF_SIZE;
          if (ibiCount < IBI_BUF_SIZE) ibiCount++;

          if (ibiCount >= 3) {
            unsigned long stableIBI = getMedianIBI();
            if (stableIBI > 0) {
              currentBPM = (int)(60000UL / stableIBI);
            }
          }
        }
        lastBeatMs = now;
      } else if (lastBeatMs == 0 || ibi > 1500) {
        lastBeatMs = now;
      }
    }

    prevPrevIrAc = prevIrAc;
    prevIrAc = irAcFiltered;
  }

  unsigned long now = millis();
  if (fingerDetected && ibiCount >= 3 && currentBPM > 135 && currentMotion != MOTION_RUNNING) {
    if (highHrStartMs == 0) highHrStartMs = now;
    if (now - highHrStartMs >= 3000) {
      hrAnomaly = true;
      triggerSOS("HR SPIKE (" + String(currentBPM) + " BPM)");
    }
  } else {
    highHrStartMs = 0;
    hrAnomaly = false;
  }
}

// ==================== Button & Buzzer Control ====================
void processButtonAndBuzzer() {
  unsigned long now = millis();
  bool pressed = (digitalRead(BUTTON_PIN) == LOW);

  if (pressed) {
    if (btnDownStartMs == 0) {
      btnDownStartMs = now;
      btnHandledHold = false;
    }
    unsigned long heldMs = now - btnDownStartMs;

    if (!sosActive && heldMs >= 1500 && !btnHandledHold) {
      btnHandledHold = true;
      triggerSOS("MANUAL BUTTON");
    } else if (sosActive && heldMs >= 3000 && !btnHandledHold) {
      btnHandledHold = true;
      clearSOS();
    }
  } else {
    btnDownStartMs = 0;
    btnHandledHold = false;
  }

  if (sosActive) {
    bool beepPhase = ((now / 200) % 2) == 0;
    digitalWrite(BUZZER_PIN, beepPhase ? HIGH : LOW);
  } else if (pressed) {
    digitalWrite(BUZZER_PIN, HIGH);
  } else {
    digitalWrite(BUZZER_PIN, LOW);
  }
}

// ==================== OLED User Interface ====================
const char* motionLabel(MotionState m) {
  switch (m) {
    case MOTION_IDLE:    return "IDLE";
    case MOTION_WALKING: return "WALKING";
    case MOTION_RUNNING: return "RUNNING";
    case MOTION_JERK:    return "JERK!";
    case MOTION_FALL:    return "FALL!";
    default:             return "UNKNOWN";
  }
}

void updateOLED() {
  if (!oledOK) return;

  display.ssd1306_command(SSD1306_DISPLAYON);
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);

  if (sosActive) {
    display.fillRect(0, 0, 128, 12, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
    display.setCursor(10, 2);
    display.print("!!! SOS ALERT !!!");
    display.setTextColor(SSD1306_WHITE);

    display.setCursor(0, 16);
    display.print("CAUSE: ");
    display.println(sosReason);

    display.setCursor(0, 28);
    if (fingerDetected && currentBPM > 0) display.printf("HR: %d BPM | %.1fg", currentBPM, currentAccelG);
    else                                  display.printf("HR: -- BPM | %.1fg", currentAccelG);

    display.setCursor(0, 40);
    if (gps.location.isValid()) {
      display.printf("%.4f, %.4f", gps.location.lat(), gps.location.lng());
    } else {
      display.printf("GPS: Waiting (%u sat)", gps.satellites.isValid() ? gps.satellites.value() : 0);
    }

    display.setCursor(0, 54);
    display.print("Hold BTN 3s to Cancel");
  } else {
    display.setCursor(0, 0);
    display.print("SAFE BRACELET: ARMED");
    display.drawLine(0, 9, 128, 9, SSD1306_WHITE);

    display.setCursor(0, 13);
    if (!mpuOK) {
      display.print("ACT: IMU Offline");
    } else {
      display.printf("ACT: %-7s (%.2fg)", motionLabel(currentMotion), currentAccelG);
    }

    display.setCursor(0, 25);
    if (!maxOK) {
      display.print("HR : Sensor Offline");
    } else if (!fingerDetected) {
      display.print("HR : Place Finger");
    } else if (currentBPM == 0) {
      display.printf("HR : Stabilizing (%d/3)", ibiCount);
    } else {
      display.printf("HR : %d BPM [%s]", currentBPM, hrAnomaly ? "HIGH!" : "OK");
    }

    display.setCursor(0, 37);
    if (gps.location.isValid()) {
      display.printf("GPS: %.4f,%.4f", gps.location.lat(), gps.location.lng());
    } else if (gps.charsProcessed() < 20) {
      display.print("GPS: No UART Data");
    } else {
      display.printf("GPS: SkyView (%u sat)", gps.satellites.isValid() ? gps.satellites.value() : 0);
    }

    display.drawLine(0, 50, 128, 50, SSD1306_WHITE);
    display.setCursor(0, 54);
    if (btnDownStartMs > 0) {
      unsigned long held = millis() - btnDownStartMs;
      display.printf("Triggering SOS: %lu%%", min(100UL, (held * 100) / 1500));
    } else {
      display.print("Hold BTN 1.5s = SOS");
    }
  }

  display.display();
}

// ==================== Setup & Main Loop ====================
void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  I2C_MAIN.begin(21, 22, 400000); // Dedicated OLED bus
  I2C_MAIN.setTimeOut(15);

  I2C_HR.begin(32, 33, 100000);   // Dedicated MAX30100/30102 bus
  I2C_HR.setTimeOut(15);

  oledOK = initOLED();
  mpuOK  = initMPU();
  maxOK  = initMAX();

  Serial2.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  updateOLED();

  digitalWrite(BUZZER_PIN, HIGH);
  delay(60);
  digitalWrite(BUZZER_PIN, LOW);
}

void loop() {
  while (Serial2.available() > 0) {
    gps.encode(Serial2.read());
  }

  processButtonAndBuzzer();
  processMotion();
  processHeartRate();

  unsigned long now = millis();

  if (now - lastSensorRetry >= 2000) {
    lastSensorRetry = now;
    if (!oledOK) oledOK = initOLED();
    if (!mpuOK)  mpuOK  = initMPU();
    if (!maxOK)  maxOK  = initMAX();
  }

  if (now - lastOledMs >= 200) {
    lastOledMs = now;
    updateOLED();
  }

  if (now - lastSerialLogMs >= 1000) {
    lastSerialLogMs = now;
    Serial.printf("State:%s | Accel:%.2fg | BPM:%d (Beats:%d) | GPS_Sats:%u | SOS:%s\n",
                  motionLabel(currentMotion),
                  currentAccelG,
                  currentBPM,
                  ibiCount,
                  gps.satellites.isValid() ? gps.satellites.value() : 0,
                  sosActive ? "ACTIVE" : "OFF");
  }
}
