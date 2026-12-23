#include <TFT_eSPI.h>
#include <SPI.h>
#include <math.h>
#include <Preferences.h>
#include "esp_system.h"

TFT_eSPI tft = TFT_eSPI();
Preferences prefs;

// Complete BMS pin definitions (23 GPIOs)
const int PIN_V[4] = {36, 39, 34, 35}; // VP(B1), VN(B2), 34(B3), 35(B4)

#define PIN_NTC1 32
#define PIN_NTC2 33

#define PIN_ACS712 2
#define PIN_BUTTON 4

const int PIN_NMOS[4] = {12, 13, 14, 15};
const int PIN_PMOS[4] = {16, 17, 18, 19};

#define PIN_SAFETY_1 22
#define PIN_SAFETY_2 23
#define PIN_LOAD_SW  21

// Compile-time pin conflict check
#define BMS_PIN_USED(p) ((p)==36||(p)==39||(p)==34||(p)==35||(p)==32||(p)==33|| \
                         (p)==2 ||(p)==4 ||(p)==12||(p)==13||(p)==14||(p)==15|| \
                         (p)==16||(p)==17||(p)==18||(p)==19||(p)==21||(p)==22||(p)==23)
#if defined(TFT_BL) && (TFT_BL >= 0) && BMS_PIN_USED(TFT_BL)
  #error "TFT_BL is on a BMS pin"
#endif
#if BMS_PIN_USED(TFT_SCLK) || BMS_PIN_USED(TFT_MOSI) || BMS_PIN_USED(TFT_DC)
  #error "A TFT SPI pin (SCLK/MOSI/DC) collides with a BMS pin"
#endif
#if defined(TFT_RST) && (TFT_RST >= 0) && BMS_PIN_USED(TFT_RST)
  #error "TFT_RST collides with a BMS pin"
#endif
#if defined(TFT_CS) && (TFT_CS >= 0) && BMS_PIN_USED(TFT_CS)
  #error "TFT_CS collides with a BMS pin"
#endif
#if defined(TFT_MISO) && (TFT_MISO >= 0) && BMS_PIN_USED(TFT_MISO)
  #error "TFT_MISO collides with a BMS pin"
#endif

// Calibration & balancing constants
const float DIV_RATIO[4] = {
  (10.0f + 20.0f) / 20.0f,   // B1: 1.50
  (20.0f + 10.0f) / 10.0f,   // B2: 3.00
  (68.0f + 20.0f) / 20.0f,   // B3: 4.40
  (100.0f + 20.0f) / 20.0f   // B4: 6.00
};

// Per-node calibration: measured V / displayed V
float NODE_SCALE[4] = {1.0f, 1.0f, 1.0f, 1.0f};

const float ACS_DIV_RATIO   = (10.0f + 15.0f) / 15.0f;
const float ACS_SENSITIVITY = 0.185f;
float acsZeroV = 2.50f;

// Protection limits (trip / reconnect)
const float CELL_MAX_V         = 4.25f;
const float CELL_MAX_RECOVER_V = 4.15f;
const float CELL_MIN_V         = 2.80f;
const float CELL_MIN_RECOVER_V = 3.00f;
const float TEMP_MAX_C         = 60.0f;
const float TEMP_RECOVER_C     = 50.0f;
const float CURR_MAX_A         = 5.0f;
const int   RECOVER_READINGS   = 3;

// Valid ACS712 zero-current voltage
const float ACS_ZERO_MIN_V = 1.40f;
const float ACS_ZERO_MAX_V = 2.80f;

// State of health
const float NOMINAL_AH         = 2.50f;   // cell label
const float REST_CURR_A        = 0.05f;
const unsigned long REST_MS    = 600000;  // 10 min at rest before reading the open-circuit voltage
const float SOH_MIN_DELTA_SOC  = 30.0f;   // % of charge between two rest points

// 1 = NTC to GND, 0 = NTC to 3V3
#define NTC_TO_GND 1

#define BALANCING_ENABLED 1

const float BAL_START_V  = 0.050f;

#define BTN_MAX_VALID 3400
#define BTN1_MIN      2650
#define BTN2_MIN      2050
#define BTN3_MIN      1660
#define BTN4_MIN      1200

#define COL_BG       TFT_BLACK
#define COL_HEADER   0x018F
#define COL_ACCENT   0x07FF
#define COL_BAR_BG   0x2104
#define COL_BORDER   0x6B4D

// Live telemetry & state
float nodeV[4]  = {0, 0, 0, 0};
float cellV[4]  = {0, 0, 0, 0};
float packV     = 0.0f;
float packCurr  = 0.0f;
float packPower = 0.0f;
float packSOC   = 0.0f;
float packSOH   = -1.0f;   // -1 = not calculated yet
float tempNTC1  = 25.0f;
float tempNTC2  = 25.0f;
float deltaMv   = 0.0f;

bool safetyClosed    = false;
bool loadEnabled     = false;
bool balancingActive = false;
int  balSourceCell   = 0;
int  balTargetCell   = 0;
String faultMsg      = "NONE (SAFE)";
bool faultActive     = false;
bool overcurrLatched = false;
int  safeReadings    = 0;

int currentPage = 1;
int candidateBtn = 0;
int stableCount = 0;
bool buttonReleased = true;

unsigned long lastMeasureMs = 0;
unsigned long lastBalMs     = 0;

// Hardware helpers
void allBalancingOff() {
  for (int i = 0; i < 4; i++) {
    digitalWrite(PIN_NMOS[i], LOW);
    digitalWrite(PIN_PMOS[i], LOW);
  }
}

void setSafetyMOSFETs(bool enable) {
  safetyClosed = enable;
  digitalWrite(PIN_SAFETY_1, enable ? HIGH : LOW);
  digitalWrite(PIN_SAFETY_2, enable ? HIGH : LOW);
  if (!enable) {
    loadEnabled = false;
    digitalWrite(PIN_LOAD_SW, LOW);
    allBalancingOff();
    balancingActive = false;
  }
}

float readPinMillivolts(int pin, int samples = 16) {
  long sum = 0;
  for (int i = 0; i < samples; i++) {
    sum += analogReadMilliVolts(pin);
    delayMicroseconds(150);
  }
  return (float)sum / samples;
}

float readNTCTempC(int pin) {
  float mv = readPinMillivolts(pin, 12);
  if (mv < 50.0f || mv > 3250.0f) return NAN;
#if NTC_TO_GND
  float rNtc = 10000.0f * mv / (3300.0f - mv);
#else
  float rNtc = 10000.0f * (3300.0f / mv - 1.0f);
#endif
  float steinhart = log(rNtc / 10000.0f) / 3950.0f + 1.0f / (25.0f + 273.15f);
  return (1.0f / steinhart) - 273.15f;
}

// Protection
String findFault(float vMax, float vMin, float tMax) {
  for (int i = 0; i < 4; i++) {
    if (cellV[i] >= vMax) return "OVER-V C" + String(i + 1);
    if (cellV[i] <= vMin) return "UNDER-V C" + String(i + 1);
  }
  if (isnan(tempNTC1) || isnan(tempNTC2)) return "NTC ERROR";
  if (tempNTC1 >= tMax || tempNTC2 >= tMax) return "OVERTEMP";
  if (acsZeroV < ACS_ZERO_MIN_V || acsZeroV > ACS_ZERO_MAX_V) return "ACS ERROR";
  if (fabs(packCurr) >= CURR_MAX_A) overcurrLatched = true;
  if (overcurrLatched) return "OVERCURRENT";
  return "";
}

void updateProtection() {
  String fault = findFault(CELL_MAX_V, CELL_MIN_V, TEMP_MAX_C);

  if (fault.length() > 0) {
    if (!faultActive || fault != faultMsg) Serial.printf("!!! PROTECTION: %s\n", fault.c_str());
    faultActive = true;
    safeReadings = 0;
    faultMsg = fault;
  } else if (faultActive) {
    if (findFault(CELL_MAX_RECOVER_V, CELL_MIN_RECOVER_V, TEMP_RECOVER_C).length() == 0) safeReadings++;
    else safeReadings = 0;
    if (safeReadings >= RECOVER_READINGS) {
      faultActive = false;
      Serial.println(">>> PROTECTION CLEARED");
    }
  }

  if (!faultActive) faultMsg = "NONE (SAFE)";
  setSafetyMOSFETs(!faultActive);
}

// State of health
// Capacity = charge counted between two rest points / change in SOC
const int OCV_POINTS = 11;
const float OCV_V[OCV_POINTS]   = {3.00f, 3.45f, 3.55f, 3.60f, 3.65f, 3.70f, 3.78f, 3.88f, 3.98f, 4.08f, 4.20f};
const float OCV_SOC[OCV_POINTS] = {0, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100};

float socFromRestVoltage(float v) {
  if (v <= OCV_V[0]) return 0.0f;
  for (int i = 1; i < OCV_POINTS; i++) {
    if (v <= OCV_V[i]) {
      return OCV_SOC[i - 1] + (OCV_SOC[i] - OCV_SOC[i - 1]) * (v - OCV_V[i - 1]) / (OCV_V[i] - OCV_V[i - 1]);
    }
  }
  return 100.0f;
}

double countedAh       = 0.0;
float anchorSOC        = -1.0f;
float restCellV        = 0.0f;
unsigned long restMs   = 0;
unsigned long lastSohMs = 0;

void updateSOH() {
  unsigned long now = millis();
  unsigned long dt = now - lastSohMs;
  lastSohMs = now;

  countedAh += (double)packCurr * dt / 3600000.0;

  float avgCell = packV / 4.0f;
  if (fabs(packCurr) >= REST_CURR_A) {
    restMs = 0;
    return;
  }
  restCellV = (restMs == 0) ? avgCell : 0.95f * restCellV + 0.05f * avgCell;
  restMs += dt;
  if (restMs < REST_MS) return;

  float soc = socFromRestVoltage(restCellV);
  if (anchorSOC < 0.0f) {
    anchorSOC = soc;
    countedAh = 0.0;
    return;
  }

  float deltaSOC = soc - anchorSOC;
  if (fabs(deltaSOC) < SOH_MIN_DELTA_SOC) return;

  float capacityAh = (float)countedAh / (deltaSOC / 100.0f);
  float soh = capacityAh / NOMINAL_AH * 100.0f;
  if (soh > 20.0f && soh < 120.0f) {
    soh = min(soh, 100.0f);
    packSOH = (packSOH < 0.0f) ? soh : 0.7f * packSOH + 0.3f * soh;
    prefs.putFloat("soh", packSOH);
    Serial.printf(">>> CAPACITY %.2f Ah, SOH %.1f %%\n", capacityAh, packSOH);
  }
  anchorSOC = soc;
  countedAh = 0.0;
}

// Sensor acquisition & cell calculation
void readAllSensors() {
  allBalancingOff();
  delayMicroseconds(100);

  for (int i = 0; i < 4; i++) {
    float pinV = readPinMillivolts(PIN_V[i], 32) / 1000.0f;
    nodeV[i] = pinV * DIV_RATIO[i] * NODE_SCALE[i];
  }

  cellV[0] = nodeV[0];
  cellV[1] = nodeV[1] - nodeV[0];
  cellV[2] = nodeV[2] - nodeV[1];
  cellV[3] = nodeV[3] - nodeV[2];
  packV    = nodeV[3];

  tempNTC1 = readNTCTempC(PIN_NTC1);
  tempNTC2 = readNTCTempC(PIN_NTC2);

  float acsPinV = readPinMillivolts(PIN_ACS712, 20) / 1000.0f;
  float acsOutV = acsPinV * ACS_DIV_RATIO;
  packCurr = (acsOutV - acsZeroV) / ACS_SENSITIVITY;
  if (fabs(packCurr) < 0.04f) packCurr = 0.0f;
  packPower = packV * fabs(packCurr);

  int minIdx = 0, maxIdx = 0;
  for (int i = 1; i < 4; i++) {
    if (cellV[i] < cellV[minIdx]) minIdx = i;
    if (cellV[i] > cellV[maxIdx]) maxIdx = i;
  }
  balSourceCell = maxIdx;
  balTargetCell = minIdx;
  deltaMv = (cellV[maxIdx] - cellV[minIdx]) * 1000.0f;

  float avgCell = packV / 4.0f;
  packSOC = constrain(((avgCell - 3.00f) / 1.20f) * 100.0f, 0.0f, 100.0f);

  updateSOH();
  updateProtection();

  Serial.printf("[BMS] N1:%.2f N2:%.2f N3:%.2f N4:%.2f | C1:%.3f C2:%.3f C3:%.3f C4:%.3f | I:%+.2fA | T1:%.1f T2:%.1f | %s\n",
                nodeV[0], nodeV[1], nodeV[2], nodeV[3],
                cellV[0], cellV[1], cellV[2], cellV[3], packCurr,
                tempNTC1, tempNTC2, faultMsg.c_str());
}

// Flying-capacitor active balancing
void runBalancingPulse() {
  if (!BALANCING_ENABLED || !safetyClosed || (deltaMv / 1000.0f) < BAL_START_V) {
    allBalancingOff();
    balancingActive = false;
    return;
  }

  balancingActive = true;

  allBalancingOff();
  delayMicroseconds(50);
  digitalWrite(PIN_NMOS[balSourceCell], HIGH);
  digitalWrite(PIN_PMOS[balSourceCell], HIGH);
  delay(2);

  allBalancingOff();
  delayMicroseconds(50);

  digitalWrite(PIN_NMOS[balTargetCell], HIGH);
  digitalWrite(PIN_PMOS[balTargetCell], HIGH);
  delay(2);

  allBalancingOff();
}

// TFT UI (4 screens)
void drawChrome(const char* title, int page) {
  tft.fillScreen(COL_BG);
  tft.fillRect(0, 0, 240, 32, COL_HEADER);
  tft.drawFastHLine(0, 32, 240, COL_ACCENT);
  tft.setTextFont(2);
  tft.setTextColor(TFT_WHITE, COL_HEADER);
  tft.setTextPadding(0);
  tft.drawString(title, 10, 8);

  char pageTag[8];
  snprintf(pageTag, sizeof(pageTag), "[%d/4]", page);
  tft.setTextColor(COL_ACCENT, COL_HEADER);
  tft.drawRightString(pageTag, 232, 8, 2);

  tft.drawFastHLine(0, 215, 240, COL_BORDER);
  const char* labels[4] = {"1:SOC", "2:CELL", "3:PWR", "4:TMP"};
  for (int i = 0; i < 4; i++) {
    int x = i * 60;
    bool active = (page == i + 1);
    tft.fillRect(x, 216, 60, 24, active ? COL_HEADER : COL_BG);
    tft.setTextColor(active ? COL_ACCENT : TFT_DARKGREY, active ? COL_HEADER : COL_BG);
    tft.drawCentreString(labels[i], x + 30, 220, 2);
  }
}

void drawStaticPage(int page) {
  switch (page) {
    case 1:
      drawChrome("PACK OVERVIEW", 1);
      tft.drawRoundRect(14, 70, 114, 38, 4, TFT_WHITE);
      tft.fillRect(128, 81, 6, 16, TFT_WHITE);
      tft.setTextFont(2);
      tft.setTextColor(TFT_LIGHTGREY, COL_BG);
      tft.drawString("Pack Voltage :", 14, 126);
      tft.drawString("Pack Health  :", 14, 152);
      tft.drawString("Active Bal.  :", 14, 178);
      break;
    case 2:
      drawChrome("CELL VOLTAGES (4S)", 2);
      tft.setTextFont(2);
      tft.setTextColor(TFT_LIGHTGREY, COL_BG);
      for (int i = 0; i < 4; i++) {
        int y = 46 + i * 34;
        char lbl[8];
        snprintf(lbl, sizeof(lbl), "C%d:", i + 1);
        tft.drawString(lbl, 10, y);
        tft.drawRect(38, y + 1, 116, 15, COL_BORDER);
      }
      tft.drawFastHLine(10, 180, 220, COL_BORDER);
      tft.drawString("Spread :", 10, 190);
      break;
    case 3:
      drawChrome("POWER & CURRENT", 3);
      tft.setTextFont(2);
      tft.setTextColor(COL_ACCENT, COL_BG);
      tft.drawString("LIVE CURRENT (ACS712)", 14, 44);
      tft.drawString("LIVE POWER DRAW", 14, 104);
      tft.drawFastHLine(14, 162, 212, COL_BORDER);
      tft.setTextColor(TFT_LIGHTGREY, COL_BG);
      tft.drawString("Cycle Mode :", 14, 170);
      tft.drawString("Safety MOS :", 14, 192);
      break;
    case 4:
      drawChrome("THERMAL & STATUS", 4);
      tft.setTextFont(2);
      tft.setTextColor(TFT_LIGHTGREY, COL_BG);
      tft.drawString("NTC 1 (C1-C2):", 14, 44);
      tft.drawRect(14, 65, 212, 14, COL_BORDER);
      tft.drawString("NTC 2 (C3-C4):", 14, 92);
      tft.drawRect(14, 113, 212, 14, COL_BORDER);
      tft.drawFastHLine(14, 140, 212, COL_BORDER);
      tft.drawString("Cutoff Limit :", 14, 148);
      tft.drawString("Bal. Bus     :", 14, 170);
      tft.drawString("System Fault :", 14, 192);
      {
        char lim[16];
        snprintf(lim, sizeof(lim), "%.1f C", TEMP_MAX_C);
        tft.setTextColor(TFT_YELLOW, COL_BG);
        tft.drawString(lim, 130, 148);
      }
      break;
  }
}

void updateDynamicPage(int page) {
  char buf[32];

  if (page == 1) {
    const char* modeStr = (packCurr > 0.05f) ? "CHARGING (CV/CC)" : (packCurr < -0.05f ? "DISCHARGING" : "STANDBY / IDLE");
    uint16_t modeCol = (packCurr > 0.05f) ? TFT_GREEN : (packCurr < -0.05f ? TFT_ORANGE : COL_ACCENT);

    tft.setTextFont(2);
    tft.setTextColor(modeCol, COL_BG);
    tft.setTextPadding(212);
    tft.drawString(modeStr, 14, 44);

    uint16_t socCol = (packSOC > 50) ? TFT_GREEN : (packSOC > 20 ? TFT_YELLOW : TFT_RED);
    int fillW = (int)((packSOC / 100.0f) * 106.0f);
    tft.fillRect(18, 74, 106, 30, COL_BAR_BG);
    if (fillW > 0) tft.fillRect(18, 74, fillW, 30, socCol);

    snprintf(buf, sizeof(buf), "%.0f%%", packSOC);
    tft.setTextFont(4);
    tft.setTextColor(TFT_WHITE, COL_BG);
    tft.setTextPadding(84);
    tft.drawString(buf, 144, 77);

    tft.setTextFont(2);
    tft.setTextPadding(105);
    snprintf(buf, sizeof(buf), "%.2f V", packV);
    tft.setTextColor(TFT_WHITE, COL_BG);
    tft.drawString(buf, 128, 126);

    if (packSOH < 0.0f) {
      snprintf(buf, sizeof(buf), "LEARNING");
      tft.setTextColor(TFT_DARKGREY, COL_BG);
    } else {
      snprintf(buf, sizeof(buf), "%.1f %%", packSOH);
      tft.setTextColor(packSOH >= 80.0f ? TFT_GREEN : (packSOH >= 60.0f ? TFT_YELLOW : TFT_RED), COL_BG);
    }
    tft.drawString(buf, 128, 152);

    if (balancingActive) {
      snprintf(buf, sizeof(buf), "ON C%d->C%d", balSourceCell + 1, balTargetCell + 1);
      tft.setTextColor(COL_ACCENT, COL_BG);
    } else {
      snprintf(buf, sizeof(buf), BALANCING_ENABLED ? "STANDBY" : "DISABLED");
      tft.setTextColor(TFT_DARKGREY, COL_BG);
    }
    tft.drawString(buf, 128, 178);
    tft.setTextPadding(0);
  }
  else if (page == 2) {
    tft.setTextFont(2);
    for (int i = 0; i < 4; i++) {
      int y = 46 + i * 34;
      float norm = constrain((cellV[i] - 2.80f) / 1.40f, 0.0f, 1.0f);
      int fillW = (int)(norm * 112.0f);

      uint16_t barCol = TFT_GREEN;
      if (cellV[i] < 3.20f) barCol = TFT_ORANGE;
      if (balancingActive && (i == balSourceCell || i == balTargetCell)) barCol = COL_ACCENT;

      tft.fillRect(40, y + 3, 112, 11, COL_BAR_BG);
      if (fillW > 0) tft.fillRect(40, y + 3, fillW, 11, barCol);

      snprintf(buf, sizeof(buf), "%.3f V", cellV[i]);
      tft.setTextColor(TFT_WHITE, COL_BG);
      tft.setTextPadding(72);
      tft.drawString(buf, 162, y);
    }

    snprintf(buf, sizeof(buf), "%.0f mV", deltaMv);
    tft.setTextColor((deltaMv > 50.0f) ? TFT_YELLOW : TFT_GREEN, COL_BG);
    tft.setTextPadding(65);
    tft.drawString(buf, 75, 190);

    if (balancingActive) {
      snprintf(buf, sizeof(buf), "C%d->C%d", balSourceCell + 1, balTargetCell + 1);
      tft.setTextColor(COL_ACCENT, COL_BG);
    } else {
      bool level = (deltaMv / 1000.0f) < BAL_START_V;
      snprintf(buf, sizeof(buf), level ? "BALANCED" : (BALANCING_ENABLED ? "WAITING" : "BAL. OFF"));
      tft.setTextColor(level ? TFT_GREEN : TFT_DARKGREY, COL_BG);
    }
    tft.setTextPadding(85);
    tft.drawString(buf, 148, 190);
    tft.setTextPadding(0);
  }
  else if (page == 3) {
    uint16_t currCol = (packCurr > 0.05f) ? TFT_GREEN : (packCurr < -0.05f ? TFT_ORANGE : TFT_WHITE);
    snprintf(buf, sizeof(buf), "%+.2f A", packCurr);
    tft.setTextFont(4);
    tft.setTextColor(currCol, COL_BG);
    tft.setTextPadding(180);
    tft.drawString(buf, 20, 66);

    snprintf(buf, sizeof(buf), "%.2f W", packPower);
    tft.setTextColor(TFT_WHITE, COL_BG);
    tft.drawString(buf, 20, 126);

    tft.setTextFont(2);
    tft.setTextPadding(115);
    const char* cycleStr = (packCurr > 0.05f) ? "CHARGE" : (packCurr < -0.05f ? "DISCHARGE" : "IDLE");
    uint16_t cycleCol = (packCurr > 0.05f) ? TFT_GREEN : (packCurr < -0.05f ? TFT_ORANGE : TFT_LIGHTGREY);
    tft.setTextColor(cycleCol, COL_BG);
    tft.drawString(cycleStr, 112, 170);

    tft.setTextColor(safetyClosed ? TFT_GREEN : TFT_RED, COL_BG);
    tft.drawString(safetyClosed ? "CLOSED (OK)" : "OPEN (TRIP)", 112, 192);
    tft.setTextPadding(0);
  }
  else if (page == 4) {
    tft.setTextFont(2);
    float temps[2] = {tempNTC1, tempNTC2};
    int textY[2] = {44, 92};
    int barY[2]  = {67, 115};

    for (int i = 0; i < 2; i++) {
      bool bad = isnan(temps[i]);
      uint16_t tCol = (bad || temps[i] >= 50.0f) ? TFT_RED : (temps[i] >= 35.0f ? TFT_ORANGE : TFT_GREEN);
      if (bad) snprintf(buf, sizeof(buf), "ERROR");
      else     snprintf(buf, sizeof(buf), "%.1f C", temps[i]);
      tft.setTextColor(tCol, COL_BG);
      tft.setTextPadding(70);
      tft.drawString(buf, 155, textY[i]);

      float norm = bad ? 0.0f : constrain((temps[i] - 20.0f) / 45.0f, 0.0f, 1.0f);
      int fillW = (int)(norm * 208.0f);
      tft.fillRect(16, barY[i], 208, 10, COL_BAR_BG);
      if (fillW > 0) tft.fillRect(16, barY[i], fillW, 10, tCol);
    }

    tft.setTextPadding(100);
    tft.setTextColor(balancingActive ? COL_ACCENT : TFT_DARKGREY, COL_BG);
    tft.drawString(balancingActive ? "ACTIVE" : (BALANCING_ENABLED ? "IDLE" : "DISABLED"), 130, 170);

    tft.setTextColor(faultActive ? TFT_RED : TFT_GREEN, COL_BG);
    tft.drawString(faultMsg.c_str(), 130, 192);
    tft.setTextPadding(0);
  }
}

// Calibrated button ladder (GPIO 4)
int readRawButtonADC() {
  long sum = 0;
  for (int i = 0; i < 8; i++) {
    sum += analogRead(PIN_BUTTON);
    delayMicroseconds(150);
  }
  return (int)(sum / 8);
}

int classifyButton(int adc) {
  if (adc > BTN_MAX_VALID) return 0;
  if (adc >= BTN1_MIN) return 1;
  if (adc >= BTN2_MIN) return 2;
  if (adc >= BTN3_MIN) return 3;
  if (adc >= BTN4_MIN) return 4;
  return 0;
}

// Setup & main loop
void setup() {
  Serial.begin(115200);
  delay(300);

  esp_reset_reason_t rr = esp_reset_reason();
  const char* rrStr = "OTHER";
  switch (rr) {
    case ESP_RST_POWERON:  rrStr = "POWER-ON";  break;
    case ESP_RST_BROWNOUT: rrStr = "BROWNOUT (supply voltage too low!)"; break;
    case ESP_RST_PANIC:    rrStr = "PANIC / CRASH"; break;
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:      rrStr = "WATCHDOG"; break;
    case ESP_RST_SW:       rrStr = "SOFTWARE"; break;
    case ESP_RST_EXT:      rrStr = "EXTERNAL (EN pin)"; break;
    default: break;
  }
  Serial.printf("\n=== BOOT === reset reason: %s\n", rrStr);
  Serial.printf("TFT pins -> SCLK:%d MOSI:%d DC:%d RST:%d CS:%d\n",
                TFT_SCLK, TFT_MOSI, TFT_DC, TFT_RST, TFT_CS);

  prefs.begin("bms", false);
  packSOH = prefs.getFloat("soh", -1.0f);

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  for (int i = 0; i < 4; i++) {
    pinMode(PIN_NMOS[i], OUTPUT);
    pinMode(PIN_PMOS[i], OUTPUT);
  }
  allBalancingOff();

  pinMode(PIN_SAFETY_1, OUTPUT);
  pinMode(PIN_SAFETY_2, OUTPUT);
  pinMode(PIN_LOAD_SW,  OUTPUT);
  digitalWrite(PIN_SAFETY_1, LOW);
  digitalWrite(PIN_SAFETY_2, LOW);
  digitalWrite(PIN_LOAD_SW,  LOW);

  delay(200);
  acsZeroV = (readPinMillivolts(PIN_ACS712, 32) / 1000.0f) * ACS_DIV_RATIO;
  Serial.printf("ACS712 Zero Calibrated: %.3f V\n", acsZeroV);

  tft.init();
  tft.setRotation(1);
  Serial.println("TFT init done");

  tft.fillScreen(TFT_RED);   delay(250);
  tft.fillScreen(TFT_GREEN); delay(250);
  tft.fillScreen(TFT_BLUE);  delay(250);
  tft.fillScreen(COL_BG);

  lastSohMs = millis();
  readAllSensors();
  drawStaticPage(currentPage);
  updateDynamicPage(currentPage);
  Serial.println("=== 4S BMS READY (Serial: 'L' = toggle load, 'R' = reset overcurrent) ===");
}

void loop() {
  if (Serial.available()) {
    char c = toupper(Serial.read());
    if (c == 'L' && safetyClosed) {
      loadEnabled = !loadEnabled;
      digitalWrite(PIN_LOAD_SW, loadEnabled ? HIGH : LOW);
      Serial.printf(">>> DUMMY LOAD %s\n", loadEnabled ? "ON" : "OFF");
      updateDynamicPage(currentPage);
    } else if (c == 'L') {
      Serial.printf(">>> LOAD BLOCKED: %s\n", faultMsg.c_str());
    } else if (c == 'R') {
      overcurrLatched = false;
      Serial.println(">>> OVERCURRENT RESET REQUESTED");
    }
  }

  int rawAdc = readRawButtonADC();
  int btn = classifyButton(rawAdc);

  if (btn == candidateBtn) {
    if (stableCount < 4) stableCount++;
  } else {
    candidateBtn = btn;
    stableCount = 1;
  }

  if (stableCount == 3) {
    if (candidateBtn == 0) {
      buttonReleased = true;
    } else if (buttonReleased) {
      buttonReleased = false;
      if (candidateBtn != currentPage) {
        currentPage = candidateBtn;
        drawStaticPage(currentPage);
        updateDynamicPage(currentPage);
      }
    }
  }

  if (millis() - lastBalMs >= 50) {
    lastBalMs = millis();
    runBalancingPulse();
  }

  if (millis() - lastMeasureMs >= 1000) {
    lastMeasureMs = millis();
    readAllSensors();
    updateDynamicPage(currentPage);
  }

  delay(15);
}