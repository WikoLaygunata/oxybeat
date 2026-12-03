#include <Wire.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "MAX30105.h"
// OXYBEAT v3.3 - Autokorelasi 4 detik + Linear Detrending + IoT ThingSpeak

// ===================== KONFIGURASI WIFI & THINGSPEAK =====================
const char* WIFI_SSID      = "sunardi ho";     // Wajib jaringan 2.4 GHz (ESP32 tidak mendukung 5 GHz)
const char* WIFI_PASSWORD  = "88888888"; // Isi "" jika WiFi tanpa password
const char* TS_API_KEY     = "OT5TLEMB0B4P3EG2";   // Write API Key ThingSpeak
const char* TS_SERVER      = "http://api.thingspeak.com/update";
const uint32_t TS_INTERVAL_MS = 16000;             // Jeda minimal akun gratis ThingSpeak (> 15 detik)

// ===================== KONFIGURASI OLED & I2C =====================
#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT 64
#define OLED_RESET    -1
#define OLED_ADDRESS  0x3C

const uint32_t I2C_CLOCK_HZ    = 100000;  // Clock bus untuk sensor (stabil di breadboard)
const uint32_t OLED_CLOCK_SEND = 400000;  // Clock hanya saat mengirim frame ke OLED

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET,
                         OLED_CLOCK_SEND, I2C_CLOCK_HZ);
MAX30105 particleSensor;

#define DEBUG_HR 1   // 1 = cetak hasil tiap analisis ke Serial, 0 = matikan

// ===================== PARAMETER UMUM =====================
const uint32_t SAMPLE_PERIOD_MS    = 10;      // 200Hz / avg 2 = 100Hz -> 10 ms per sampel
const long     FINGER_THRESHOLD    = 15000;   // IR minimal agar dianggap ada jari
const uint16_t FINGER_LOST_SAMPLES = 150;     // Jari dianggap lepas setelah 1,5 detik IR rendah
const uint16_t SETTLE_SAMPLES      = 250;     // 2.5 detik kalibrasi Auto-AGC LED
const uint32_t VALUE_UPDATE_MS     = 1500;    // Analisis & update angka tiap 1.5 detik
const uint32_t DISPLAY_MS          = 500;     // Refresh layar & serial
const float    MAX_BPM_STEP        = 2.5;     // Perubahan BPM maksimal per update
const float    MAX_SPO2_STEP       = 1.5;     // Kecepatan penyesuaian SpO2

// ===================== PARAMETER LED (arus rendah = sensor awet) =====================
const byte LED_START_AMP      = 0x1F;   // ~6.2 mA saat mengukur
const byte LED_STANDBY_IR_AMP = 0x1F;   // IR saja untuk deteksi jari; Red MATI saat standby
const byte MIN_LED_AMP        = 0x0A;   // ~2.0 mA
const byte MAX_LED_AMP        = 0x3F;   // ~12.6 mA (aman untuk modul & regulator)
const byte AGC_STEP           = 2;

const long AGC_TARGET_LOW     = 40000;
const long AGC_TARGET_HIGH    = 100000;
const uint16_t AGC_EVAL_SAMPLES = 15;   // Evaluasi tiap 150 ms

const long     SAT_LEVEL         = 200000;
const long     WEAK_LEVEL        = 25000;
const uint16_t OUT_BAND_SAMPLES  = 50;

// ===================== PARAMETER FILTER & ANALISIS BPM =====================
const uint16_t WINDOW_SAMPLES    = 400;    // Jendela analisis 4 detik
const uint16_t LAG_MIN           = 43;     // Maksimal ~140 BPM (blokir harmonik T/2)
const uint16_t LAG_MAX           = 120;    // Minimal 50 BPM (blokir subharmonik 2T)
const float    DC_ALPHA          = 0.04f;  // High-pass ~0.6 Hz
const float    LP_ALPHA          = 0.20f;  // Low-pass 2 tahap ~2.5 Hz
const uint16_t FILTER_WARMUP_SAMPLES = 50;
const float    MOTION_RATIO      = 0.10f;
const float    HR_MIN_QUALITY    = 0.35f;
const float    HR_INSTANT_QUALITY = 0.50f;
const float    PEAK_PICK_RATIO   = 0.75f;
const float    HR_JUMP_RATIO     = 0.25f;
const byte     HR_BUF            = 5;
const byte     MIN_HR_EST        = 2;

// ===================== PARAMETER SPO2 =====================
const float SPO2_MIN_VALID = 85.0f;
const float AC_IR_MIN      = 30.0f;
const float AC_IR_SPO2_MIN = 150.0f;
const float AC_RED_MIN     = 10.0f;
const byte  SPO2_BUF       = 6;
const byte  MIN_SPO2_EST   = 1;

// ===================== TIMEOUT & PROTEKSI =====================
const uint32_t HR_TIMEOUT_MS      = 10000;
const uint32_t SPO2_TIMEOUT_MS    = 12000;
const uint32_t SENSOR_TIMEOUT_MS  = 2000;
const uint32_t TEMP_INTERVAL_MS   = 15000;
const float    TEMP_WARN_C        = 45.0f;
const uint32_t STANDBY_DIM_MS     = 60000;

// ===================== VARIABEL LED =====================
byte redLedAmp = LED_START_AMP;
byte irLedAmp  = LED_START_AMP;
uint16_t agcSampleCount = 0;
uint16_t outBandCount = 0;

// ===================== VARIABEL FILTER & JENDELA =====================
float dcIr = 0, dcRed = 0;
float lpIr1 = 0, lpIr2 = 0, lpRed1 = 0, lpRed2 = 0;
float prevAcIr = 0;
bool  filtReset = true;
uint16_t filtWarm = 0;

float winIr[WINDOW_SAMPLES];
float winRed[WINDOW_SAMPLES];
uint16_t winHead = 0;
uint16_t winCount = 0;

float linBuf[WINDOW_SAMPLES];
float sqPre[WINDOW_SAMPLES + 1];
float acorr[LAG_MAX + 2];

// ===================== VARIABEL HASIL & IOT =====================
float hrBuf[HR_BUF];
byte hrCount = 0;
byte hrIdx = 0;
byte hrReject = 0;
float bpmTarget = 0;
float lastQuality = 0;
uint32_t lastValidHrSample = 0;

float spo2Buf[SPO2_BUF];
byte spo2Count = 0;
byte spo2Idx = 0;
float spo2Target = 0;
uint32_t lastValidSpo2Sample = 0;

float shownBpm = 0;
float shownSpo2 = 0;

bool beatIndicator = false;
uint32_t lastPulseVisSample = 0;

unsigned long lastThingSpeakMs = 0;
unsigned long lastUploadBadgeMs = 0;
bool hasSentInSession = false;

// ===================== STATE UMUM =====================
uint32_t sampleCounter = 0;
uint32_t settleStartSample = 0;
uint16_t lowIrCount = 0;
bool fingerPresent = false;
bool inDropout = false;
bool oledDimmed = false;
unsigned long lastDisplayUpdate = 0;
unsigned long lastValueUpdate = 0;
unsigned long lastSampleMs = 0;
unsigned long lastRetryMs = 0;
unsigned long lastTempMs = 0;
unsigned long standbySinceMs = 0;
long lastIr = 0;
long lastRed = 0;

// ===================== FUNGSI BANTU =====================
float medianOf(const float *src, byte n) {
  float tmp[8];
  for (byte i = 0; i < n; i++) tmp[i] = src[i];
  for (byte i = 1; i < n; i++) {
    float key = tmp[i];
    int j = i - 1;
    while (j >= 0 && tmp[j] > key) {
      tmp[j + 1] = tmp[j];
      j--;
    }
    tmp[j + 1] = key;
  }
  if (n % 2) return tmp[n / 2];
  return (tmp[n / 2 - 1] + tmp[n / 2]) / 2.0f;
}

void restartWindow() {
  winCount = 0;
  winHead = 0;
  filtReset = true;
  filtWarm = 0;
}

void resetSensorData() {
  hrCount = 0;
  hrIdx = 0;
  hrReject = 0;
  bpmTarget = 0;
  lastQuality = 0;
  spo2Count = 0;
  spo2Idx = 0;
  spo2Target = 0;
  shownBpm = 0;
  shownSpo2 = 0;
  agcSampleCount = 0;
  outBandCount = 0;
  inDropout = false;
  hasSentInSession = false;
  restartWindow();
}

void setLedStandby() {
  redLedAmp = 0;
  irLedAmp  = LED_STANDBY_IR_AMP;
  particleSensor.setPulseAmplitudeRed(redLedAmp);
  particleSensor.setPulseAmplitudeIR(irLedAmp);
}

void setLedMeasure() {
  redLedAmp = LED_START_AMP;
  irLedAmp  = LED_START_AMP;
  particleSensor.setPulseAmplitudeRed(redLedAmp);
  particleSensor.setPulseAmplitudeIR(irLedAmp);
}

void flushSamples() {
  particleSensor.clearFIFO();
  while (particleSensor.available()) particleSensor.nextSample();
}

bool initSensor() {
  if (!particleSensor.begin(Wire, I2C_SPEED_STANDARD)) return false;

  byte sampleAverage = 2;     // 200Hz / 2 = 100Hz efektif
  byte ledMode = 2;           // Red + IR
  int sampleRate = 200;
  int pulseWidth = 411;
  int adcRange = 4096;

  particleSensor.setup(LED_START_AMP, sampleAverage, ledMode, sampleRate, pulseWidth, adcRange);
  setLedStandby();
  return true;
}

// ===================== WIFI & THINGSPEAK =====================
void connectWiFi() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(10, 20);
  display.println(F("Menghubungkan WiFi..."));
  display.setCursor(10, 34);
  display.println(WIFI_SSID);
  display.display();

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  Serial.print(F("[WIFI] Menghubungkan ke "));
  Serial.print(WIFI_SSID);

  // Batasi maksimal 8 detik agar alat tetap jalan jika WiFi tidak tersedia
  uint8_t attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 16) {
    delay(500);
    Serial.print(F("."));
    attempts++;
  }
  Serial.println();

  display.clearDisplay();
  display.setCursor(10, 20);
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print(F("[WIFI] Terhubung! IP: "));
    Serial.println(WiFi.localIP());
    display.println(F("WiFi Terhubung!"));
    display.setCursor(10, 34);
    display.print(F("IP: "));
    display.println(WiFi.localIP());
  } else {
    Serial.println(F("[WIFI] Gagal/Timeout, lanjut mode lokal."));
    display.println(F("WiFi Offline"));
    display.setCursor(10, 34);
    display.println(F("Mode Lokal Aktif"));
  }
  display.display();
  delay(1500);
}

void sendToThingSpeak(int bpm, int spo2) {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println(F("[IOT] WiFi terputus, mencoba reconnect..."));
    WiFi.reconnect();
    return;
  }

  HTTPClient http;
  http.setTimeout(3000); // Maksimal tunggu server 3 detik agar sensor tidak hang

  String url = String(TS_SERVER) + "?api_key=" + String(TS_API_KEY) +
               "&field1=" + String(bpm) + "&field2=" + String(spo2);

  Serial.print(F("[IOT] Mengirim ke ThingSpeak -> BPM="));
  Serial.print(bpm);
  Serial.print(F(", SpO2="));
  Serial.print(spo2);
  Serial.println(F("%"));

  http.begin(url);
  int httpCode = http.GET();

  if (httpCode > 0) {
    String payload = http.getString();
    Serial.print(F("[IOT] Berhasil! HTTP="));
    Serial.print(httpCode);
    Serial.print(F(" | Entry ID="));
    Serial.println(payload);
    if (httpCode == 200 && payload != "0") {
      lastUploadBadgeMs = millis();
    }
  } else {
    Serial.print(F("[IOT] Gagal kirim: "));
    Serial.println(http.errorToString(httpCode));
  }
  http.end();

  // Bersihkan sampel FIFO yang menumpuk selama proses HTTP GET dan mulai ulang jendela
  flushSamples();
  restartWindow();
  lastSampleMs = millis();
}

// ===================== DETEKSI JARI & AUTO-AGC =====================
bool updateFingerState(long ir) {
  if (ir >= FINGER_THRESHOLD) {
    lowIrCount = 0;
    if (!fingerPresent) {
      fingerPresent = true;
      resetSensorData();
      setLedMeasure();
      flushSamples();
      settleStartSample = sampleCounter;
      lastValidHrSample = sampleCounter;
      lastValidSpo2Sample = sampleCounter;
    }
  } else if (fingerPresent) {
    if (++lowIrCount >= FINGER_LOST_SAMPLES) {
      fingerPresent = false;
      resetSensorData();
      setLedStandby();
      standbySinceMs = millis();
    }
  }
  return fingerPresent;
}

int8_t agcDirection(long value, byte amp) {
  if (value > AGC_TARGET_HIGH && amp > MIN_LED_AMP) return -1;
  if (value < AGC_TARGET_LOW  && amp < MAX_LED_AMP) return +1;
  return 0;
}

void runAutoAGC(long redValue, long irValue) {
  if (++agcSampleCount < AGC_EVAL_SAMPLES) return;
  agcSampleCount = 0;

  int8_t dIr  = agcDirection(irValue, irLedAmp);
  int8_t dRed = agcDirection(redValue, redLedAmp);
  if (dIr == 0 && dRed == 0) return;

  irLedAmp  = (byte)constrain((int)irLedAmp  + dIr  * AGC_STEP, MIN_LED_AMP, MAX_LED_AMP);
  redLedAmp = (byte)constrain((int)redLedAmp + dRed * AGC_STEP, MIN_LED_AMP, MAX_LED_AMP);
  particleSensor.setPulseAmplitudeIR(irLedAmp);
  particleSensor.setPulseAmplitudeRed(redLedAmp);
}

bool signalOutOfBand(long redValue, long irValue) {
  int8_t dIr  = agcDirection(irValue, irLedAmp);
  int8_t dRed = agcDirection(redValue, redLedAmp);
  bool irBad  = (dIr  < 0 && irValue  > SAT_LEVEL) || (dIr  > 0 && irValue  < WEAK_LEVEL);
  bool redBad = (dRed < 0 && redValue > SAT_LEVEL) || (dRed > 0 && redValue < WEAK_LEVEL);
  return irBad || redBad;
}

// ===================== FILTER & JENDELA =====================
void pushSample(long red, long ir) {
  float x = (float)ir;
  float y = (float)red;

  if (filtReset) {
    dcIr = x;
    dcRed = y;
    lpIr1 = lpIr2 = lpRed1 = lpRed2 = 0;
    prevAcIr = 0;
    filtReset = false;
    filtWarm = 0;
    return;
  }

  if (fabsf(x - dcIr) > MOTION_RATIO * dcIr) {
    restartWindow();
    return;
  }

  dcIr  += DC_ALPHA * (x - dcIr);
  dcRed += DC_ALPHA * (y - dcRed);

  float hpIr  = x - dcIr;
  float hpRed = y - dcRed;

  lpIr1  += LP_ALPHA * (hpIr  - lpIr1);
  lpIr2  += LP_ALPHA * (lpIr1 - lpIr2);
  lpRed1 += LP_ALPHA * (hpRed - lpRed1);
  lpRed2 += LP_ALPHA * (lpRed1 - lpRed2);

  float acIr  = lpIr2;
  float acRed = lpRed2;

  if (filtWarm < FILTER_WARMUP_SAMPLES) {
    filtWarm++;
    prevAcIr = acIr;
    return;
  }

  winIr[winHead]  = acIr;
  winRed[winHead] = acRed;
  winHead = (winHead + 1) % WINDOW_SAMPLES;
  if (winCount < WINDOW_SAMPLES) winCount++;

  if (prevAcIr < 0 && acIr >= 0 && (sampleCounter - lastPulseVisSample) > 30) {
    beatIndicator = !beatIndicator;
    lastPulseVisSample = sampleCounter;
  }
  prevAcIr = acIr;
}

// ===================== ANALISIS JENDELA =====================
void updateSpO2(float acIr, float acRed) {
  if (dcIr <= 0 || dcRed <= 0 || acIr < AC_IR_SPO2_MIN || acRed < AC_RED_MIN) return;

  float R = (acRed / dcRed) / (acIr / dcIr);
  float raw = 110.0f - 25.0f * R;

  if (R > 0.25f && R < 1.3f && raw >= SPO2_MIN_VALID) {
    if (raw > 100.0f) raw = 100.0f;
    spo2Buf[spo2Idx] = raw;
    spo2Idx = (spo2Idx + 1) % SPO2_BUF;
    if (spo2Count < SPO2_BUF) spo2Count++;
    if (spo2Count >= MIN_SPO2_EST) {
      spo2Target = medianOf(spo2Buf, spo2Count);
      lastValidSpo2Sample = sampleCounter;
    }
  }
}

bool analyzeWindow(float &bpmOut, float &qualityOut) {
  if (winCount < WINDOW_SAMPLES) return false;

  float sumI = 0, sumR = 0;
  for (uint16_t i = 0; i < WINDOW_SAMPLES; i++) {
    uint16_t k = (winHead + i) % WINDOW_SAMPLES;
    linBuf[i] = winIr[k];
    sumI += winIr[k];
    sumR += winRed[k];
  }
  float meanI = sumI / WINDOW_SAMPLES;
  float meanR = sumR / WINDOW_SAMPLES;

  const float halfN = 0.5f * (WINDOW_SAMPLES - 1);
  const float denomIdx = (float)WINDOW_SAMPLES * ((float)WINDOW_SAMPLES * WINDOW_SAMPLES - 1.0f) / 12.0f;
  float numSlopeI = 0, numSlopeR = 0;
  for (uint16_t i = 0; i < WINDOW_SAMPLES; i++) {
    linBuf[i] -= meanI;
    float vRed = winRed[(winHead + i) % WINDOW_SAMPLES] - meanR;
    float di = (float)i - halfN;
    numSlopeI += di * linBuf[i];
    numSlopeR += di * vRed;
  }
  float slopeI = numSlopeI / denomIdx;
  float slopeR = numSlopeR / denomIdx;

  sqPre[0] = 0;
  float eRed = 0;
  for (uint16_t i = 0; i < WINDOW_SAMPLES; i++) {
    float di = (float)i - halfN;
    linBuf[i] -= slopeI * di;
    sqPre[i + 1] = sqPre[i] + linBuf[i] * linBuf[i];

    float vRed = (winRed[(winHead + i) % WINDOW_SAMPLES] - meanR) - slopeR * di;
    eRed += vRed * vRed;
  }
  float acIr  = sqrtf(sqPre[WINDOW_SAMPLES] / WINDOW_SAMPLES);
  float acRed = sqrtf(eRed / WINDOW_SAMPLES);

  if (acIr < AC_IR_MIN) {
#if DEBUG_HR
    Serial.print(F("[HR] sinyal AC terlalu lemah, acIr="));
    Serial.println(acIr, 1);
#endif
    return false;
  }

  updateSpO2(acIr, acRed);

  for (uint16_t lag = LAG_MIN - 1; lag <= LAG_MAX + 1; lag++) {
    float sum = 0;
    for (uint16_t i = lag; i < WINDOW_SAMPLES; i++) sum += linBuf[i] * linBuf[i - lag];
    float e1 = sqPre[WINDOW_SAMPLES] - sqPre[lag];
    float e2 = sqPre[WINDOW_SAMPLES - lag];
    float den = sqrtf(e1 * e2);
    acorr[lag] = (den > 0) ? (sum / den) : 0;
  }

  float rBest = -1;
  for (uint16_t lag = LAG_MIN; lag <= LAG_MAX; lag++) {
    if (acorr[lag] >= acorr[lag - 1] && acorr[lag] > acorr[lag + 1] && acorr[lag] > rBest) {
      rBest = acorr[lag];
    }
  }
  if (rBest < HR_MIN_QUALITY) {
#if DEBUG_HR
    Serial.print(F("[HR] kualitas rendah, r="));
    Serial.println(rBest, 2);
#endif
    return false;
  }

  uint16_t lagBest = 0;
  for (uint16_t lag = LAG_MIN; lag <= LAG_MAX; lag++) {
    if (acorr[lag] >= acorr[lag - 1] && acorr[lag] > acorr[lag + 1] &&
        acorr[lag] >= PEAK_PICK_RATIO * rBest) {
      lagBest = lag;
      break;
    }
  }
  if (lagBest == 0) return false;

  if (lagBest * 2 <= LAG_MAX && acorr[lagBest * 2] > acorr[lagBest] * 1.05f) {
    lagBest *= 2;
  }

  float y1 = acorr[lagBest - 1], y2 = acorr[lagBest], y3 = acorr[lagBest + 1];
  float denom = y1 - 2.0f * y2 + y3;
  float delta = (denom < 0) ? 0.5f * (y1 - y3) / denom : 0;
  if (delta > 1.0f) delta = 1.0f;
  if (delta < -1.0f) delta = -1.0f;
  float lagF = (float)lagBest + delta;

  float bpm = 60.0f * 1000.0f / (lagF * (float)SAMPLE_PERIOD_MS);
  if (bpm < 50.0f || bpm > 140.0f) return false;

  bpmOut = bpm;
  qualityOut = acorr[lagBest];

#if DEBUG_HR
  Serial.print(F("[HR] bpm="));
  Serial.print(bpm, 1);
  Serial.print(F(" q="));
  Serial.print(qualityOut, 2);
  Serial.print(F(" lag="));
  Serial.print(lagBest);
  Serial.print(F(" acIr="));
  Serial.print(acIr, 0);
  Serial.print(F(" acRed="));
  Serial.println(acRed, 0);
#endif

  return true;
}

void acceptHr(float bpm, float quality) {
  if (hrCount == 1 && fabsf(bpm - hrBuf[0]) > hrBuf[0] * HR_JUMP_RATIO) {
    hrCount = 0;
    hrIdx = 0;
    bpmTarget = 0;
  } else if (hrCount >= 2) {
    float med = medianOf(hrBuf, hrCount);
    if (fabsf(bpm - med) > med * HR_JUMP_RATIO) {
      if (++hrReject < 3) return;
      hrCount = 0;
      hrIdx = 0;
    }
  }
  hrReject = 0;
  hrBuf[hrIdx] = bpm;
  hrIdx = (hrIdx + 1) % HR_BUF;
  if (hrCount < HR_BUF) hrCount++;
  lastValidHrSample = sampleCounter;

  if (hrCount >= MIN_HR_EST || (hrCount == 1 && quality >= HR_INSTANT_QUALITY)) {
    bpmTarget = medianOf(hrBuf, hrCount);
  }
}

void updateShownValues() {
  if (inDropout) return;

  float bpm = 0, q = 0;
  if (analyzeWindow(bpm, q)) {
    lastQuality = q;
    acceptHr(bpm, q);
  }

  if ((sampleCounter - lastValidHrSample) * SAMPLE_PERIOD_MS > HR_TIMEOUT_MS) {
    hrCount = 0;
    hrIdx = 0;
    hrReject = 0;
    bpmTarget = 0;
    shownBpm = 0;
    lastValidHrSample = sampleCounter;
  }

  if ((sampleCounter - lastValidSpo2Sample) * SAMPLE_PERIOD_MS > SPO2_TIMEOUT_MS) {
    spo2Target = 0;
    shownSpo2 = 0;
    spo2Count = 0;
    spo2Idx = 0;
    lastValidSpo2Sample = sampleCounter;
  }

  if (bpmTarget > 0) {
    if (shownBpm == 0) {
      shownBpm = bpmTarget;
    } else {
      float diff = bpmTarget - shownBpm;
      float limit = (fabsf(diff) > 10.0f) ? MAX_BPM_STEP * 2.0f : MAX_BPM_STEP;
      shownBpm += constrain(diff, -limit, limit);
    }
  }
  if (spo2Target > 0) {
    if (shownSpo2 == 0) shownSpo2 = spo2Target;
    else shownSpo2 += constrain(spo2Target - shownSpo2, -MAX_SPO2_STEP, MAX_SPO2_STEP);
  }
}

// ===================== PROSES SAMPEL =====================
void processSample(long redValue, long irValue) {
  if (irValue < FINGER_THRESHOLD) {
    inDropout = true;
    return;
  }
  if (inDropout) {
    inDropout = false;
    restartWindow();
    outBandCount = 0;
  }

  bool settled = (sampleCounter - settleStartSample) >= SETTLE_SAMPLES;
  if (!settled) {
    runAutoAGC(redValue, irValue);
    return;
  }

  if (signalOutOfBand(redValue, irValue)) {
    if (++outBandCount >= OUT_BAND_SAMPLES) {
      outBandCount = 0;
      agcSampleCount = 0;
      settleStartSample = sampleCounter;
      restartWindow();
      return;
    }
  } else {
    outBandCount = 0;
  }

  pushSample(redValue, irValue);
}

// ===================== TAMPILAN =====================
void tampilkanStandby() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.drawRect(0, 0, 128, 16, SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(16, 4);
  display.print(F("OXYBEAT "));
  display.println(WiFi.status() == WL_CONNECTED ? F("[WiFi]") : F("[OFF]"));

  display.setCursor(16, 30);
  display.println(F("Tempelkan Jari..."));
  display.setCursor(12, 46);
  display.println(F("(Jangan ditekan keras)"));
  display.display();
}

void tampilkanError() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(10, 20);
  display.println(F("Sensor terputus!"));
  display.setCursor(10, 36);
  display.println(F("Cek kabel & coba lagi"));
  display.display();
}

void tampilkanHasil(int bpm, int spo2, bool pulse, int progress, bool justUploaded) {
  display.clearDisplay();

  // Header
  display.fillRect(0, 0, 128, 14, SSD1306_WHITE);
  display.setTextColor(SSD1306_BLACK);
  display.setTextSize(1);
  display.setCursor(6, 3);
  display.print(F("OXYBEAT"));
  if (justUploaded) {
    display.setCursor(60, 3);
    display.print(F("[SENT]"));
  }
  display.setCursor(114, 3);
  display.print(pulse ? F("<3") : F("  "));

  display.setTextColor(SSD1306_WHITE);

  // Kolom kiri: BPM
  display.setTextSize(1);
  display.setCursor(4, 20);
  display.print(F("HEART RATE"));
  display.setTextSize(2);
  display.setCursor(4, 32);
  if (bpm > 0) display.print(bpm);
  else display.print(F("--"));
  display.setTextSize(1);
  display.setCursor(4, 52);
  display.print(F("BPM"));

  // Garis pemisah
  display.drawLine(64, 16, 64, 63, SSD1306_WHITE);

  // Kolom kanan: SpO2
  display.setTextSize(1);
  display.setCursor(72, 20);
  display.print(F("SPO2"));
  display.setTextSize(2);
  display.setCursor(72, 32);
  if (spo2 > 0) {
    display.print(spo2);
    display.print(F("%"));
  } else {
    display.print(F("--%"));
  }

  // Status
  display.setTextSize(1);
  display.setCursor(72, 52);
  if (bpm == 0) {
    if (progress < 100) {
      display.print(progress);
      display.print(F("%..."));
    } else {
      display.print(F("Hitung..."));
    }
  } else if (bpm < 60) {
    display.print(F("Rendah"));
  } else if (bpm > 100) {
    display.print(F("Tinggi"));
  } else {
    display.print(F("Normal"));
  }

  display.display();
}

// ===================== SETUP =====================
void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);

  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS)) {
    Serial.println(F("[ERROR] OLED SSD1306 gagal diinisialisasi! Restart..."));
    delay(5000);
    ESP.restart();
  }
  Wire.setClock(I2C_CLOCK_HZ);

  connectWiFi();

  if (initSensor()) {
    Serial.println(F("[OK] OXYBEAT siap digunakan."));
  } else {
    Serial.println(F("[ERROR] MAX30102 tidak ditemukan! Mencoba lagi..."));
  }

  resetSensorData();
  lastSampleMs = millis();
  standbySinceMs = millis();
}

// ===================== LOOP =====================
void loop() {
  particleSensor.check();

  while (particleSensor.available()) {
    long irValue = particleSensor.getFIFOIR();
    long redValue = particleSensor.getFIFORed();
    particleSensor.nextSample();
    sampleCounter++;
    lastIr = irValue;
    lastRed = redValue;
    lastSampleMs = millis();

    if (!updateFingerState(irValue)) continue;
    processSample(redValue, irValue);
  }

  unsigned long nowMs = millis();

  if (nowMs - lastSampleMs > SENSOR_TIMEOUT_MS) {
    if (nowMs - lastRetryMs >= SENSOR_TIMEOUT_MS) {
      lastRetryMs = nowMs;
      Serial.println(F("[WARN] Tidak ada data sensor, mencoba init ulang..."));
      tampilkanError();
      if (initSensor()) {
        fingerPresent = false;
        resetSensorData();
        lastSampleMs = millis();
        standbySinceMs = millis();
        Serial.println(F("[OK] Sensor kembali normal."));
      }
    }
    delay(10);
    return;
  }

  if (fingerPresent && nowMs - lastValueUpdate >= VALUE_UPDATE_MS) {
    lastValueUpdate = nowMs;
    updateShownValues();
  }

  // Kirim otomatis ke ThingSpeak saat BPM & SpO2 sudah valid (tiap 16 detik)
  int bpmInt  = (int)(shownBpm + 0.5f);
  int spo2Int = (int)(shownSpo2 + 0.5f);
  if (fingerPresent && !inDropout && bpmInt > 0 && spo2Int > 0) {
    if (!hasSentInSession || (nowMs - lastThingSpeakMs >= TS_INTERVAL_MS)) {
      hasSentInSession = true;
      lastThingSpeakMs = nowMs;
      sendToThingSpeak(bpmInt, spo2Int);
    }
  }

  if (!fingerPresent && nowMs - lastTempMs >= TEMP_INTERVAL_MS) {
    lastTempMs = nowMs;
    float t = particleSensor.readTemperature();
    Serial.print(F("[TEMP] Suhu sensor: "));
    Serial.print(t, 1);
    Serial.println(F(" C"));
    if (t > TEMP_WARN_C) Serial.println(F("[WARN] Suhu sensor tinggi, cek power/wiring!"));
  }

  bool shouldDim = !fingerPresent && (nowMs - standbySinceMs > STANDBY_DIM_MS);
  if (shouldDim != oledDimmed) {
    oledDimmed = shouldDim;
    display.dim(oledDimmed);
  }

  if (nowMs - lastDisplayUpdate >= DISPLAY_MS) {
    lastDisplayUpdate = nowMs;

    if (!fingerPresent) {
      tampilkanStandby();
      Serial.print(F("[STANDBY] IR="));
      Serial.print(lastIr);
      Serial.print(F(" | RED="));
      Serial.println(lastRed);
    } else {
      uint32_t sinceSettle = sampleCounter - settleStartSample;
      uint32_t done = (sinceSettle < SETTLE_SAMPLES ? sinceSettle : SETTLE_SAMPLES) + filtWarm + winCount;
      const uint32_t total = (uint32_t)SETTLE_SAMPLES + FILTER_WARMUP_SAMPLES + WINDOW_SAMPLES;
      int progress = (done >= total) ? 100 : (int)(done * 100UL / total);
      bool justUploaded = (lastUploadBadgeMs > 0) && (nowMs - lastUploadBadgeMs < 2500);

      tampilkanHasil(bpmInt, spo2Int, beatIndicator, progress, justUploaded);

      Serial.print(F("IR="));
      Serial.print(lastIr);
      Serial.print(F(" | RED="));
      Serial.print(lastRed);
      Serial.print(F(" (LED:"));
      Serial.print(irLedAmp, HEX);
      Serial.print(F("/"));
      Serial.print(redLedAmp, HEX);
      Serial.print(F(") | Win="));
      Serial.print(progress);
      Serial.print(F("% | Q="));
      Serial.print((int)(lastQuality * 100));
      Serial.print(F(" | BPM="));
      Serial.print(bpmInt);
      Serial.print(F(" | SpO2="));
      Serial.println(spo2Int);
    }
  }

  delay(2);
}
