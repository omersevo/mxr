// REV-FIX NOTES:
// - RTC/NTP reliability fix
// - Customer UI English-only
// - Admin access fix
// - Display layout cleanup
// - Flicker-free screen updates
// ===========================
//   OMORA LUSSO - ANAKOD (STABIL)
//   LFX (LovyanGFX) SÜRÜMÜ
//   GPIO TOGGLE + RMT STEP GENERATOR (AKIŞKAN + SORUNSUZ)
//   FIXED: AS5600 RAW reg + Jog pulse + ADC pin default + clean includes
// ===========================

#include <Arduino.h>
#include <TMCStepper.h>
#include <LovyanGFX.hpp>
#include <Wire.h>
#include <RTClib.h>

#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <time.h>

#include <DHT.h>
#include <Adafruit_TLC5947.h>
#include <ArduinoJson.h>
#include <math.h>

// ✅ GPIO register erişimi (digitalWrite yerine ultra hızlı toggle için)
#include "soc/gpio_struct.h"
#include "soc/gpio_reg.h"

// ✅ RMT (IDF4/IDF5 uyumlu - ÇAKIŞMA FIX)
#if defined(ESP_IDF_VERSION_MAJOR) && (ESP_IDF_VERSION_MAJOR >= 5)
  #include "driver/rmt_tx.h"
  #include "driver/rmt_types.h"
  #include "driver/rmt_encoder.h"
#else
  #include "driver/rmt.h"   // IDF4 legacy
#endif

// ================== TMC2209 PINLERI ==================
#define STEP_PIN   12
#define DIR_PIN    13
#define EN_PIN     42

// ✅ TMC2209 UART PIN
#define TMC_RX_PIN  17
#define TMC_TX_PIN  18

// ================== GC9A01 TFT PINLERI ==================
#define TFT_RST    41
#define TFT_CS     40
#define TFT_DC     39
#define TFT_SCK    36
#define TFT_MOSI   35

// ================== DOKUNMA SENSÖRÜ ==================
#define TOUCH_PIN  14

// ================== TİTREŞİM MOTORU ==================
#define VIB_PIN    5

// ================== DHT22 ==================
#define DHT_PIN   4
#define DHT_TYPE  DHT22
DHT dht(DHT_PIN, DHT_TYPE);

float g_tempC = NAN;
float g_humPct = NAN;
unsigned long lastDhtReadMs = 0;
const unsigned long DHT_READ_INTERVAL_MS = 2000;

// ================== RPM LIMITLER ==================
#define RPM_MIN 1.0f
#define RPM_MAX 120.0f

// ================== RENK (RGB565) ==================
#define COLOR_BLACK 0x0000
#define COLOR_WHITE 0xFFFF
#define COLOR_BLUE  0x1D9F
#define COLOR_GREEN 0x07E0
#define COLOR_RED   0xF800

// ================== TMC2209 UART ==================
#define SERIAL_PORT    Serial2
#define R_SENSE        0.11f
#define DRIVER_ADDRESS 0b00
TMC2209Stepper driver(&SERIAL_PORT, R_SENSE, DRIVER_ADDRESS);

// ================== LFX / LovyanGFX (GC9A01) ==================
class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_GC9A01 _panel;
  lgfx::Bus_SPI _bus;

public:
  LGFX() {
    { // SPI Bus
      auto cfg = _bus.config();
      cfg.spi_host   = SPI2_HOST;
      cfg.spi_mode   = 0;
      cfg.freq_write = 40000000;
      cfg.freq_read  = 16000000;

      // ✅ DC pini kullanıyoruz, 3wire olmasın
      cfg.spi_3wire  = false;

      cfg.use_lock   = true;

      cfg.pin_sclk = TFT_SCK;
      cfg.pin_mosi = TFT_MOSI;
      cfg.pin_miso = -1;
      cfg.pin_dc   = TFT_DC;
      _bus.config(cfg);
      _panel.setBus(&_bus);
    }
    { // Panel
      auto cfg = _panel.config();
      cfg.pin_cs   = TFT_CS;
      cfg.pin_rst  = TFT_RST;
      cfg.pin_busy = -1;
      cfg.panel_width  = 240;
      cfg.panel_height = 240;
      cfg.offset_x = 0;
      cfg.offset_y = 0;
      cfg.invert = true;
      cfg.rgb_order = false;
      cfg.dlen_16bit = false;
      _panel.config(cfg);
    }
    setPanel(&_panel);
  }
};
LGFX gfx;

// ================== RTC + I2C ==================
#define SDA_PIN 8
#define SCL_PIN 9
RTC_DS3231 rtc;
bool rtc_ok = false;
static uint32_t lastRtcOkMs = 0;

// ================== AS5600 ==================
#define AS5600_ADDR 0x36
uint16_t g_as5600Raw = 0;
float    g_as5600Deg = 0.0f;
float    g_homeDeg   = 0.0f;
float    g_relDeg    = 0.0f;
bool     g_homeValid = false;

bool     g_dirLowIncreasesAngle = true;
bool     g_dirPolarityCalibrated = false;

// ================== TLC5947 (2 ADET) ==================
#define TLC_DATA_PIN    6
#define TLC_CLK_PIN     7
#define TLC_LATCH_PIN   10
#define TLC_OE_PIN      11   // aktif-LOW
#define TLC_NUM_DRIVERS 2
Adafruit_TLC5947 tlc(TLC_NUM_DRIVERS, TLC_CLK_PIN, TLC_DATA_PIN, TLC_LATCH_PIN);

static inline void tlcLedOn(uint16_t ch)  { tlc.setPWM(ch, 4095); }
static inline void tlcLedOff(uint16_t ch) { tlc.setPWM(ch, 0); }
uint16_t g_tlcState[TLC_NUM_DRIVERS * 24] = {};

// ================== WiFi / Web ==================
const char* AP_SSID = "OmoraLusso-Clock";
const char* AP_PASS_DEFAULT = "omoralusso123";
String g_apPass = "omoralusso123";
String g_adminKey = "OMORA2026";

WebServer server(80);
Preferences prefs;

String sta_ssid = "";
String sta_pass = "";
bool   sta_enabled   = false;
bool   sta_connected = false;
unsigned long lastWifiAttempt = 0;
const unsigned long WIFI_RETRY_INTERVAL = 10000;

// WiFi non-blocking state
enum WifiConnectState : uint8_t { WIFI_IDLE = 0, WIFI_STARTING = 1, WIFI_WAITING = 2 };
WifiConnectState g_wifiState = WIFI_IDLE;
unsigned long g_wifiAttemptStartMs = 0;
const unsigned long WIFI_CONNECT_TIMEOUT_MS = 5000;

// ================== NTP (Türkiye UTC+3) ==================
const char* ntpServer          = "pool.ntp.org";
const long  gmtOffset_sec      = 3 * 3600;
const int   daylightOffset_sec = 0;

unsigned long lastRTCSync      = 0;
const unsigned long RTC_SYNC_INTERVAL = 6UL * 60UL * 60UL * 1000UL;

// ================== Touch ==================
bool lastTouchState = HIGH;
unsigned long lastTouchChangeMs = 0;
const unsigned long TOUCH_DEBOUNCE_MS = 200;

// ================== Jog/Home ==================
volatile int  g_jogDir = 0;
unsigned long g_lastJogMs = 0;
volatile uint16_t g_jogIntervalMs = 2;
bool g_inJogMode = false;

// ✅ Jog/Home pulse süreleri (akışkan + aynı hissiyat)
volatile uint16_t g_homeStepDelayUs = 500;

// go home state machine
struct GoHomeState {
  bool active = false;
  bool resultOk = false;
  uint32_t steps = 0;
  uint32_t maxSteps = 15000;
  float lastDiff = 0.0f;
  unsigned long lastStepUs = 0;
};
GoHomeState g_goHome;

// ================== Ekran Durum ==================
String g_timeStr = "--:--";
String g_dateStr = "-- --- ----";
String g_dayStr  = "---";
String g_modeStr = "OFF";
float  g_liveRPM = 0.0f;

// ================== LED refresh kontrol ==================
int g_lastLedMinute = -1;
int g_lastLedHour   = -1;
int g_lastLedDay    = -1;
void forceLedRefresh() { g_lastLedMinute = -1; g_lastLedHour = -1; g_lastLedDay = -1; }

// ================== DRIVER / UI ==================
bool   g_dirForward   = true;
float  g_lastRPM      = 28.0f;

uint16_t g_current_mA = 350;     // webden değişecek
bool     g_spreadMode = false;   // false=Stealth, true=Spread

// ================== USER MODES ==================
enum UserMode : uint8_t { MODE_SLOW = 0, MODE_MED = 1, MODE_FAST = 2 };
float g_modeRpmSlow = 18.0f;
float g_modeRpmMed  = 23.0f;
float g_modeRpmFast = 35.0f;
UserMode g_selectedMode = MODE_MED;
unsigned long g_bootMs = 0;
bool g_modeAppliedAfterBoot = false;

// ================== SCHEDULE ==================
bool g_schedEnabled = false;
uint8_t g_schedStartH = 9;
uint8_t g_schedStartM = 0;
uint8_t g_schedEndH = 23;
uint8_t g_schedEndM = 0;

// ================== STEP GENERATOR: TIMER(GPIO TOGGLE) + RMT ==================
enum StepGenMode : uint8_t { STEPGEN_TIMER = 0, STEPGEN_RMT = 1 };
volatile StepGenMode g_stepGenMode = STEPGEN_TIMER;

// Ortak durumlar
volatile bool     g_motorEnabled   = false;
volatile bool     g_continuousRun  = false;

// ticks = half-period (us) (ISR/RMT aynı mantık)
volatile uint32_t g_stepAlarmTicks = 0;

// ✅ STEP_MASK
static uint32_t STEP_MASK = 0;

// TIMER backend
hw_timer_t* stepTimer = nullptr;

// RMT backend
bool g_rmtReady = false;
#if defined(ESP_IDF_VERSION_MAJOR) && (ESP_IDF_VERSION_MAJOR >= 5)
  rmt_channel_handle_t g_rmtTxChan = NULL;
  rmt_encoder_handle_t g_rmtEncoder = NULL;
#else
  const rmt_channel_t  RMT_CH = RMT_CHANNEL_0;
#endif

// ================== Cycle Timer (Minutes) ==================
// NEW
uint16_t g_cycleWorkMin = 55;
uint16_t g_cycleRestMin = 5;
bool     g_cycleRunning = false;
enum CycleState : uint8_t { WORKING = 0, RESTING = 1 };
CycleState g_cycleState = WORKING;
uint32_t g_cycleNextSwitchMs = 0;
enum ManualOverride : uint8_t { OVERRIDE_NONE = 0, FORCE_CONTINUOUS = 1, FORCE_STOP = 2 };
ManualOverride g_manualOverride = OVERRIDE_NONE;

// ================== VIB state ==================
bool g_vibPulseActive = false;
unsigned long g_vibPulseEndMs = 0;
uint16_t g_vibDurationMs = 100;
uint16_t g_fadeMs = 224;

// ================== PROTOTİPLER ==================
// Ekran
void drawStaticLayout();
void drawStatusScreen();
void drawWifiIcon(bool connected);

// Ay fazı
uint8_t computeMoonIndexReal8(const DateTime &now);
const char* moonName8(uint8_t idx);

// WiFi/Web
void wifiInit();
void wifiTryConnect();
void wifiService();
void loadWifiConfig();
void saveWifiConfig(const String& ssid, const String& pass);
void loadSecurityPrefs();
void saveSecurityDefaultsIfMissing();
void setupWebServer();

void handleRoot();
void handleSaveWifi();
void handleSetTime();
void handleSyncNtp();
void handleStatusJson();
void handleMotorPage();
void handleAdminPage();
void handleSetUserMode();
void handleGetUserMode();
void handleAdminSetModeRpm();
void handleSaveSchedule();
void handleScheduleStatus();
void handleLedAllOff();
void handleLedAllOn();
void handleLedTest();
void handleSaveCycle();
void handleCycleStatus();
void handleOverride();
void handleSetVibDuration();
void handleSetFadeMs();

// Motor endpoints
void handleSetEnableAjax();
void handleToggleDirAjax();
void handleSetRpmAjax();
void handleSetJogSpeedAjax();
void handleSetHomeSpeedAjax();
void handleJogStart();
void handleJogStop();
void handleSetHome();
void handlePosJson();
void handleGoHome();
void handleContOn();
void handleContOff();
void handleContToggle();
void handleSetCurrentAjax();
void handleSetModeAjax();
void handleSetStepGenAjax();

void syncRTCFromNTP();
bool rtcEnsureReady();

// Encoder/Home
uint16_t readAS5600Raw();
float rawToDeg(uint16_t raw);
void updateEncoder();
void loadHomeFromPrefs();
void saveHomeToPrefs();

// Helpers
float wrap180(float d);
void enterJogMode();
void exitJogMode();
void stepOnce(bool dirLow);
void ensureDirPolarityCalibrated();
void calibrateDirPolarity();
void goHomeStart();
bool goHomeService();

void startContinuous();
void stopContinuous();

void vibrateService();

// Cycle / Vib
void vibrateOnce(uint16_t ms);
void loadVibPrefs();
void saveVibPrefs();
void loadCyclePrefs();
void saveCyclePrefs();
void cycleService();
void loadFadePrefs();
void saveFadePrefs();

// TLC
void tlcInit();
void tlcAllOff();
void tlcUpdateFromRTC_NoFlicker();

// Driver apply
void applyDriverSettings();

// ================== STEP GEN API (ortak) ==================
void IRAM_ATTR onStepTimer();
void applyMotorRPM(float desiredRPM);
void stepgenInit();
void stepgenStart();
void stepgenStop();
void stepgenApplyTicks(uint32_t ticks);

// RMT modülü
bool rmtStepBegin();
void rmtStepSetTicks(uint32_t ticks);
void rmtStepStart();
void rmtStepStop();
void rmtService();

// Mode setter (RMT/TIMER switch)
static void setStepGenMode(StepGenMode m);

// HTML escape
static String htmlEscape(const String& s);

// Mode/Schedule
void loadModePrefs();
void saveModePrefs();
float modeToRpm(UserMode mode);
const char* modeToLabel(UserMode mode);
UserMode parseMode(const String& modeStr);
bool isScheduleWindowActive();
void loadSchedulePrefs();
void saveSchedulePrefs();
void applySelectedMode(bool forceApply);

// Timer uyumluluk yardımcıları
static inline void timerSetupFrequency1MHz();
static inline void timerSetAlarmUs(uint32_t us, bool autoReload);
static inline void timerStartSafe();
static inline void timerStopSafe();

// ================== HTML ESCAPE (GERÇEK) ==================
static String htmlEscape(const String& s){
  String o; o.reserve(s.length() + 16);
  for (size_t i = 0; i < s.length(); i++) {
    const char c = s[i];
    switch (c) {
      case '&': o += F("&amp;");  break;
      case '<': o += F("&lt;");   break;
      case '>': o += F("&gt;");   break;
      case '"': o += F("&quot;"); break;
      case '\'': o += F("&#39;"); break;
      default:  o += c;           break;
    }
  }
  return o;
}

// ================== TIMER UYUMLULUK (Arduino-ESP32 v2/v3) ==================
// v3 (IDF5): timerBegin(uint32_t frequency) + timerAttachInterrupt(timer, fn)
// v2 (IDF4): timerBegin(num, divider, countUp) + timerAttachInterrupt(timer, fn, edge)
static inline void timerSetupFrequency1MHz() {
#if defined(ESP_IDF_VERSION_MAJOR) && (ESP_IDF_VERSION_MAJOR >= 5)
  stepTimer = timerBegin(1000000); // 1MHz
#else
  stepTimer = timerBegin(0, 80, true); // 80MHz/80 = 1MHz
#endif
}

static inline void timerSetAlarmUs(uint32_t us, bool autoReload) {
#if defined(ESP_IDF_VERSION_MAJOR) && (ESP_IDF_VERSION_MAJOR >= 5)
  timerAlarm(stepTimer, us, autoReload, 0);
#else
  timerAlarmWrite(stepTimer, us, autoReload);
  timerAlarmEnable(stepTimer);
#endif
}

static inline void timerStartSafe() {
  if (!stepTimer) return;
  timerStart(stepTimer);
}
static inline void timerStopSafe() {
  if (!stepTimer) return;
  timerStop(stepTimer);
}

// ================== TIMER ISR (GPIO TOGGLE) ==================
// STEP_MASK setup() içinde set edilecek. ISR sadece register yazar.
void IRAM_ATTR onStepTimer() {
  if (!g_motorEnabled)  return;
  if (!g_continuousRun) return;
  if (g_stepAlarmTicks == 0) return;

  static bool s = false;
  s = !s;

  if (s) GPIO.out_w1ts = STEP_MASK; // SET
  else   GPIO.out_w1tc = STEP_MASK; // CLEAR
}

// ================== RPM -> TICKS ==================
// ticks = half-period(us). Formül: ticks = 9375 / RPM  (senin sistemle uyumlu)
void applyMotorRPM(float desiredRPM) {
  if (desiredRPM <= 0.0f) {
    g_lastRPM = 0;
    g_stepAlarmTicks = 0;
    stepgenApplyTicks(0);
    return;
  }

  if (desiredRPM < RPM_MIN) desiredRPM = RPM_MIN;
  if (desiredRPM > RPM_MAX) desiredRPM = RPM_MAX;

  uint32_t ticks = (uint32_t)(9375.0f / desiredRPM);
  if (ticks < 10)    ticks = 10;
  if (ticks > 50000) ticks = 50000;

  g_lastRPM = desiredRPM;
  g_stepAlarmTicks = ticks;

  stepgenApplyTicks(ticks);
}

// ================== STEPGEN (Ortak API) ==================
void stepgenInit() {
  // STEP_MASK burada garanti (setup’ta da tekrar atıyoruz, double-safe)
  STEP_MASK = (1UL << STEP_PIN);

  // TIMER init
  timerSetupFrequency1MHz();
  if (stepTimer) {
#if defined(ESP_IDF_VERSION_MAJOR) && (ESP_IDF_VERSION_MAJOR >= 5)
    timerAttachInterrupt(stepTimer, &onStepTimer);
#else
    timerAttachInterrupt(stepTimer, &onStepTimer, true);
#endif
    timerStopSafe();
    timerSetAlarmUs(1000, true); // dummy
    timerStopSafe();
  }

  // RMT opsiyonel
  g_rmtReady = rmtStepBegin();
  if (!g_rmtReady) g_stepGenMode = STEPGEN_TIMER;
}

void stepgenApplyTicks(uint32_t ticks) {
  if (ticks == 0) {
    stepgenStop();
    GPIO.out_w1tc = STEP_MASK;
    return;
  }

  if (g_stepGenMode == STEPGEN_RMT && g_rmtReady) {
    rmtStepSetTicks(ticks);
    if (g_continuousRun) rmtStepStart();
  } else {
    if (stepTimer) {
      timerStopSafe();
      timerSetAlarmUs(ticks, true);
      if (g_continuousRun) timerStartSafe();
    }
  }
}

void stepgenStart() {
  if (g_stepAlarmTicks == 0) return;

  if (g_stepGenMode == STEPGEN_RMT && g_rmtReady) {
    rmtStepSetTicks(g_stepAlarmTicks);
    rmtStepStart();
  } else {
    if (stepTimer) {
      timerStopSafe();
      timerSetAlarmUs(g_stepAlarmTicks, true);
      timerStartSafe();
    }
  }
}

void stepgenStop() {
  if (g_stepGenMode == STEPGEN_RMT && g_rmtReady) {
    rmtStepStop();
  } else {
    if (stepTimer) timerStopSafe();
  }
  GPIO.out_w1tc = STEP_MASK;
}

// ================== AS5600 ==================
// ✅ FIX: RAW ANGLE register doğru adres: 0x0C (MSB), 0x0D (LSB)
uint16_t readAS5600Raw() {
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(0x0C); // RAW ANGLE (MSB)  ✅ DOĞRU
  if (Wire.endTransmission(false) != 0) return g_as5600Raw;

  Wire.requestFrom(AS5600_ADDR, (uint8_t)2);
  if (Wire.available() < 2) return g_as5600Raw;

  uint8_t high = Wire.read();
  uint8_t low  = Wire.read();

  uint16_t raw = ((uint16_t)high << 8) | low;
  raw &= 0x0FFF;
  return raw;
}

float rawToDeg(uint16_t raw) {
  return (raw * 360.0f) / 4096.0f;
}

float wrap180(float d) {
  while (d > 180.0f) d -= 360.0f;
  while (d < -180.0f) d += 360.0f;
  return d;
}

void updateEncoder() {
  g_as5600Raw = readAS5600Raw();
  g_as5600Deg = rawToDeg(g_as5600Raw);

  if (g_homeValid) {
    g_relDeg = wrap180(g_as5600Deg - g_homeDeg);
  } else {
    g_relDeg = g_as5600Deg;
  }
}

void loadHomeFromPrefs() {
  prefs.begin("home", true);
  g_homeDeg   = prefs.getFloat("deg", 0.0f);
  g_homeValid = prefs.getBool("valid", false);
  prefs.end();
}

void saveHomeToPrefs() {
  prefs.begin("home", false);
  prefs.putFloat("deg", g_homeDeg);
  prefs.putBool("valid", true);
  prefs.end();
}

// ================== Jog/Home yardımcıları ==================
void enterJogMode() {
  if (!g_inJogMode) {
    stopContinuous();
    stepgenStop();
    g_inJogMode = true;
  }
}

void exitJogMode() {
  if (g_inJogMode) g_inJogMode = false;
}

// ✅ Jog/Home sırasında tek step — aynı delay parametresiyle akışkan
void stepOnce(bool dirLow) {
  digitalWrite(DIR_PIN, dirLow ? LOW : HIGH);

  GPIO.out_w1ts = STEP_MASK;
  delayMicroseconds(g_homeStepDelayUs);
  GPIO.out_w1tc = STEP_MASK;
  delayMicroseconds(g_homeStepDelayUs);
}

// Yön polaritesi kalibrasyonu (AS5600 ile)
void calibrateDirPolarity() {
  updateEncoder();
  float start = g_as5600Deg;

  enterJogMode();
  for (int i = 0; i < 40; i++) {
    digitalWrite(DIR_PIN, LOW);
    GPIO.out_w1ts = STEP_MASK; delayMicroseconds(400);
    GPIO.out_w1tc = STEP_MASK; delayMicroseconds(400);
  }
  delayMicroseconds(5000);
  updateEncoder();

  float diff = wrap180(g_as5600Deg - start);
  g_dirLowIncreasesAngle = (diff > 0);
}

void ensureDirPolarityCalibrated() {
  if (g_dirPolarityCalibrated) return;
  if (!g_motorEnabled) return;
  calibrateDirPolarity();
  g_dirPolarityCalibrated = true;
}

void goHomeStart() {
  if (!g_homeValid || !g_motorEnabled) return;

  ensureDirPolarityCalibrated();
  enterJogMode();
  g_jogDir = 0;

  updateEncoder();
  g_goHome.active = true;
  g_goHome.resultOk = false;
  g_goHome.steps = 0;
  g_goHome.maxSteps = 15000;
  g_goHome.lastDiff = wrap180(g_as5600Deg - g_homeDeg);
  g_goHome.lastStepUs = micros();
}

bool goHomeService() {
  if (!g_goHome.active) return false;
  if (!g_homeValid || !g_motorEnabled) {
    g_goHome.active = false;
    g_goHome.resultOk = false;
    return true;
  }

  const float tol = 1.5f;
  if (fabs(g_goHome.lastDiff) <= tol) {
    g_goHome.active = false;
    g_goHome.resultOk = true;
    return true;
  }

  if (g_goHome.steps >= g_goHome.maxSteps) {
    g_goHome.active = false;
    g_goHome.resultOk = false;
    return true;
  }

  unsigned long nowUs = micros();
  unsigned long minInterval = (unsigned long)(g_homeStepDelayUs * 4UL);
  if ((nowUs - g_goHome.lastStepUs) < minInterval) return false;

  bool needIncrease = (g_goHome.lastDiff < 0);
  bool dirLow = needIncrease ? g_dirLowIncreasesAngle : !g_dirLowIncreasesAngle;

  stepOnce(dirLow);
  g_goHome.steps++;
  g_goHome.lastStepUs = nowUs;

  if ((g_goHome.steps % 5) == 0) {
    updateEncoder();
    g_goHome.lastDiff = wrap180(g_as5600Deg - g_homeDeg);
  }

  return false;
}

// ================== Sürekli dön (timer/rmt backend fark etmez) ==================
void startContinuous() {
  if (!g_motorEnabled) return;

  if (g_stepAlarmTicks == 0) applyMotorRPM(g_lastRPM);

  exitJogMode();
  g_jogDir = 0;

  digitalWrite(EN_PIN, LOW);
  g_continuousRun = true;

  stepgenStart();
}

void stopContinuous() {
  g_continuousRun = false;
  stepgenStop();
  GPIO.out_w1tc = STEP_MASK;
}

// ================== Human Since Prefs ==================
// NEW
void loadCyclePrefs() {
  prefs.begin("cycle", true);
  g_cycleWorkMin = (uint16_t)prefs.getInt("workMin", 55);
  g_cycleRestMin = (uint16_t)prefs.getInt("restMin", 5);
  prefs.end();
  if (g_cycleWorkMin < 1) g_cycleWorkMin = 1;
  if (g_cycleRestMin < 1) g_cycleRestMin = 1;
}

// NEW
void saveCyclePrefs() {
  prefs.begin("cycle", false);
  prefs.putInt("workMin", (int)g_cycleWorkMin);
  prefs.putInt("restMin", (int)g_cycleRestMin);
  prefs.end();
}

void loadVibPrefs() {
  prefs.begin("vib", true);
  g_vibDurationMs = (uint16_t)prefs.getInt("dur", 100);
  prefs.end();
  if (g_vibDurationMs < 10) g_vibDurationMs = 10;
  if (g_vibDurationMs > 1000) g_vibDurationMs = 1000;
}

void saveVibPrefs() {
  prefs.begin("vib", false);
  prefs.putInt("dur", (int)g_vibDurationMs);
  prefs.end();
}

void loadFadePrefs() {
  prefs.begin("fade", true);
  g_fadeMs = (uint16_t)prefs.getInt("ms", 224);
  prefs.end();
  if (g_fadeMs > 2000) g_fadeMs = 2000;
}

void saveFadePrefs() {
  prefs.begin("fade", false);
  prefs.putInt("ms", (int)g_fadeMs);
  prefs.end();
}

// NEW
void cycleService() {
  if (g_manualOverride == FORCE_CONTINUOUS) {
    startContinuous();
    g_cycleRunning = false;
    return;
  }
  if (g_manualOverride == FORCE_STOP) {
    stopContinuous();
    g_cycleRunning = false;
    return;
  }

  bool rtcReady = rtcEnsureReady();
  bool inWindow = g_schedEnabled && rtcReady && isScheduleWindowActive();

  if (!g_motorEnabled || !g_schedEnabled || !rtcReady || !inWindow) {
    stopContinuous();
    g_cycleRunning = false;
    g_cycleState = WORKING;
    g_cycleNextSwitchMs = 0;
    return;
  }

  uint32_t nowMs = millis();
  if (!g_cycleRunning) {
    g_cycleState = WORKING;
    startContinuous();
    g_cycleNextSwitchMs = nowMs + (g_cycleWorkMin * 60UL * 1000UL);
    g_cycleRunning = true;
    return;
  }

  if (g_cycleNextSwitchMs > 0 && (int32_t)(nowMs - g_cycleNextSwitchMs) >= 0) {
    if (g_cycleState == WORKING) {
      g_cycleState = RESTING;
      stopContinuous();
      g_cycleNextSwitchMs = nowMs + (g_cycleRestMin * 60UL * 1000UL);
    } else {
      g_cycleState = WORKING;
      startContinuous();
      g_cycleNextSwitchMs = nowMs + (g_cycleWorkMin * 60UL * 1000UL);
    }
  }
}

// ================== AY FAZI (8 EVRE) ==================
static double julianDay(int y, int m, int d, int hh, int mm, int ss) {
  if (m <= 2) { y -= 1; m += 12; }
  int A = y / 100;
  int B = 2 - A + (A / 4);
  double day = d + (hh + (mm + ss / 60.0) / 60.0) / 24.0;
  double jd = (int)(365.25 * (y + 4716)) + (int)(30.6001 * (m + 1)) + day + B - 1524.5;
  return jd;
}

const char* moonName8(uint8_t idx) {
  static const char* n[8] = { "DARK","WAX1","FIRST","WAX2","FULL","WAN1","LAST","WAN2" };
  return n[idx & 7];
}

uint8_t computeMoonIndexReal8(const DateTime &now) {
  const double jd_ref  = 2451550.1;
  const double synodic = 29.53058867;

  double jd = julianDay(now.year(), now.month(), now.day(), now.hour(), now.minute(), now.second());
  double days = jd - jd_ref;

  double age = fmod(days, synodic);
  if (age < 0) age += synodic;

  double bin = synodic / 8.0;
  int idx = (int)floor(age / bin);
  if (idx < 0) idx = 0;
  if (idx > 7) idx = 7;
  return (uint8_t)idx;
}

// ================== STEPGEN MODE SETTER ==================
static void setStepGenMode(StepGenMode m) {
  if (m == STEPGEN_RMT && !g_rmtReady) {
    g_stepGenMode = STEPGEN_TIMER;
    return;
  }

  bool wasRunning = g_continuousRun;
  stepgenStop();

  g_stepGenMode = m;

  stepgenApplyTicks(g_stepAlarmTicks);

  if (wasRunning) stepgenStart();
}

// ================== RMT AYARLARI ==================
static const int   RMT_PULSES_PER_CHUNK = 512;      // uzun chunk => daha kesintisiz
static const int   RMT_CLK_HZ_TARGET    = 1000000;  // 1MHz -> 1 tick = 1us

volatile bool     g_rmtRunning     = false;
volatile uint32_t g_rmtTicksCached = 0;

#if defined(ESP_IDF_VERSION_MAJOR) && (ESP_IDF_VERSION_MAJOR >= 5)

// ================== IDF5 (Arduino-ESP32 v3.x) ==================
static rmt_symbol_word_t g_rmtSymbols[RMT_PULSES_PER_CHUNK];
static volatile bool g_rmtNeedKick = false;

static void buildRmtSymbols(uint32_t ticks) {
  if (ticks < 2) ticks = 2;
  if (ticks > 50000) ticks = 50000;

  for (int i = 0; i < RMT_PULSES_PER_CHUNK; i++) {
    g_rmtSymbols[i].level0 = 1;
    g_rmtSymbols[i].duration0 = ticks;
    g_rmtSymbols[i].level1 = 0;
    g_rmtSymbols[i].duration1 = ticks;
  }
}

static bool rmtTxWriteChunk(uint32_t ticks) {
  if (!g_rmtTxChan || !g_rmtEncoder) return false;

  buildRmtSymbols(ticks);

  rmt_transmit_config_t tx_cfg = {};
  tx_cfg.loop_count = 0;

  esp_err_t err = rmt_transmit(
    g_rmtTxChan,
    g_rmtEncoder,
    g_rmtSymbols,
    sizeof(g_rmtSymbols),
    &tx_cfg
  );
  return (err == ESP_OK);
}

// TX done callback: ISR’de transmit yapmıyoruz; sadece kick flag set ediyoruz
static bool IRAM_ATTR on_rmt_tx_done(
  rmt_channel_handle_t channel,
  const rmt_tx_done_event_data_t *edata,
  void *user_data
) {
  (void)channel; (void)edata;
  if (!g_rmtRunning) return false;

  volatile bool* flag = (volatile bool*)user_data;
  *flag = true;
  return true;
}

bool rmtStepBegin() {
  // Kanal
  rmt_tx_channel_config_t tx_chan_cfg = {};
  tx_chan_cfg.gpio_num = (gpio_num_t)STEP_PIN;
  tx_chan_cfg.clk_src = RMT_CLK_SRC_DEFAULT;
  tx_chan_cfg.resolution_hz = RMT_CLK_HZ_TARGET; // 1MHz
  tx_chan_cfg.mem_block_symbols = 256;
  tx_chan_cfg.trans_queue_depth = 4;

  if (rmt_new_tx_channel(&tx_chan_cfg, &g_rmtTxChan) != ESP_OK) {
    g_rmtTxChan = NULL;
    return false;
  }

  // Copy encoder
  rmt_copy_encoder_config_t copy_cfg = {};
  if (rmt_new_copy_encoder(&copy_cfg, &g_rmtEncoder) != ESP_OK) {
    g_rmtEncoder = NULL;
    return false;
  }

  // Callback
  g_rmtNeedKick = false;
  rmt_tx_event_callbacks_t cbs = {};
  cbs.on_trans_done = on_rmt_tx_done;
  (void)rmt_tx_register_event_callbacks(g_rmtTxChan, &cbs, (void*)&g_rmtNeedKick);

  if (rmt_enable(g_rmtTxChan) != ESP_OK) return false;

  g_rmtTicksCached = 0;
  g_rmtRunning = false;
  return true;
}

void rmtStepSetTicks(uint32_t ticks) {
  if (ticks < 2) ticks = 2;
  if (ticks > 50000) ticks = 50000;
  g_rmtTicksCached = ticks;
}

void rmtStepStart() {
  if (!g_rmtTxChan) return;
  if (g_rmtTicksCached == 0) return;

  if (!g_rmtRunning) {
    g_rmtRunning = true;
    g_rmtNeedKick = false;
    rmtTxWriteChunk(g_rmtTicksCached);
  }
}

void rmtStepStop() {
  g_rmtRunning = false;
  g_rmtNeedKick = false;

  if (g_rmtTxChan) {
    // disable/enable ile iç state temizle
    (void)rmt_disable(g_rmtTxChan);
    (void)rmt_enable(g_rmtTxChan);
  }

  GPIO.out_w1tc = STEP_MASK;
}

// loop() içinde çağrılacak
void rmtService() {
  if (g_stepGenMode == STEPGEN_RMT && g_rmtReady && g_rmtRunning && g_rmtNeedKick) {
    g_rmtNeedKick = false;
    rmtTxWriteChunk(g_rmtTicksCached);
  }
}

#else

// ================== IDF4 (Arduino-ESP32 v2.x) ==================
static rmt_item32_t g_rmtItems[RMT_PULSES_PER_CHUNK];

static void buildRmtItems(uint32_t ticks) {
  if (ticks < 2) ticks = 2;
  if (ticks > 50000) ticks = 50000;

  for (int i = 0; i < RMT_PULSES_PER_CHUNK; i++) {
    g_rmtItems[i].level0 = 1;
    g_rmtItems[i].duration0 = ticks;
    g_rmtItems[i].level1 = 0;
    g_rmtItems[i].duration1 = ticks;
  }
}

bool rmtStepBegin() {
  rmt_config_t config = RMT_DEFAULT_CONFIG_TX((gpio_num_t)STEP_PIN, RMT_CH);
  config.clk_div = 80; // 80MHz/80=1MHz
  config.mem_block_num = 4;
  config.tx_config.loop_en = false;
  config.tx_config.carrier_en = false;
  config.tx_config.idle_output_en = true;
  config.tx_config.idle_level = RMT_IDLE_LEVEL_LOW;

  if (rmt_config(&config) != ESP_OK) return false;
  if (rmt_driver_install(RMT_CH, 0, 0) != ESP_OK) return false;

  g_rmtTicksCached = 0;
  g_rmtRunning = false;
  return true;
}

void rmtStepSetTicks(uint32_t ticks) {
  if (ticks < 2) ticks = 2;
  if (ticks > 50000) ticks = 50000;
  g_rmtTicksCached = ticks;
}

static void rmtKick() {
  if (!g_rmtRunning) return;
  if (g_rmtTicksCached == 0) return;

  buildRmtItems(g_rmtTicksCached);
  rmt_write_items(RMT_CH, g_rmtItems, RMT_PULSES_PER_CHUNK, false);
}

void rmtStepStart() {
  if (g_rmtTicksCached == 0) return;
  if (!g_rmtRunning) {
    g_rmtRunning = true;
    rmtKick();
  }
}

void rmtStepStop() {
  g_rmtRunning = false;
  rmt_tx_stop(RMT_CH);
  GPIO.out_w1tc = STEP_MASK;
}

void rmtService() {
  if (g_stepGenMode == STEPGEN_RMT && g_rmtReady && g_rmtRunning) {
    if (rmt_wait_tx_done(RMT_CH, 0) == ESP_OK) {
      rmtKick();
    }
  }
}
#endif

// ================== TLC (LED) ==================
void tlcInit() {
  tlc.begin();
  pinMode(TLC_OE_PIN, OUTPUT);
  digitalWrite(TLC_OE_PIN, LOW); // aktif-LOW
  tlcAllOff();
}

void tlcAllOff() {
  for (int ch = 0; ch < (TLC_NUM_DRIVERS * 24); ch++) {
    tlcLedOff(ch);
    g_tlcState[ch] = 0;
  }
  tlc.write();
}

// Flicker yok: sadece dakika/saat/gün değişince yazar
void tlcUpdateFromRTC_NoFlicker() {

  if (!rtcEnsureReady()) return;

  // ✅ scope fix: en başta tanımla
  bool rtcReadOk = false;

  // RTC oku
  DateTime now = rtc.now();

  // RTC okuma doğrulama (yıl kontrolü)
  int y = now.year();
  rtcReadOk = (y >= 2020 && y <= 2100);

  // ---- FAIL-SAFE BAŞI ----
  if (!rtcReadOk) {

    // lastRtcOkMs global/static olmalı:
    // static uint32_t lastRtcOkMs = 0;  (global'e veya fonksiyon içine static olarak)
    if (lastRtcOkMs == 0) lastRtcOkMs = millis();

    // 5 sn'den uzun RTC saçmalıyorsa toparlamayı dene
    if (millis() - lastRtcOkMs > 5000) {

      // I2C recover
      Wire.begin(SDA_PIN, SCL_PIN);
      delayMicroseconds(10000);

      // RTC yeniden başlat
      rtc_ok = rtc.begin();

  if (rtcEnsureReady()) {
        DateTime tryNow = rtc.now();
        int ty = tryNow.year();
        if (ty >= 2020 && ty <= 2100) {
          now = tryNow;
          rtcReadOk = true;
          lastRtcOkMs = millis();
          forceLedRefresh();
        }
      }

      // Hâlâ toparlamadı → fail pattern
      if (!rtcReadOk) {
        for (int ch = 0; ch < 48; ch++) tlcLedOff(ch);

        const int BASE2 = 24;
        tlcLedOn(BASE2 + 4); // AM
        tlcLedOn(BASE2 + 5); // PM
        tlc.write();
        return;
      }

    } else {
      // 5 sn dolmadan hiçbir şey yapma
      return;
    }

  } else {
    // RTC OK
    lastRtcOkMs = millis();
  }
  // ---- FAIL-SAFE SONU ----

  // -------- NORMAL LED LOGIC --------
  int hour24 = now.hour();
  int minute = now.minute();
  int day    = now.day();

  // Flicker önleme
  if (minute == g_lastLedMinute &&
      hour24 == g_lastLedHour &&
      day    == g_lastLedDay) return;

  g_lastLedMinute = minute;
  g_lastLedHour   = hour24;
  g_lastLedDay    = day;

  int hour12 = hour24 % 12;
  if (hour12 == 0) hour12 = 12;
  int hourIdx = hour12 - 1;
  bool isAM = (hour24 < 12);

  int min5Idx = minute / 5;
  int within5 = minute % 5;

  int moon8 = (int)computeMoonIndexReal8(now);

  const int BASE1 = 0;
  const int BASE2 = 24;

  uint16_t target[TLC_NUM_DRIVERS * 24] = {};

  // Saat
  target[BASE1 + hourIdx] = 4095;

  // 5'lik dakika
  target[BASE1 + 12 + min5Idx] = 4095;

  // 1 dakikalık LED'ler
  if (within5 >= 1 && within5 <= 4) {
    for (int i = 0; i < within5; i++) {
      target[BASE2 + i] = 4095;
    }
  }

  // AM / PM (donanım swap düzeltmesi)
  if (isAM) target[BASE2 + 5] = 4095;
  else      target[BASE2 + 4] = 4095;

  // Ay fazı
  if (moon8 >= 1 && moon8 <= 7) {
    target[BASE2 + 6 + (moon8 - 1)] = 4095;
  }

  const uint8_t steps = 14;
  const uint16_t maxPwm = 4095;
  uint16_t perStep = (uint16_t)max(0, (int)(g_fadeMs / steps));
  for (uint8_t s = 0; s <= steps; s++) {
    for (int ch = 0; ch < (TLC_NUM_DRIVERS * 24); ch++) {
      uint16_t start = g_tlcState[ch];
      uint16_t end = target[ch];
      if (start == end) {
        tlc.setPWM(ch, start);
      } else {
        // FIX
        int32_t diff = (int32_t)end - (int32_t)start;
        int32_t val = (int32_t)start + (diff * (int32_t)s) / (int32_t)steps;
        if (val < 0) val = 0;
        if (val > (int32_t)maxPwm) val = maxPwm;
        tlc.setPWM(ch, (uint16_t)val);
      }
    }
    tlc.write();
    delay(perStep);
  }

  for (int ch = 0; ch < (TLC_NUM_DRIVERS * 24); ch++) {
    g_tlcState[ch] = target[ch];
  }
}

// ================== USER MODE + SCHEDULE ==================
void loadModePrefs() {
  prefs.begin("modes", true);
  g_modeRpmSlow = prefs.getFloat("rpm_slow", 18.0f);
  g_modeRpmMed  = prefs.getFloat("rpm_med", 23.0f);
  g_modeRpmFast = prefs.getFloat("rpm_fast", 35.0f);
  int sel = prefs.getInt("sel", (int)MODE_MED);
  prefs.end();

  if (sel < 0) sel = 0;
  if (sel > 2) sel = 2;
  g_selectedMode = (UserMode)sel;
}

void saveModePrefs() {
  prefs.begin("modes", false);
  prefs.putFloat("rpm_slow", g_modeRpmSlow);
  prefs.putFloat("rpm_med", g_modeRpmMed);
  prefs.putFloat("rpm_fast", g_modeRpmFast);
  prefs.putInt("sel", (int)g_selectedMode);
  prefs.end();
}

float modeToRpm(UserMode mode) {
  switch (mode) {
    case MODE_SLOW: return g_modeRpmSlow;
    case MODE_FAST: return g_modeRpmFast;
    case MODE_MED:
    default: return g_modeRpmMed;
  }
}

const char* modeToLabel(UserMode mode) {
  switch (mode) {
    case MODE_SLOW: return "Yavaş";
    case MODE_FAST: return "Hızlı";
    case MODE_MED:
    default: return "Orta";
  }
}

UserMode parseMode(const String& modeStr) {
  if (modeStr == "slow") return MODE_SLOW;
  if (modeStr == "fast") return MODE_FAST;
  return MODE_MED;
}

void applySelectedMode(bool forceApply) {
  float rpm = modeToRpm(g_selectedMode);
  if (forceApply || fabs(rpm - g_lastRPM) > 0.01f) {
    applyMotorRPM(rpm);
  }
}

void loadSchedulePrefs() {
  prefs.begin("sched", true);
  g_schedEnabled = prefs.getBool("en", false);
  g_schedStartH = (uint8_t)prefs.getInt("sh", 9);
  g_schedStartM = (uint8_t)prefs.getInt("sm", 0);
  g_schedEndH = (uint8_t)prefs.getInt("eh", 23);
  g_schedEndM = (uint8_t)prefs.getInt("em", 0);
  prefs.end();

  if (g_schedStartH > 23) g_schedStartH = 9;
  if (g_schedEndH > 23) g_schedEndH = 23;
  if (g_schedStartM > 59) g_schedStartM = 0;
  if (g_schedEndM > 59) g_schedEndM = 0;
}

void saveSchedulePrefs() {
  prefs.begin("sched", false);
  prefs.putBool("en", g_schedEnabled);
  prefs.putInt("sh", g_schedStartH);
  prefs.putInt("sm", g_schedStartM);
  prefs.putInt("eh", g_schedEndH);
  prefs.putInt("em", g_schedEndM);
  prefs.end();
}

bool isScheduleWindowActive() {
  if (!rtcEnsureReady()) return false;
  DateTime now = rtc.now();
  int cur = now.hour() * 60 + now.minute();
  int start = (int)g_schedStartH * 60 + (int)g_schedStartM;
  int end = (int)g_schedEndH * 60 + (int)g_schedEndM;

  if (start == end) return false;
  if (start < end) return (cur >= start && cur < end);
  return (cur >= start || cur < end);
}

// ================== Security Prefs ==================
void saveSecurityDefaultsIfMissing() {
  prefs.begin("secure", false);
  if (prefs.getString("apPass", "").length() == 0) prefs.putString("apPass", AP_PASS_DEFAULT);
  if (prefs.getString("adminKey", "").length() == 0) prefs.putString("adminKey", "OMORA2026");
  prefs.end();
}

void loadSecurityPrefs() {
  saveSecurityDefaultsIfMissing();
  prefs.begin("secure", true);
  g_apPass = prefs.getString("apPass", AP_PASS_DEFAULT);
  g_adminKey = prefs.getString("adminKey", "OMORA2026");
  prefs.end();
  if (g_apPass.length() < 8) g_apPass = AP_PASS_DEFAULT;
  if (g_adminKey.length() == 0) g_adminKey = "OMORA2026";
}

// ================== WiFi CONFIG ==================
void loadWifiConfig() {
  prefs.begin("wifi", true);
  sta_ssid = prefs.getString("ssid", "");
  sta_pass = prefs.getString("pass", "");
  prefs.end();
  sta_enabled = (sta_ssid.length() > 0);
}

void saveWifiConfig(const String& ssid, const String& pass) {
  prefs.begin("wifi", false);
  prefs.putString("ssid", ssid);
  prefs.putString("pass", pass);
  prefs.end();

  sta_ssid = ssid;
  sta_pass = pass;
  sta_enabled = (sta_ssid.length() > 0);
}

void wifiTryConnect() {
  if (!sta_enabled || sta_ssid.length() == 0) {
    sta_connected = false;
    g_wifiState = WIFI_IDLE;
    return;
  }

  if (g_wifiState == WIFI_IDLE) {
    WiFi.mode(WIFI_AP_STA);
    WiFi.begin(sta_ssid.c_str(), sta_pass.c_str());
    g_wifiAttemptStartMs = millis();
    g_wifiState = WIFI_WAITING;
    return;
  }

  if (g_wifiState == WIFI_WAITING) {
    wl_status_t st = WiFi.status();
    if (st == WL_CONNECTED) {
      sta_connected = true;
      g_wifiState = WIFI_IDLE;
      syncRTCFromNTP();
      return;
    }

    if (millis() - g_wifiAttemptStartMs >= WIFI_CONNECT_TIMEOUT_MS) {
      sta_connected = false;
      g_wifiState = WIFI_IDLE;
      WiFi.disconnect();
      return;
    }
  }
}

void wifiService() {
  if (sta_enabled && !sta_connected) {
    if (g_wifiState == WIFI_IDLE && (millis() - lastWifiAttempt) > WIFI_RETRY_INTERVAL) {
      lastWifiAttempt = millis();
      wifiTryConnect();
    } else if (g_wifiState == WIFI_WAITING) {
      wifiTryConnect();
    }
  }
}

void wifiInit() {
  loadWifiConfig();
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, g_apPass.c_str());
  if (sta_enabled) {
    lastWifiAttempt = millis();
    wifiTryConnect();
  }
}

// ================== NTP -> RTC ==================
void syncRTCFromNTP() {
  if (!sta_connected) return;
  if (!rtcEnsureReady()) return;

  configTime(gmtOffset_sec, daylightOffset_sec, ntpServer);

  time_t nowTr = 0;
  for (int i = 0; i < 3; i++) {
    nowTr = time(nullptr);
    if (nowTr >= 100000) break;
    delay(200);
  }
  if (nowTr < 100000) return;

  struct tm t;
  localtime_r(&nowTr, &t);

  DateTime ntpTime(
    t.tm_year + 1900,
    t.tm_mon + 1,
    t.tm_mday,
    t.tm_hour,
    t.tm_min,
    t.tm_sec
  );

  rtc.adjust(ntpTime);
  lastRTCSync = millis();

  forceLedRefresh();
  tlcUpdateFromRTC_NoFlicker();
}

bool rtcEnsureReady() {
  static uint32_t lastRtcCheckMs = 0;
  static uint32_t lastRecoverMs = 0;

  if (millis() - lastRtcCheckMs < 500 && rtc_ok) return true;
  lastRtcCheckMs = millis();

  if (!rtc.begin()) {
    rtc_ok = false;
  } else {
    DateTime now = rtc.now();
    int y = now.year();
    rtc_ok = (y >= 2020 && y <= 2100);
  }

  if (rtc_ok) return true;

  if (millis() - lastRecoverMs > 5000) {
    lastRecoverMs = millis();
    Wire.begin(SDA_PIN, SCL_PIN);
    delay(2);
    if (rtc.begin()) {
      DateTime now = rtc.now();
      int y = now.year();
      rtc_ok = (y >= 2020 && y <= 2100);
    }
  }
  return rtc_ok;
}

// ================== VIB ==================
void vibrateOnce(uint16_t ms) {
  if (ms == 0) return;
  g_vibPulseActive = true;
  g_vibPulseEndMs = millis() + ms;
  digitalWrite(VIB_PIN, HIGH);
}

void vibrateService() {
  if (!g_vibPulseActive) return;
  if (millis() >= g_vibPulseEndMs) {
    g_vibPulseActive = false;
    digitalWrite(VIB_PIN, LOW);
  }
}

// ================== DRIVER SETTINGS ==================
void applyDriverSettings() {
  driver.rms_current(g_current_mA);
  driver.en_spreadCycle(g_spreadMode);

  driver.pwm_autoscale(true);
  driver.pwm_autograd(true);

  // Stealth tarafında “daha yumuşak” eşik
  if (!g_spreadMode) driver.TPWMTHRS(500);
  else               driver.TPWMTHRS(0);
}

// ================== EKRAN (LFX) ==================
void drawStaticLayout() {
  gfx.fillScreen(COLOR_BLACK);
  gfx.drawCircle(70, 110, 40, COLOR_BLUE);
  gfx.drawCircle(70, 110, 41, COLOR_BLUE);
  gfx.drawCircle(170, 110, 40, COLOR_BLUE);
  gfx.drawCircle(170, 110, 41, COLOR_BLUE);
}

void drawWifiIcon(bool connected) {
  const int cx = 210;
  const int cy = 18;
  gfx.fillRect(190, 2, 50, 32, COLOR_BLACK);

  uint16_t wifiColor = connected ? COLOR_GREEN : COLOR_RED;
  gfx.drawCircle(cx, cy, 12, wifiColor);
  gfx.drawCircle(cx, cy, 8, wifiColor);
  gfx.drawCircle(cx, cy, 4, wifiColor);
  gfx.fillRect(cx - 14, cy, 28, 14, COLOR_BLACK);
  gfx.fillCircle(cx, cy + 8, 2, wifiColor);

  if (!connected) {
    gfx.drawLine(cx - 14, cy - 12, cx + 14, cy + 12, COLOR_RED);
  }
}

// Dinamik alanları temizleyip yazıyoruz
void drawStatusScreen() {
  drawWifiIcon(sta_connected);

  if (rtcEnsureReady()) {
    DateTime now = rtc.now();
    char buf[6];
    snprintf(buf, sizeof(buf), "%02d:%02d", now.hour(), now.minute());
    g_timeStr = String(buf);

    static const char* months[12] = {"JAN","FEB","MAR","APR","MAY","JUN","JUL","AUG","SEP","OCT","NOV","DEC"};
    static const char* days[7] = {"SUN","MON","TUE","WED","THU","FRI","SAT"};
    char dateBuf[24];
    snprintf(dateBuf, sizeof(dateBuf), "%02d %s %04d • %s", now.day(), months[now.month() - 1], now.year(), days[now.dayOfTheWeek()]);
    g_dateStr = String(dateBuf);
  } else {
    g_timeStr = "--:--";
    g_dateStr = "-- --- ---- • ---";
  }

  gfx.fillRect(10, 8, 90, 26, COLOR_BLACK);
  gfx.setTextColor(COLOR_WHITE);
  gfx.setTextSize(2);
  gfx.setCursor(12, 12);
  gfx.print(g_timeStr);

  // Temperature value
  gfx.fillRect(40, 98, 60, 28, COLOR_BLACK);
  gfx.setTextColor(COLOR_WHITE);
  gfx.setTextSize(2);
  gfx.setCursor(42, 100);
  if (!isnan(g_tempC)) {
    gfx.print(g_tempC, 1);
    gfx.print("C");
  } else {
    gfx.print("--.-C");
  }

  // Humidity value
  gfx.fillRect(145, 98, 50, 28, COLOR_BLACK);
  gfx.setTextColor(COLOR_WHITE);
  gfx.setTextSize(2);
  gfx.setCursor(145, 100);
  if (!isnan(g_humPct)) {
    gfx.print(g_humPct, 0);
    gfx.print("%");
  } else {
    gfx.print("--%");
  }

  // Date line
  gfx.fillRect(10, 165, 220, 22, COLOR_BLACK);
  gfx.setTextColor(COLOR_BLUE);
  gfx.setTextSize(1);
  gfx.setCursor(12, 170);
  gfx.print(g_dateStr);
}

// ================== WEB ROUTES ==================
void setupWebServer() {
  server.on("/",           HTTP_GET,  handleRoot);
  server.on("/saveWifi",   HTTP_POST, handleSaveWifi);
  server.on("/settime",    HTTP_POST, handleSetTime);
  server.on("/syncNtp",    HTTP_GET,  handleSyncNtp);

  server.on("/motor",      HTTP_GET,  handleMotorPage);
  server.on("/status",     HTTP_GET,  handleStatusJson);

  server.on("/setEnable",  HTTP_GET,  handleSetEnableAjax);
  server.on("/toggleDir",  HTTP_GET,  handleToggleDirAjax);
  server.on("/setRpm",     HTTP_GET,  handleSetRpmAjax);

  server.on("/setJogSpd",  HTTP_GET,  handleSetJogSpeedAjax);
  server.on("/setHomeSpd", HTTP_GET,  handleSetHomeSpeedAjax);

  server.on("/jogStart",   HTTP_GET,  handleJogStart);
  server.on("/jogStop",    HTTP_GET,  handleJogStop);

  server.on("/setHome",    HTTP_GET,  handleSetHome);
  server.on("/pos",        HTTP_GET,  handlePosJson);
  server.on("/goHome",     HTTP_GET,  handleGoHome);

  server.on("/contOn",     HTTP_GET,  handleContOn);
  server.on("/contOff",    HTTP_GET,  handleContOff);
  server.on("/contToggle", HTTP_GET,  handleContToggle);

  server.on("/setCur",     HTTP_GET,  handleSetCurrentAjax);
  server.on("/setMode",    HTTP_GET,  handleSetModeAjax);

  server.on("/setStepGen", HTTP_GET,  handleSetStepGenAjax);

  server.on("/setUserMode",     HTTP_GET,  handleSetUserMode);
  server.on("/getUserMode",     HTTP_GET,  handleGetUserMode);
  server.on("/adminSetModeRpm", HTTP_GET,  handleAdminSetModeRpm);
  server.on("/saveSchedule",    HTTP_POST, handleSaveSchedule);
  server.on("/scheduleStatus",  HTTP_GET,  handleScheduleStatus);
  server.on("/saveCycle",       HTTP_POST, handleSaveCycle);
  server.on("/cycleStatus",     HTTP_GET,  handleCycleStatus);
  server.on("/override",        HTTP_GET,  handleOverride);
  server.on("/setVibDur",       HTTP_POST, handleSetVibDuration);
  server.on("/setFadeMs",       HTTP_POST, handleSetFadeMs);

  server.on("/admin-omas",       HTTP_GET,  handleAdminPage);
  server.on("/ledAllOff",       HTTP_GET,  handleLedAllOff);
  server.on("/ledAllOn",        HTTP_GET,  handleLedAllOn);
  server.on("/ledTest",         HTTP_GET,  handleLedTest);

  server.begin();
}

// ================== ROOT PAGE (MÜŞTERİ PANELİ) ==================
void handleRoot() {
  String html = R"rawliteral(
<!doctype html>
<html lang="en">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <title>OMORA LUSSO</title>
  <style>
    :root{--bg:#f4f4f4;--card:#ffffff;--muted:#7b7b7b;--shadow:0 8px 18px rgba(0,0,0,.08);--radius:20px;--accent:#111;}
    *{box-sizing:border-box;}
    body{font-family:-apple-system,BlinkMacSystemFont,'Segoe UI',Roboto,Arial,sans-serif;background:var(--bg);color:#111;margin:0;padding:18px;}
    .hero{background:linear-gradient(135deg,#ffffff,#ececec);border-radius:24px;padding:22px;box-shadow:var(--shadow);margin-bottom:18px;}
    .hero h1{margin:0;font-size:26px;letter-spacing:.5px;}
    .hero .sub{margin-top:6px;color:var(--muted);font-size:14px;}
    .status-row{display:flex;gap:12px;flex-wrap:wrap;margin-top:12px;font-size:13px;color:#444;}
    .pill{background:#fff;border-radius:999px;padding:6px 12px;border:1px solid #e4e4e4;}
    .card{background:var(--card);border-radius:var(--radius);padding:16px;margin-bottom:16px;box-shadow:var(--shadow);}
    .card h2{margin:0 0 10px 0;font-size:18px;}
    .row{display:flex;gap:12px;flex-wrap:wrap;}
    .col{flex:1;min-width:160px;}
    label{display:block;margin:8px 0 6px 0;font-size:13px;color:#333;}
    input,select{width:100%;padding:10px;border-radius:14px;border:1px solid #ddd;background:#fff;font-size:14px;}
    button{padding:12px 16px;border-radius:16px;border:none;background:#111;color:#fff;font-weight:600;cursor:pointer;}
    .btn-ghost{background:#f1f1f1;color:#111;border:1px solid #ddd;}
    .btn-green{background:#1b8b4b;color:#fff;}
    .btn-red{background:#c62828;color:#fff;}
    .mode-grid{display:grid;grid-template-columns:repeat(3,1fr);gap:10px;}
    .mode-btn{background:#f6f6f6;border:1px solid #ddd;color:#111;border-radius:14px;padding:12px 10px;font-weight:600;}
    .mode-btn.active{background:#111;color:#fff;border-color:#111;}
    .small{font-size:12px;color:var(--muted);}
    .msg{margin-top:8px;font-size:12px;color:#1b8b4b;min-height:16px;}
    .badge{display:inline-block;padding:4px 10px;border-radius:12px;background:#f0f0f0;font-size:12px;}
  </style>
</head>
<body>
  <div class="hero">
    <h1>OMORA LUSSO</h1>
    <div class="sub">Modern Mobile Panel</div>
    <div class="status-row">
      <div class="pill">Wi-Fi: <span id="wifiState">__STA__</span></div>
      <div class="pill">Time: <span id="timeNow">--:--</span></div>
    </div>
  </div>

  <div class="card">
    <h2>Network (Wi-Fi)</h2>
    <div class="small">AP: __APSSID__ | Password: __APPASS__</div>
    <div class="row" style="margin-top:12px;">
      <div class="col">
        <label>STA SSID</label>
        <input id="ssidInput" type="text" value="__SSID__">
      </div>
      <div class="col">
        <label>STA Password</label>
        <input id="passInput" type="password" value="__PASS__">
      </div>
    </div>
    <button style="margin-top:10px" onclick="saveWifi()">Connect</button>
    <div class="msg" id="wifiMsg"></div>
    <div class="small" id="ipInfo"></div>
  </div>

  <div class="card">
    <h2>Time Settings</h2>
    <div class="row">
      <div class="col">
        <label>Manual Time (HH:MM)</label>
        <input id="timeInput" type="text" placeholder="12:34" maxlength="5">
      </div>
      <div class="col">
        <label>&nbsp;</label>
        <button class="btn-ghost" onclick="setTimeManual()">Save</button>
      </div>
    </div>
    <button class="btn-ghost" style="margin-top:10px" onclick="syncNtp()">Sync Time from Internet (NTP)</button>
    <div class="msg" id="timeMsg"></div>
  </div>

  <div class="card">
    <h2>Activity / Working Hours</h2>
    <div class="row">
      <div class="col"><label>Start</label><input id="schedStart" type="time"></div>
      <div class="col"><label>End</label><input id="schedEnd" type="time"></div>
    </div>
    <div class="row" style="margin-top:10px;">
      <button class="btn-green" onclick="saveSchedule(true)">Enable Timer</button>
      <button class="btn-red" onclick="saveSchedule(false)">Disable Timer</button>
    </div>
    <div class="msg" id="schedMsg"></div>
    <div class="small">Status: <span class="badge" id="schedState">-</span></div>
    <div class="row">
      <div class="col"><label>Work (min)</label><input id="workMin" type="number" min="1" step="1"></div>
      <div class="col"><label>Rest (min)</label><input id="restMin" type="number" min="1" step="1"></div>
    </div>
    <button class="btn-ghost" style="margin-top:10px" onclick="saveCycle()">Save Cycle</button>
    <div class="msg" id="cycleMsg"></div>
    <div class="row" style="margin-top:10px;">
      <button class="btn-green" onclick="setOverride('cont')">Continuous Run</button>
      <button class="btn-red" onclick="setOverride('stop')">Stop Motor</button>
      <button class="btn-ghost" onclick="setOverride('timer')">Resume Timer Mode</button>
    </div>
    <div class="small">Mode: <span class="badge" id="cycleMode">-</span></div>
    <div class="small">Cycle State: <span class="badge" id="cycleState">-</span></div>
    <div class="small">Remaining: <span class="badge" id="cycleRemain">-</span></div>
  </div>

  <div class="card">
    <h2>Mode Selection</h2>
    <div class="mode-grid">
      <button class="mode-btn" id="modeSlow" onclick="setUserMode('slow')">Slow</button>
      <button class="mode-btn" id="modeMed" onclick="setUserMode('med')">Medium</button>
      <button class="mode-btn" id="modeFast" onclick="setUserMode('fast')">Fast</button>
    </div>
    <div class="msg" id="modeMsg"></div>
  </div>

  <div class="card">
    <h2>Status / Details</h2>
    <div class="row">
      <div class="col"><div class="small">Motor</div><div id="motorState">-</div></div>
      <div class="col"><div class="small">Mode</div><div id="modeState">-</div></div>
      <div class="col"><div class="small">Wi-Fi</div><div id="wifiState2">__STA__</div></div>
    </div>
    <div class="row" style="margin-top:10px;">
      <div class="col"><div class="small">Temperature / Humidity</div><div id="envNow">-</div></div>
    </div>
  </div>

  <script>
    const qs = s => document.querySelector(s);
    function setMsg(id, text){ const el = document.getElementById(id); if(el) el.textContent = text; }
    function isEditing(el){ return el && (document.activeElement === el); }
    function setValueIfNotEditing(el, value){ if(!el) return; if(isEditing(el)) return; el.value = value; }
    async function api(path, opts){ const r = await fetch(path, opts || {}); return await r.text(); }
    async function apiJson(path){ const r = await fetch(path); return await r.json(); }
    async function saveWifi(){
      const ssid = qs('#ssidInput').value;
      const pass = qs('#passInput').value;
      const fd = new URLSearchParams();
      fd.append('ssid', ssid);
      fd.append('pass', pass);
      try{
        await api('/saveWifi',{method:'POST',body:fd});
        setMsg('wifiMsg','Saved, connecting...');
      }catch(e){
        setMsg('wifiMsg','An error occurred');
      }
    }
    async function setTimeManual(){
      const t = qs('#timeInput').value;
      const fd = new URLSearchParams();
      fd.append('time', t);
      try{
        const res = await api('/settime',{method:'POST',body:fd});
        setMsg('timeMsg', res);
      }catch(e){
        setMsg('timeMsg','An error occurred');
      }
    }
    async function syncNtp(){
      try{
        const res = await api('/syncNtp');
        setMsg('timeMsg', res);
      }catch(e){
        setMsg('timeMsg','NTP failed');
      }
    }
    async function saveSchedule(en){
      const start = qs('#schedStart').value;
      const end = qs('#schedEnd').value;
      const fd = new URLSearchParams();
      fd.append('en', en ? '1':'0');
      fd.append('start', start);
      fd.append('end', end);
      try{
        const res = await api('/saveSchedule',{method:'POST',body:fd});
        setMsg('schedMsg', res);
      }catch(e){
        setMsg('schedMsg','An error occurred');
      }
    }
    async function saveCycle(){
      const work = parseInt(qs('#workMin').value || '55', 10);
      const rest = parseInt(qs('#restMin').value || '5', 10);
      const fd = new URLSearchParams();
      fd.append('workMin', String(work));
      fd.append('restMin', String(rest));
      try{
        const res = await api('/saveCycle',{method:'POST',body:fd});
        setMsg('cycleMsg', res);
      }catch(e){
        setMsg('cycleMsg','An error occurred');
      }
    }
    async function setOverride(mode){
      try{
        await api('/override?m='+encodeURIComponent(mode));
      }catch(e){}
    }
    async function setUserMode(m){
      try{
        await api('/setUserMode?m='+encodeURIComponent(m));
        setMsg('modeMsg','Mode updated');
      }catch(e){
        setMsg('modeMsg','An error occurred');
      }
    }
    function highlightMode(sel){
      ['slow','med','fast'].forEach(k=>{
        const el = document.getElementById('mode'+(k==='med'?'Med':(k==='slow'?'Slow':'Fast')));
        if(!el) return;
        if(k===sel) el.classList.add('active');
        else el.classList.remove('active');
      });
    }
    async function refresh(){
      try{
        const st = await apiJson('/status');
        const modeData = await apiJson('/getUserMode');
        const sch = await apiJson('/scheduleStatus');
        const cycle = await apiJson('/cycleStatus');
        const wifiText = st.staConnected ? 'Connected' : 'Not connected';
        document.getElementById('wifiState').textContent = wifiText;
        document.getElementById('wifiState2').textContent = wifiText;
        document.getElementById('timeNow').textContent = st.timeStr;
        document.getElementById('envNow').textContent = (st.tempC?Number(st.tempC).toFixed(1):'--')+'°C / '+(st.humPct?Number(st.humPct).toFixed(0):'--')+'%';
        document.getElementById('motorState').textContent = st.motorEnabled ? (st.continuous ? 'Running' : 'Ready') : 'Off';
        document.getElementById('modeState').textContent = modeData.selectedLabel;
        if (sch){
          document.getElementById('schedState').textContent = sch.en ? (sch.inWindow ? 'Active' : 'Inactive') : 'Disabled';
          if (sch.start && sch.end){
            setValueIfNotEditing(qs('#schedStart'), sch.start);
            setValueIfNotEditing(qs('#schedEnd'), sch.end);
          }
        }
        const overrideMode = st.manualOverride || 'TIMER';
        document.getElementById('cycleMode').textContent = overrideMode;
        document.getElementById('cycleState').textContent = st.cycleState || '-';
        if (cycle && typeof cycle.nextMsRemaining === 'number') {
          const mins = Math.max(0, Math.round(cycle.nextMsRemaining / 60000));
          document.getElementById('cycleRemain').textContent = mins + ' min';
        } else {
          document.getElementById('cycleRemain').textContent = '-';
        }
        highlightMode(modeData.selected);
        const ipInfo = document.getElementById('ipInfo');
        if(ipInfo){
          ipInfo.textContent = st.staConnected ? ('IP: '+st.staIP) : '';
        }
        if (st.cycleWorkMin) setValueIfNotEditing(qs('#workMin'), st.cycleWorkMin);
        if (st.cycleRestMin) setValueIfNotEditing(qs('#restMin'), st.cycleRestMin);
      }catch(e){}
    }
    setInterval(refresh, 900);
    refresh();
  </script>
</body>
</html>
)rawliteral";

  html.replace("__SSID__", htmlEscape(sta_ssid));
  html.replace("__PASS__", htmlEscape(sta_pass));
  html.replace("__APSSID__", String(AP_SSID));
  html.replace("__APPASS__", g_apPass);
  html.replace("__STA__", sta_connected ? "CONNECTED" : "DISCONNECTED");

  server.send(200, "text/html", html);
}

void handleSaveWifi() {
  String newSsid = server.arg("ssid");
  String newPass = server.arg("pass");
  if (newSsid.length() == 0) { server.send(400, "text/plain", "SSID required"); return; }

  saveWifiConfig(newSsid, newPass);
  sta_connected = false;
  lastWifiAttempt = millis();
  wifiTryConnect();

  vibrateOnce(g_vibDurationMs);
  server.send(200, "text/plain", "Saved. Connecting...");
}

void handleSetTime() {
  String t = server.arg("time");
  if (t.length() != 5 || t.charAt(2) != ':') { server.send(400, "text/plain", "Use HH:MM format"); return; }
  int hh = t.substring(0, 2).toInt();
  int mm = t.substring(3, 5).toInt();
  if (hh < 0 || hh > 23 || mm < 0 || mm > 59) { server.send(400, "text/plain", "Invalid time"); return; }
  if (!rtcEnsureReady()) { server.send(500, "text/plain", "RTC not detected"); return; }

  DateTime now = rtc.now();
  rtc.adjust(DateTime(now.year(), now.month(), now.day(), hh, mm, 0));

  forceLedRefresh();
  tlcUpdateFromRTC_NoFlicker();

  drawStatusScreen();
  vibrateOnce(g_vibDurationMs);
  server.send(200, "text/plain", "RTC set successfully");
}

void handleSyncNtp() {
  if (!sta_connected) { server.send(500, "text/plain", "No internet connection"); return; }
  if (!rtcEnsureReady()) { server.send(500, "text/plain", "RTC not detected"); return; }

  configTime(gmtOffset_sec, daylightOffset_sec, ntpServer);
  time_t nowTr = 0;
  for (int i = 0; i < 3; i++) {
    nowTr = time(nullptr);
    if (nowTr >= 100000) break;
    delay(200);
  }
  if (nowTr < 100000) {
    server.send(500, "text/plain", "NTP sync failed");
    return;
  }

  struct tm t;
  localtime_r(&nowTr, &t);
  DateTime ntpTime(
    t.tm_year + 1900,
    t.tm_mon + 1,
    t.tm_mday,
    t.tm_hour,
    t.tm_min,
    t.tm_sec
  );
  rtc.adjust(ntpTime);
  lastRTCSync = millis();
  forceLedRefresh();
  tlcUpdateFromRTC_NoFlicker();

  drawStatusScreen();
  vibrateOnce(g_vibDurationMs);
  server.send(200, "text/plain", "NTP synced successfully");
}

// ================== MOTOR SAYFASI ==================
void handleMotorPage() {
  String page = R"rawliteral(
<!DOCTYPE html><html>
<head>
<meta charset="UTF-8">
<title>OMORA Motor Control</title>
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<style>
body { background:#0b0b0b; color:#eee; font-family:Arial, sans-serif; padding:16px; }
.card { background:#121212; border:1px solid #2a2a2a; padding:16px; border-radius:14px; max-width:580px; margin:0 auto; }
h1{font-size:20px;margin:0 0 8px 0;}
a{color:#4FC3F7;text-decoration:none;}
.row{display:flex;gap:10px;flex-wrap:wrap;}
button{padding:11px 14px;border:none;border-radius:12px;cursor:pointer;font-weight:700;}
.on{background:#2e7d32;color:#fff;}
.off{background:#c62828;color:#fff;}
.mid{background:#1565c0;color:#fff;}
.warn{background:#ffa000;color:#000;}
.gray{background:#2b2b2b;color:#fff;}
hr{border:0;border-top:1px solid #2a2a2a;margin:14px 0;}
label{display:block;margin:10px 0 6px 0;font-size:13px;opacity:.9}
input[type=range]{width:100%}
input[type=number], select{width:100%;padding:10px;border-radius:10px;border:1px solid #333;background:#000;color:#eee}
.small{font-size:12px;opacity:.8}
.badge{display:inline-block;padding:4px 10px;border-radius:999px;border:1px solid #333;background:#000;margin-left:6px}
.kv{font-family:ui-monospace, SFMono-Regular, Menlo, Monaco, Consolas, "Liberation Mono"; font-size:12px;}
</style>
</head>
<body>
<div class="card">
  <h1>OMORA - Motor / Jog / Home</h1>
  <p><a href="/">⏎ Ana Panele Don</a></p>

  <div class="row">
    <button class="on" onclick="setEnable(1)">Motor ON</button>
    <button class="off" onclick="setEnable(0)">Motor OFF</button>
    <button class="mid" onclick="toggleDir()">Yön Değiştir</button>
  </div>

  <hr/>
  <label>Step Generator (TIMER / RMT)</label>
  <select id="stepgenSel" onchange="setStepGen()">
    <option value="timer">TIMER (ISR + GPIO toggle)</option>
    <option value="rmt">RMT (daha ipeksi)</option>
  </select>
  <div class="small">RMT seçilirse STEP sinyali daha stabil olur. RMT yoksa otomatik TIMER'a düşer.</div>

  <hr/>
  <label>Mod Seçimi</label>
  <div class="row">
    <button class="gray" style="flex:1" onclick="setMode('silent')">Sessiz (Stealth)</button>
    <button class="gray" style="flex:1" onclick="setMode('torque')">Tork (Spread)</button>
  </div>

  <hr/>
  <label>Akım (mA)</label>
  <div class="row">
    <div style="flex:1;min-width:200px">
      <input id="curInput" type="number" min="50" max="1200" step="10" value="350">
    </div>
    <div style="flex:1;min-width:200px">
      <button class="warn" onclick="applyCurrent()">Akımı Uygula</button>
    </div>
  </div>

  <hr/>
  <label>RPM Kontrol (1-120)</label>
  <div class="row">
    <div style="flex:1;min-width:180px">
      <label>RPM Yaz</label>
      <input id="rpmInput" type="number" min="1" max="120" step="0.1" value="28">
    </div>
    <div style="flex:1;min-width:180px">
      <label>RPM Slider</label>
      <input id="rpmSlider" type="range" min="1" max="120" value="28" oninput="rpmSliderChanged()">
    </div>
  </div>
  <div class="row" style="margin-top:10px">
    <button class="warn" style="flex:1" onclick="applyRpm()">RPM Kaydet</button>
  </div>

  <hr/>
  <div class="row">
    <button class="on" onclick="contOn()">SÜREKLİ: ON</button>
    <button class="off" onclick="contOff()">SÜREKLİ: OFF</button>
    <button class="mid" onclick="contToggle()">SÜREKLİ: TOGGLE</button>
  </div>

  <hr/>
  <label>Jog Hızı (ms aralık)</label>
  <input id="jogMs" type="number" min="1" max="50" value="2">
  <button class="warn" onclick="setJogSpeed()">Jog Hızı Kaydet</button>

  <div class="row" style="margin-top:8px">
    <button class="mid" style="flex:1"
      onpointerdown="jogStart(-1)" onpointerup="jogStop()" onpointerleave="jogStop()" onpointercancel="jogStop()">← SOL JOG</button>

    <button class="mid" style="flex:1"
      onpointerdown="jogStart(1)" onpointerup="jogStop()" onpointerleave="jogStop()" onpointercancel="jogStop()">SAĞ JOG →</button>
  </div>

  <hr/>
  <label>Home Hızı (step delay us)</label>
  <input id="homeUs" type="number" min="150" max="2000" value="500">
  <button class="warn" onclick="setHomeSpeed()">Home Hızı Kaydet</button>

  <div class="row" style="margin-top:8px">
    <button class="warn" style="flex:1" onclick="setHome()">HOME Kaydet</button>
    <button class="warn" style="flex:1" onclick="goHome()">HOME'a Git</button>
  </div>

  <hr/>
  <div class="kv">
    <div>Motor: <span id="motorState">-</span> <span class="badge" id="modeNow">-</span></div>
    <div>StepGen: <span id="stepgenNow">-</span> | RMTReady: <span id="rmtNow">-</span></div>
    <div>DriverMode: <span id="drvMode">-</span> | Akım: <span id="curNow">-</span> mA</div>
    <div>RPM: <span id="rpmNow">-</span> | interval(us): <span id="intervalNow">-</span></div>
    <div>Saat: <span id="timeNow">--:--</span> | Ay: <span id="moonNow">-</span></div>
    <div>Poz abs: <span id="absPos">-</span>° | rel: <span id="relPos">-</span>° | home: <span id="homeValid">-</span></div>
    <div>WiFi STA: <span id="staNow">-</span></div>
  </div>

  <p id="info" style="margin-top:12px"></p>
</div>

<script>
function info(t){ document.getElementById("info").innerText = t; }
function isEditing(el){ return el && (document.activeElement === el); }
function setValueIfNotEditing(el, value){ if(!el) return; if(isEditing(el)) return; el.value = value; }
function setText(id, txt){ const el = document.getElementById(id); if(el) el.innerText = txt; }

async function api(path){ const r = await fetch(path); return await r.text(); }
async function apiJson(path){ const r = await fetch(path); return await r.json(); }

function setEnable(v){ api("/setEnable?v="+v).then(info).catch(()=>info("ERR")); }
function toggleDir(){ api("/toggleDir").then(info).catch(()=>info("ERR")); }

function rpmSliderChanged(){
  const s = document.getElementById("rpmSlider");
  const i = document.getElementById("rpmInput");
  setValueIfNotEditing(i, s.value);
}
document.addEventListener("input", (e)=>{
  if(e && e.target && e.target.id==="rpmInput"){
    const i = document.getElementById("rpmInput");
    const s = document.getElementById("rpmSlider");
    const v = parseFloat(i.value || 28);
    if(!isEditing(s)) s.value = String(Math.max(1, Math.min(120, Math.round(v))));
  }
});

function applyRpm(){
  const i = document.getElementById("rpmInput");
  const v = parseFloat(i.value || 28);
  api("/setRpm?v="+encodeURIComponent(v)).then(()=>info("RPM Kaydedildi: "+v)).catch(()=>info("ERR"));
}

function setJogSpeed(){
  const v = parseInt(document.getElementById("jogMs").value || 2);
  api("/setJogSpd?v="+encodeURIComponent(v)).then(info).catch(()=>info("ERR"));
}
function setHomeSpeed(){
  const v = parseInt(document.getElementById("homeUs").value || 500);
  api("/setHomeSpd?v="+encodeURIComponent(v)).then(info).catch(()=>info("ERR"));
}

let jogTimer = null;
function jogStart(dir){
  if(jogTimer) return;
  api("/jogStart?dir="+dir).catch(()=>{});
  jogTimer = setInterval(()=>{ api("/jogStart?dir="+dir).catch(()=>{}); }, 250);
}
function jogStop(){
  if(jogTimer){ clearInterval(jogTimer); jogTimer=null; }
  api("/jogStop").catch(()=>{});
}

function setHome(){ api("/setHome").then(info).catch(()=>info("ERR")); }
function goHome(){ api("/goHome").then(info).catch(()=>info("ERR")); }

function contOn(){ api("/contOn").then(info).catch(()=>info("ERR")); }
function contOff(){ api("/contOff").then(info).catch(()=>info("ERR")); }
function contToggle(){ api("/contToggle").then(info).catch(()=>info("ERR")); }

function applyCurrent(){
  const v = parseInt(document.getElementById("curInput").value || 350);
  api("/setCur?v="+encodeURIComponent(v)).then(info).catch(()=>info("ERR"));
}
function setMode(m){ api("/setMode?v="+encodeURIComponent(m)).then(info).catch(()=>info("ERR")); }

function setStepGen(){
  const sel = document.getElementById("stepgenSel").value;
  api("/setStepGen?v="+encodeURIComponent(sel)).then(info).catch(()=>info("ERR"));
}

async function refresh(){
  try{
    const st = await apiJson("/status");

    setText("motorState", st.motorEnabled ? "ON" : "OFF");
    setText("modeNow", st.continuous ? "SUREKLI" : (st.jog ? "JOG" : "HAZIR"));

    setText("stepgenNow", st.stepgen);
    setText("rmtNow", st.rmtReady ? "YES" : "NO");

    const sel = document.getElementById("stepgenSel");
    if(sel && document.activeElement !== sel){
      sel.value = (st.stepgen === "RMT") ? "rmt" : "timer";
    }

    setText("drvMode", st.spreadMode ? "SPREAD (TORK)" : "STEALTH (SESSIZ)");
    setText("curNow", String(st.current_mA));

    setText("rpmNow", Number(st.rpm).toFixed(1));
    setText("intervalNow", String(st.stepTicks));


    setText("timeNow", st.timeStr);
    setText("moonNow", st.moonName);

    setText("absPos", Number(st.absDeg).toFixed(1));
    setText("relPos", Number(st.relDeg).toFixed(1));
    setText("homeValid", st.homeValid ? "YES" : "NO");

    setText("staNow", st.staConnected ? "BAGLI" : "DEGIL");

    setValueIfNotEditing(document.getElementById("rpmInput"), Number(st.rpm).toFixed(1));
    setValueIfNotEditing(document.getElementById("rpmSlider"), String(Math.max(1, Math.min(120, Math.round(st.rpm)))));
    setValueIfNotEditing(document.getElementById("curInput"), String(st.current_mA));
  }catch(e){}
}

setInterval(refresh, 700);
refresh();
</script>
</body>
</html>
)rawliteral";

  server.send(200, "text/html", page);
}

// ================== ADMIN PAGE ==================
void handleAdminPage() {
  // ADMIN URL: /admin-omas?k=<adminKey>
  String token = server.arg("k");
  if (token.length() == 0) {
    server.send(200, "text/plain", "Admin URL: /admin-omas?k=<adminKey>");
    return;
  }
  if (token != g_adminKey) {
    server.send(404, "text/plain", "Not found");
    return;
  }

  String page = R"rawliteral(
<!DOCTYPE html><html>
<head>
<meta charset="UTF-8">
<title>OMORA Admin Panel</title>
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<style>
body { background:#0b0b0b; color:#eee; font-family:Arial, sans-serif; padding:16px; }
.card { background:#121212; border:1px solid #2a2a2a; padding:16px; border-radius:14px; max-width:680px; margin:0 auto 16px auto; }
h1{font-size:20px;margin:0 0 8px 0;}
a{color:#4FC3F7;text-decoration:none;}
.row{display:flex;gap:10px;flex-wrap:wrap;}
button{padding:11px 14px;border:none;border-radius:12px;cursor:pointer;font-weight:700;}
.on{background:#2e7d32;color:#fff;}
.off{background:#c62828;color:#fff;}
.mid{background:#1565c0;color:#fff;}
.warn{background:#ffa000;color:#000;}
.gray{background:#2b2b2b;color:#fff;}
hr{border:0;border-top:1px solid #2a2a2a;margin:14px 0;}
label{display:block;margin:10px 0 6px 0;font-size:13px;opacity:.9}
input[type=range]{width:100%}
input[type=number], input[type=time], select{width:100%;padding:10px;border-radius:10px;border:1px solid #333;background:#000;color:#eee}
.small{font-size:12px;opacity:.8}
.badge{display:inline-block;padding:4px 10px;border-radius:999px;border:1px solid #333;background:#000;margin-left:6px}
.kv{font-family:ui-monospace, SFMono-Regular, Menlo, Monaco, Consolas, "Liberation Mono"; font-size:12px;}
</style>
</head>
<body>
<div class="card">
  <h1>Admin Panel</h1>
  <div class="small">Motor, mod ve LED yönetimi.</div>
</div>

<div class="card">
  <h1>Motor / Jog / Home</h1>
  <div class="row">
    <button class="on" onclick="setEnable(1)">Motor ON</button>
    <button class="off" onclick="setEnable(0)">Motor OFF</button>
    <button class="mid" onclick="toggleDir()">Yön Değiştir</button>
  </div>

  <hr/>
  <label>Step Generator (TIMER / RMT)</label>
  <select id="stepgenSel" onchange="setStepGen()">
    <option value="timer">TIMER (ISR + GPIO toggle)</option>
    <option value="rmt">RMT (daha ipeksi)</option>
  </select>
  <div class="small">RMT seçilirse STEP sinyali daha stabil olur. RMT yoksa otomatik TIMER'a düşer.</div>

  <hr/>
  <label>Mod Seçimi</label>
  <div class="row">
    <button class="gray" style="flex:1" onclick="setMode('silent')">Sessiz (Stealth)</button>
    <button class="gray" style="flex:1" onclick="setMode('torque')">Tork (Spread)</button>
  </div>

  <hr/>
  <label>Akım (mA)</label>
  <div class="row">
    <div style="flex:1;min-width:200px">
      <input id="curInput" type="number" min="50" max="1200" step="10" value="350">
    </div>
    <div style="flex:1;min-width:200px">
      <button class="warn" onclick="applyCurrent()">Akımı Uygula</button>
    </div>
  </div>

  <hr/>
  <label>RPM Kontrol (1-120)</label>
  <div class="row">
    <div style="flex:1;min-width:180px">
      <label>RPM Yaz</label>
      <input id="rpmInput" type="number" min="1" max="120" step="0.1" value="28">
    </div>
    <div style="flex:1;min-width:180px">
      <label>RPM Slider</label>
      <input id="rpmSlider" type="range" min="1" max="120" value="28" oninput="rpmSliderChanged()">
    </div>
  </div>
  <div class="row" style="margin-top:10px">
    <button class="warn" style="flex:1" onclick="applyRpm()">RPM Kaydet</button>
  </div>

  <hr/>
  <div class="row">
    <button class="on" onclick="contOn()">SÜREKLİ: ON</button>
    <button class="off" onclick="contOff()">SÜREKLİ: OFF</button>
    <button class="mid" onclick="contToggle()">SÜREKLİ: TOGGLE</button>
  </div>

  <hr/>
  <label>Jog Hızı (ms aralık)</label>
  <input id="jogMs" type="number" min="1" max="50" value="2">
  <button class="warn" onclick="setJogSpeed()">Jog Hızı Kaydet</button>

  <div class="row" style="margin-top:8px">
    <button class="mid" style="flex:1"
      onpointerdown="jogStart(-1)" onpointerup="jogStop()" onpointerleave="jogStop()" onpointercancel="jogStop()">← SOL JOG</button>

    <button class="mid" style="flex:1"
      onpointerdown="jogStart(1)" onpointerup="jogStop()" onpointerleave="jogStop()" onpointercancel="jogStop()">SAĞ JOG →</button>
  </div>

  <hr/>
  <label>Home Hızı (step delay us)</label>
  <input id="homeUs" type="number" min="150" max="2000" value="500">
  <button class="warn" onclick="setHomeSpeed()">Home Hızı Kaydet</button>

  <div class="row" style="margin-top:8px">
    <button class="warn" style="flex:1" onclick="setHome()">HOME Kaydet</button>
    <button class="warn" style="flex:1" onclick="goHome()">HOME'a Git</button>
  </div>

  <hr/>
  <div class="kv">
    <div>Motor: <span id="motorState">-</span> <span class="badge" id="modeNow">-</span></div>
    <div>StepGen: <span id="stepgenNow">-</span> | RMTReady: <span id="rmtNow">-</span></div>
    <div>DriverMode: <span id="drvMode">-</span> | Akım: <span id="curNow">-</span> mA</div>
    <div>RPM: <span id="rpmNow">-</span> | interval(us): <span id="intervalNow">-</span></div>
    <div>Saat: <span id="timeNow">--:--</span> | Ay: <span id="moonNow">-</span></div>
    <div>Poz abs: <span id="absPos">-</span>° | rel: <span id="relPos">-</span>° | home: <span id="homeValid">-</span></div>
    <div>WiFi STA: <span id="staNow">-</span></div>
  </div>

  <p id="info" style="margin-top:12px"></p>
</div>

<div class="card">
  <h1>Mod RPM Ayarları</h1>
  <div class="row">
    <div style="flex:1;min-width:160px">
      <label>Yavaş RPM</label>
      <input id="rpmSlow" type="number" min="1" max="120" step="0.1" value="18">
    </div>
    <div style="flex:1;min-width:160px">
      <label>Orta RPM</label>
      <input id="rpmMed" type="number" min="1" max="120" step="0.1" value="23">
    </div>
    <div style="flex:1;min-width:160px">
      <label>Hızlı RPM</label>
      <input id="rpmFast" type="number" min="1" max="120" step="0.1" value="35">
    </div>
  </div>
  <button class="warn" style="margin-top:10px" onclick="saveModeRpms()">RPM Değerlerini Kaydet</button>
  <div class="small" id="modeMsg"></div>
</div>

<div class="card">
  <h1>LED Kontrol</h1>
  <div class="row">
    <button class="on" onclick="ledAllOn()">Tüm LED Aç</button>
    <button class="off" onclick="ledAllOff()">Tüm LED Kapat</button>
    <button class="mid" onclick="ledTest(1)">Test Pattern 1</button>
    <button class="mid" onclick="ledTest(2)">Test Pattern 2</button>
  </div>
  <div class="small" id="ledMsg"></div>
</div>

<div class="card">
  <h1>Fade Duration (ms)</h1>
  <label>Fade Duration (ms)</label>
  <input id="fadeMs" type="number" min="0" max="2000" step="10" value="224">
  <button class="warn" style="margin-top:10px" onclick="saveFadeMs()">Kaydet</button>
  <div class="small" id="fadeMsg"></div>
</div>

<div class="card">
  <h1>Vibrasyon Ayarı</h1>
  <label>Vibration Duration (ms)</label>
  <input id="vibDur" type="number" min="10" max="1000" step="10" value="100">
  <button class="warn" style="margin-top:10px" onclick="saveVibDur()">Kaydet</button>
  <div class="small" id="vibMsg"></div>
</div>

<div class="card">
  <h1>Zamanlayıcı / Çalışma Saatleri</h1>
  <div class="row">
    <div style="flex:1;min-width:200px">
      <label>Başlangıç</label>
      <input id="schedStart" type="time">
    </div>
    <div style="flex:1;min-width:200px">
      <label>Bitiş</label>
      <input id="schedEnd" type="time">
    </div>
  </div>
  <div class="row" style="margin-top:10px;">
    <button class="on" onclick="saveSchedule(true)">Zamanlayıcı Aç</button>
    <button class="off" onclick="saveSchedule(false)">Zamanlayıcı Kapat</button>
  </div>
  <div class="small" id="schedMsg"></div>
</div>

<script>
function info(t){ document.getElementById("info").innerText = t; }
function isEditing(el){ return el && (document.activeElement === el); }
function setValueIfNotEditing(el, value){ if(!el) return; if(isEditing(el)) return; el.value = value; }
function setText(id, txt){ const el = document.getElementById(id); if(el) el.innerText = txt; }

async function api(path, opts){ const r = await fetch(path, opts || {}); return await r.text(); }
async function apiJson(path){ const r = await fetch(path); return await r.json(); }

function setEnable(v){ api("/setEnable?v="+v).then(info).catch(()=>info("ERR")); }
function toggleDir(){ api("/toggleDir").then(info).catch(()=>info("ERR")); }

function rpmSliderChanged(){
  const s = document.getElementById("rpmSlider");
  const i = document.getElementById("rpmInput");
  setValueIfNotEditing(i, s.value);
}
document.addEventListener("input", (e)=>{
  if(e && e.target && e.target.id==="rpmInput"){
    const i = document.getElementById("rpmInput");
    const s = document.getElementById("rpmSlider");
    const v = parseFloat(i.value || 28);
    if(!isEditing(s)) s.value = String(Math.max(1, Math.min(120, Math.round(v))));
  }
});

function applyRpm(){
  const i = document.getElementById("rpmInput");
  const v = parseFloat(i.value || 28);
  api("/setRpm?v="+encodeURIComponent(v)).then(()=>info("RPM Kaydedildi: "+v)).catch(()=>info("ERR"));
}

function setJogSpeed(){
  const v = parseInt(document.getElementById("jogMs").value || 2);
  api("/setJogSpd?v="+encodeURIComponent(v)).then(info).catch(()=>info("ERR"));
}
function setHomeSpeed(){
  const v = parseInt(document.getElementById("homeUs").value || 500);
  api("/setHomeSpd?v="+encodeURIComponent(v)).then(info).catch(()=>info("ERR"));
}

let jogTimer = null;
function jogStart(dir){
  if(jogTimer) return;
  api("/jogStart?dir="+dir).catch(()=>{});
  jogTimer = setInterval(()=>{ api("/jogStart?dir="+dir).catch(()=>{}); }, 250);
}
function jogStop(){
  if(jogTimer){ clearInterval(jogTimer); jogTimer=null; }
  api("/jogStop").catch(()=>{});
}

function setHome(){ api("/setHome").then(info).catch(()=>info("ERR")); }
function goHome(){ api("/goHome").then(info).catch(()=>info("ERR")); }

function contOn(){ api("/contOn").then(info).catch(()=>info("ERR")); }
function contOff(){ api("/contOff").then(info).catch(()=>info("ERR")); }
function contToggle(){ api("/contToggle").then(info).catch(()=>info("ERR")); }

function applyCurrent(){
  const v = parseInt(document.getElementById("curInput").value || 350);
  api("/setCur?v="+encodeURIComponent(v)).then(info).catch(()=>info("ERR"));
}
function setMode(m){ api("/setMode?v="+encodeURIComponent(m)).then(info).catch(()=>info("ERR")); }

function setStepGen(){
  const sel = document.getElementById("stepgenSel").value;
  api("/setStepGen?v="+encodeURIComponent(sel)).then(info).catch(()=>info("ERR"));
}

async function saveModeRpms(){
  const slow = parseFloat(document.getElementById('rpmSlow').value || 18);
  const med = parseFloat(document.getElementById('rpmMed').value || 23);
  const fast = parseFloat(document.getElementById('rpmFast').value || 35);
  try{ const res = await api(`/adminSetModeRpm?slow=${encodeURIComponent(slow)}&med=${encodeURIComponent(med)}&fast=${encodeURIComponent(fast)}`); document.getElementById('modeMsg').innerText = res; }catch(e){ document.getElementById('modeMsg').innerText = 'Hata oluştu'; }
}

function ledAllOn(){ api('/ledAllOn').then(t=>document.getElementById('ledMsg').innerText=t).catch(()=>{}); }
function ledAllOff(){ api('/ledAllOff').then(t=>document.getElementById('ledMsg').innerText=t).catch(()=>{}); }
function ledTest(p){ api('/ledTest?pattern='+p).then(t=>document.getElementById('ledMsg').innerText=t).catch(()=>{}); }

async function saveVibDur(){
  const dur = parseInt(document.getElementById('vibDur').value || 100);
  const fd = new URLSearchParams();
  fd.append('dur', String(dur));
  try{ const res = await api('/setVibDur',{method:'POST',body:fd}); document.getElementById('vibMsg').innerText = res; }catch(e){ document.getElementById('vibMsg').innerText = 'Hata oluştu'; }
}

async function saveFadeMs(){
  const ms = parseInt(document.getElementById('fadeMs').value || 224);
  const fd = new URLSearchParams();
  fd.append('ms', String(ms));
  try{ const res = await api('/setFadeMs',{method:'POST',body:fd}); document.getElementById('fadeMsg').innerText = res; }catch(e){ document.getElementById('fadeMsg').innerText = 'Hata oluştu'; }
}

async function saveSchedule(en){
  const start = document.getElementById('schedStart').value;
  const end = document.getElementById('schedEnd').value;
  const fd = new URLSearchParams();
  fd.append('en', en ? '1':'0');
  fd.append('start', start);
  fd.append('end', end);
  try{ const res = await api('/saveSchedule',{method:'POST',body:fd}); document.getElementById('schedMsg').innerText = res; }catch(e){ document.getElementById('schedMsg').innerText = 'Hata oluştu'; }
}

async function refresh(){
  try{
    const st = await apiJson("/status");
    const mode = await apiJson("/getUserMode");
    const sched = await apiJson("/scheduleStatus");

    setText("motorState", st.motorEnabled ? "ON" : "OFF");
    setText("modeNow", st.continuous ? "SUREKLI" : (st.jog ? "JOG" : "HAZIR"));

    setText("stepgenNow", st.stepgen);
    setText("rmtNow", st.rmtReady ? "YES" : "NO");

    const sel = document.getElementById("stepgenSel");
    if(sel && document.activeElement !== sel){
      sel.value = (st.stepgen === "RMT") ? "rmt" : "timer";
    }

    setText("drvMode", st.spreadMode ? "SPREAD (TORK)" : "STEALTH (SESSIZ)");
    setText("curNow", String(st.current_mA));

    setText("rpmNow", Number(st.rpm).toFixed(1));
    setText("intervalNow", String(st.stepTicks));


    setText("timeNow", st.timeStr);
    setText("moonNow", st.moonName);

    setText("absPos", Number(st.absDeg).toFixed(1));
    setText("relPos", Number(st.relDeg).toFixed(1));
    setText("homeValid", st.homeValid ? "YES" : "NO");

    setText("staNow", st.staConnected ? "BAGLI" : "DEGIL");

    setValueIfNotEditing(document.getElementById("rpmInput"), Number(st.rpm).toFixed(1));
    setValueIfNotEditing(document.getElementById("rpmSlider"), String(Math.max(1, Math.min(120, Math.round(st.rpm)))));
    setValueIfNotEditing(document.getElementById("curInput"), String(st.current_mA));

    if (mode){
      setValueIfNotEditing(document.getElementById('rpmSlow'), mode.rpmSlow ? mode.rpmSlow : 18);
      setValueIfNotEditing(document.getElementById('rpmMed'), mode.rpmMed ? mode.rpmMed : 23);
      setValueIfNotEditing(document.getElementById('rpmFast'), mode.rpmFast ? mode.rpmFast : 35);
    }

    if (sched){
      if (sched.start && sched.end){
        setValueIfNotEditing(document.getElementById('schedStart'), sched.start);
        setValueIfNotEditing(document.getElementById('schedEnd'), sched.end);
      }
    }
    if (st.vibMs){
      setValueIfNotEditing(document.getElementById('vibDur'), st.vibMs);
    }
    if (st.fadeMs || st.fadeMs === 0){
      setValueIfNotEditing(document.getElementById('fadeMs'), st.fadeMs);
    }
  }catch(e){}
}

setInterval(refresh, 700);
refresh();
</script>
</body>
</html>
)rawliteral";

  server.send(200, "text/html", page);
}

// ================== MOTOR ENDPOINTS ==================
void handleSetEnableAjax() {
  bool en = (server.arg("v").toInt() == 1);

  if (en) {
    g_motorEnabled = true;
    digitalWrite(EN_PIN, LOW);
    applyDriverSettings();

    // RPM ticks hazır olsun
    if (g_stepAlarmTicks == 0) applyMotorRPM(g_lastRPM);

    vibrateOnce(g_vibDurationMs);
    server.send(200, "text/plain", "Motor ENABLE");
  } else {
    g_motorEnabled = false;
    g_continuousRun = false;
    g_jogDir = 0;
    g_goHome.active = false;
    stepgenStop();
    digitalWrite(EN_PIN, HIGH);
    vibrateOnce(g_vibDurationMs);
    server.send(200, "text/plain", "Motor DISABLE");
  }
}

void handleToggleDirAjax() {
  g_dirForward = !g_dirForward;
  digitalWrite(DIR_PIN, g_dirForward ? HIGH : LOW);
  vibrateOnce(g_vibDurationMs);
  server.send(200, "text/plain", g_dirForward ? "DIR=FWD" : "DIR=REV");
}

void handleSetRpmAjax() {
  float v = server.arg("v").toFloat();
  if (v < RPM_MIN) v = RPM_MIN;
  if (v > RPM_MAX) v = RPM_MAX;

  g_lastRPM = v;

  // RPM değişince ticks güncelle (running olsun olmasın)
  applyMotorRPM(g_lastRPM);

  vibrateOnce(g_vibDurationMs);
  server.send(200, "text/plain", "RPM OK");
}

void handleSetJogSpeedAjax() {
  int v = server.arg("v").toInt();
  if (v < 1) v = 1;
  if (v > 50) v = 50;
  g_jogIntervalMs = (uint16_t)v;
  vibrateOnce(g_vibDurationMs);
  server.send(200, "text/plain", "JOG SPEED OK");
}

void handleSetHomeSpeedAjax() {
  int v = server.arg("v").toInt();
  if (v < 150) v = 150;
  if (v > 2000) v = 2000;
  g_homeStepDelayUs = (uint16_t)v;
  vibrateOnce(g_vibDurationMs);
  server.send(200, "text/plain", "HOME SPEED OK");
}

void handleJogStart() {
  int dir = server.arg("dir").toInt(); // -1 / +1
  if (!g_motorEnabled) { server.send(200, "text/plain", "Motor OFF"); return; }

  enterJogMode();
  g_jogDir = (dir < 0) ? -1 : 1;
  g_lastJogMs = 0;
  digitalWrite(EN_PIN, LOW);
  vibrateOnce(g_vibDurationMs);
  server.send(200, "text/plain", "JOG START");
}

void handleJogStop() {
  g_jogDir = 0;
  vibrateOnce(g_vibDurationMs);
  server.send(200, "text/plain", "JOG STOP");
}

void handleSetHome() {
  if (!g_motorEnabled) { server.send(200, "text/plain", "Motor OFF"); return; }
  updateEncoder();
  g_homeDeg = g_as5600Deg;
  g_homeValid = true;
  saveHomeToPrefs();
  vibrateOnce(g_vibDurationMs);
  server.send(200, "text/plain", "HOME SAVED");
}

void handlePosJson() {
  updateEncoder();

  StaticJsonDocument<256> doc;
  doc["abs"] = g_as5600Deg;
  doc["rel"] = g_relDeg;
  doc["homeValid"] = g_homeValid;

  String out;
  serializeJson(doc, out);
  server.send(200, "application/json", out);
}

void handleGoHome() {
  if (!g_homeValid) { server.send(200, "text/plain", "HOME YOK"); return; }
  if (!g_motorEnabled) { server.send(200, "text/plain", "Motor OFF"); return; }
  if (!g_goHome.active) {
    goHomeStart();
    vibrateOnce(g_vibDurationMs);
    server.send(200, "text/plain", "HOME START");
  } else {
    server.send(200, "text/plain", "HOME BUSY");
  }
}

void handleContOn() {
  if (!g_motorEnabled) { server.send(200, "text/plain", "Motor OFF"); return; }
  startContinuous();
  vibrateOnce(g_vibDurationMs);
  server.send(200, "text/plain", "CONT ON");
}

void handleContOff() {
  stopContinuous();
  vibrateOnce(g_vibDurationMs);
  server.send(200, "text/plain", "CONT OFF");
}

void handleContToggle() {
  if (g_continuousRun) stopContinuous();
  else startContinuous();
  vibrateOnce(g_vibDurationMs);
  server.send(200, "text/plain", "CONT TOGGLE");
}

void handleSetCurrentAjax() {
  int v = server.arg("v").toInt();
  if (v < 50) v = 50;
  if (v > 1200) v = 1200;
  g_current_mA = (uint16_t)v;
  applyDriverSettings();
  vibrateOnce(g_vibDurationMs);
  server.send(200, "text/plain", "CURRENT OK");
}

void handleSetModeAjax() {
  String v = server.arg("v"); // silent / torque
  g_spreadMode = (v == "torque");
  applyDriverSettings();
  vibrateOnce(g_vibDurationMs);
  server.send(200, "text/plain", g_spreadMode ? "MODE=TORQUE" : "MODE=SILENT");
}

void handleSetStepGenAjax() {
  String v = server.arg("v"); // timer / rmt

  if (v == "rmt") {
    if (!g_rmtReady) {
      setStepGenMode(STEPGEN_TIMER);
      server.send(200, "text/plain", "RMT yok -> TIMER");
      return;
    }
    setStepGenMode(STEPGEN_RMT);
    vibrateOnce(g_vibDurationMs);
    server.send(200, "text/plain", "STEPGEN=RMT");
  } else {
    setStepGenMode(STEPGEN_TIMER);
    vibrateOnce(g_vibDurationMs);
    server.send(200, "text/plain", "STEPGEN=TIMER");
  }
}

// ================== USER MODE ENDPOINTS ==================
void handleSetUserMode() {
  String m = server.arg("m");
  g_selectedMode = parseMode(m);
  saveModePrefs();
  applySelectedMode(true);
  vibrateOnce(g_vibDurationMs);
  server.send(200, "text/plain", "MODE OK");
}

void handleGetUserMode() {
  StaticJsonDocument<256> doc;
  if (g_selectedMode == MODE_SLOW) doc["selected"] = "slow";
  else if (g_selectedMode == MODE_FAST) doc["selected"] = "fast";
  else doc["selected"] = "med";
  doc["selectedLabel"] = modeToLabel(g_selectedMode);
  doc["rpmSlow"] = g_modeRpmSlow;
  doc["rpmMed"] = g_modeRpmMed;
  doc["rpmFast"] = g_modeRpmFast;
  String out;
  serializeJson(doc, out);
  server.send(200, "application/json", out);
}

void handleAdminSetModeRpm() {
  float slow = server.arg("slow").toFloat();
  float med = server.arg("med").toFloat();
  float fast = server.arg("fast").toFloat();

  if (slow < RPM_MIN) slow = RPM_MIN;
  if (med < RPM_MIN) med = RPM_MIN;
  if (fast < RPM_MIN) fast = RPM_MIN;
  if (slow > RPM_MAX) slow = RPM_MAX;
  if (med > RPM_MAX) med = RPM_MAX;
  if (fast > RPM_MAX) fast = RPM_MAX;

  g_modeRpmSlow = slow;
  g_modeRpmMed = med;
  g_modeRpmFast = fast;
  saveModePrefs();
  applySelectedMode(true);

  vibrateOnce(g_vibDurationMs);
  server.send(200, "text/plain", "RPM degerleri kaydedildi");
}

// ================== SCHEDULE ENDPOINTS ==================
void handleSaveSchedule() {
  String enStr = server.arg("en");
  String startStr = server.arg("start");
  String endStr = server.arg("end");

  if (startStr.length() == 5 && startStr.charAt(2) == ':') {
    g_schedStartH = (uint8_t)startStr.substring(0, 2).toInt();
    g_schedStartM = (uint8_t)startStr.substring(3, 5).toInt();
  }
  if (endStr.length() == 5 && endStr.charAt(2) == ':') {
    g_schedEndH = (uint8_t)endStr.substring(0, 2).toInt();
    g_schedEndM = (uint8_t)endStr.substring(3, 5).toInt();
  }

  g_schedEnabled = (enStr == "1");
  saveSchedulePrefs();
  g_cycleRunning = false;
  g_cycleState = WORKING;
  g_cycleNextSwitchMs = 0;

  vibrateOnce(g_vibDurationMs);
  server.send(200, "text/plain", g_schedEnabled ? "Timer enabled" : "Timer disabled");
}

void handleScheduleStatus() {
  StaticJsonDocument<256> doc;
  doc["en"] = g_schedEnabled;
  char startBuf[6];
  char endBuf[6];
  snprintf(startBuf, sizeof(startBuf), "%02d:%02d", g_schedStartH, g_schedStartM);
  snprintf(endBuf, sizeof(endBuf), "%02d:%02d", g_schedEndH, g_schedEndM);
  doc["start"] = startBuf;
  doc["end"] = endBuf;
  doc["inWindow"] = g_schedEnabled ? isScheduleWindowActive() : false;
  String out;
  serializeJson(doc, out);
  server.send(200, "application/json", out);
}

// NEW
void handleSaveCycle() {
  int work = server.arg("workMin").toInt();
  int rest = server.arg("restMin").toInt();
  if (work < 1) work = 1;
  if (rest < 1) rest = 1;
  if (work > 1440) work = 1440;
  if (rest > 1440) rest = 1440;

  g_cycleWorkMin = (uint16_t)work;
  g_cycleRestMin = (uint16_t)rest;
  saveCyclePrefs();
  g_cycleRunning = false;
  g_cycleState = WORKING;
  g_cycleNextSwitchMs = 0;

  vibrateOnce(g_vibDurationMs);
  server.send(200, "text/plain", "Cycle saved");
}

// NEW
void handleCycleStatus() {
  StaticJsonDocument<256> doc;
  doc["workMin"] = g_cycleWorkMin;
  doc["restMin"] = g_cycleRestMin;
  doc["state"] = (g_cycleState == WORKING) ? "WORKING" : "RESTING";
  bool active = (g_manualOverride == OVERRIDE_NONE) && g_schedEnabled && isScheduleWindowActive();
  doc["active"] = active;
  doc["nextMsRemaining"] = (g_cycleNextSwitchMs > millis()) ? (g_cycleNextSwitchMs - millis()) : 0;
  String out;
  serializeJson(doc, out);
  server.send(200, "application/json", out);
}

// NEW
void handleOverride() {
  String mode = server.arg("m");
  if (mode == "cont") {
    g_manualOverride = FORCE_CONTINUOUS;
  } else if (mode == "stop") {
    g_manualOverride = FORCE_STOP;
  } else {
    g_manualOverride = OVERRIDE_NONE;
  }
  g_cycleRunning = false;
  g_cycleState = WORKING;
  g_cycleNextSwitchMs = 0;
  vibrateOnce(g_vibDurationMs);
  server.send(200, "text/plain", "OK");
}

void handleSetVibDuration() {
  uint16_t v = (uint16_t)server.arg("dur").toInt();
  if (v < 10) v = 10;
  if (v > 1000) v = 1000;
  g_vibDurationMs = v;
  saveVibPrefs();
  vibrateOnce(g_vibDurationMs);
  server.send(200, "text/plain", "Vibrasyon suresi kaydedildi");
}

void handleSetFadeMs() {
  int v = server.arg("ms").toInt();
  if (v < 0) v = 0;
  if (v > 2000) v = 2000;
  g_fadeMs = (uint16_t)v;
  saveFadePrefs();
  vibrateOnce(g_vibDurationMs);
  server.send(200, "text/plain", "Fade suresi kaydedildi");
}

// ================== LED ENDPOINTS ==================
void handleLedAllOff() {
  for (int ch = 0; ch < (TLC_NUM_DRIVERS * 24); ch++) tlcLedOff(ch);
  tlc.write();
  vibrateOnce(g_vibDurationMs);
  server.send(200, "text/plain", "LED kapatildi");
}

void handleLedAllOn() {
  for (int ch = 0; ch < (TLC_NUM_DRIVERS * 24); ch++) tlcLedOn(ch);
  tlc.write();
  vibrateOnce(g_vibDurationMs);
  server.send(200, "text/plain", "LED acildi");
}

void handleLedTest() {
  int pattern = server.arg("pattern").toInt();
  for (int ch = 0; ch < (TLC_NUM_DRIVERS * 24); ch++) tlcLedOff(ch);
  if (pattern == 2) {
    for (int ch = 1; ch < (TLC_NUM_DRIVERS * 24); ch += 2) tlcLedOn(ch);
  } else {
    for (int ch = 0; ch < (TLC_NUM_DRIVERS * 24); ch += 2) tlcLedOn(ch);
  }
  tlc.write();
  vibrateOnce(g_vibDurationMs);
  server.send(200, "text/plain", "LED test uygulanildi");
}

// ================== STATUS JSON ==================
void handleStatusJson() {
  // saat
  if (rtcEnsureReady()) {
    DateTime now = rtc.now();
    char buf[6];
    snprintf(buf, sizeof(buf), "%02d:%02d", now.hour(), now.minute());
    g_timeStr = String(buf);
    static const char* months[12] = {"JAN","FEB","MAR","APR","MAY","JUN","JUL","AUG","SEP","OCT","NOV","DEC"};
    static const char* days[7] = {"SUN","MON","TUE","WED","THU","FRI","SAT"};
    char dateBuf[24];
    snprintf(dateBuf, sizeof(dateBuf), "%02d %s %04d • %s", now.day(), months[now.month() - 1], now.year(), days[now.dayOfTheWeek()]);
    g_dateStr = String(dateBuf);
    g_dayStr = String(days[now.dayOfTheWeek()]);
  } else {
    g_timeStr = "--:--";
    g_dateStr = "-- --- ---- • ---";
    g_dayStr = "---";
  }

  // encoder
  updateEncoder();

  // rpm
  float rpmNow = 0.0f;
  if (g_motorEnabled && g_continuousRun && g_stepAlarmTicks > 0) rpmNow = 9375.0f / (float)g_stepAlarmTicks;
  else rpmNow = g_lastRPM;

  // moon
  const char* moonN = "NA";
  if (rtcEnsureReady()) {
    DateTime now = rtc.now();
    moonN = moonName8(computeMoonIndexReal8(now));
  }

  const char* stepgenStr = (g_stepGenMode == STEPGEN_RMT) ? "RMT" : "TIMER";

  StaticJsonDocument<512> doc;
  doc["motorEnabled"] = g_motorEnabled;
  doc["continuous"]   = g_continuousRun;
  doc["jog"]          = g_inJogMode;

  doc["spreadMode"]   = g_spreadMode;
  doc["current_mA"]   = (int)g_current_mA;

  doc["rpm"]          = rpmNow;
  doc["stepTicks"]    = (uint32_t)g_stepAlarmTicks;

  doc["timeStr"]      = g_timeStr;
  doc["dateStr"]      = g_dateStr;
  doc["dayStr"]       = g_dayStr;
  doc["moonName"]     = moonN;

  doc["absDeg"]       = g_as5600Deg;
  doc["relDeg"]       = g_relDeg;
  doc["homeValid"]    = g_homeValid;

  doc["staConnected"] = sta_connected;
  doc["staIP"]        = sta_connected ? WiFi.localIP().toString() : "";

  doc["schedEnabled"] = g_schedEnabled;
  doc["schedInWindow"] = g_schedEnabled ? isScheduleWindowActive() : false;
  doc["cycleWorkMin"] = g_cycleWorkMin;
  doc["cycleRestMin"] = g_cycleRestMin;
  doc["cycleState"] = (g_cycleState == WORKING) ? "WORKING" : "RESTING";
  doc["manualOverride"] = (g_manualOverride == FORCE_CONTINUOUS) ? "CONT"
                          : (g_manualOverride == FORCE_STOP) ? "STOP"
                          : "TIMER";
  doc["cycleNextMs"] = (g_cycleNextSwitchMs > millis()) ? (g_cycleNextSwitchMs - millis()) : 0;
  doc["vibMs"]        = g_vibDurationMs;
  doc["fadeMs"]       = g_fadeMs;

  doc["stepgen"]      = stepgenStr;
  doc["rmtReady"]     = g_rmtReady;

  doc["goHomeActive"] = g_goHome.active;
  doc["tempC"]        = g_tempC;
  doc["humPct"]       = g_humPct;

  String out;
  serializeJson(doc, out);
  server.send(200, "application/json", out);
}

// ================== SETUP / LOOP ==================
void setup() {
  // GPIO
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  pinMode(EN_PIN, OUTPUT);

  digitalWrite(STEP_PIN, LOW);
  digitalWrite(DIR_PIN, HIGH);
  digitalWrite(EN_PIN, HIGH); // başlangıçta disable

  // ✅ STEP_MASK burada GARANTİ
  STEP_MASK = (1UL << STEP_PIN);

  pinMode(TOUCH_PIN, INPUT_PULLUP);
  pinMode(VIB_PIN, OUTPUT);
  digitalWrite(VIB_PIN, LOW);

  // Serial
  Serial.begin(115200);

  // UART (TMC2209)
  SERIAL_PORT.begin(115200, SERIAL_8N1, TMC_RX_PIN, TMC_TX_PIN);

  // I2C
  Wire.begin(SDA_PIN, SCL_PIN);

  // RTC
  rtc_ok = rtc.begin();
  if (!rtc_ok) Serial.println("RTC bulunamadi!");

  // Prefs
  prefs.begin("boot", false);
  prefs.end();
  loadHomeFromPrefs();
  loadModePrefs();
  loadSchedulePrefs();
  loadCyclePrefs();
  loadVibPrefs();
  loadFadePrefs();
  loadSecurityPrefs();

  // DHT
  dht.begin();

  // TLC
  tlcInit();
  forceLedRefresh();
  tlcUpdateFromRTC_NoFlicker();

  // Display
  gfx.init();
  gfx.setRotation(0);
  drawStaticLayout();
  drawStatusScreen();

  // TMC2209 init
  driver.begin();
  driver.toff(5);
  driver.blank_time(24);
  driver.microsteps(16);
  applyDriverSettings();

  // ✅ STEPGEN init
  stepgenInit();

  // Default stepgen (istersen default RMT yaparız)
  g_stepGenMode = STEPGEN_TIMER;
  if (g_rmtReady) {
    setStepGenMode(STEPGEN_RMT);
  } else {
    setStepGenMode(STEPGEN_TIMER);
  }

  g_motorEnabled = true;
  digitalWrite(EN_PIN, LOW);
  applyDriverSettings();
  g_lastRPM = 23.0f;
  applyMotorRPM(g_lastRPM);
  startContinuous();

  // WiFi + Web
  wifiInit();
  setupWebServer();

  g_bootMs = millis();

  Serial.println("OK: Sistem basladi (STEPGEN ready)");
}

void loop() {
  server.handleClient();

  // DHT okuma (2sn)
  if (millis() - lastDhtReadMs >= DHT_READ_INTERVAL_MS) {
    lastDhtReadMs = millis();
    float t = dht.readTemperature();
    float h = dht.readHumidity();
    if (!isnan(t)) g_tempC = t;
    if (!isnan(h)) g_humPct = h;
  }

  // Touch: basınca kısa titreşim
  bool touchNow = digitalRead(TOUCH_PIN);
  if (touchNow != lastTouchState && (millis() - lastTouchChangeMs) > TOUCH_DEBOUNCE_MS) {
    lastTouchChangeMs = millis();
    lastTouchState = touchNow;
  }

  vibrateService();

  // Jog step (manuel)
  if (g_inJogMode && g_motorEnabled && g_jogDir != 0) {
    if (millis() - g_lastJogMs >= g_jogIntervalMs) {
      g_lastJogMs = millis();

      bool dirLow = (g_jogDir < 0);
      digitalWrite(DIR_PIN, dirLow ? LOW : HIGH);

      GPIO.out_w1ts = STEP_MASK;
      delayMicroseconds(200);
      GPIO.out_w1tc = STEP_MASK;
    }
  }

  // go home service
  goHomeService();

  // ✅ RMT servis (akışkanlık)
  rmtService();

  // LED update
  tlcUpdateFromRTC_NoFlicker();

  // UI update
  static uint32_t lastUi = 0;
  if (millis() - lastUi > 400) {
    lastUi = millis();
    drawStatusScreen();
  }

  // WiFi retry non-blocking
  wifiService();

  // RTC sync (6 saat)
  if (sta_connected && rtcEnsureReady() && (millis() - lastRTCSync) > RTC_SYNC_INTERVAL) {
    syncRTCFromNTP();
  }

  // Boot sonrası mod uygula (başlangıç davranışını bozma)
  if (!g_modeAppliedAfterBoot && (millis() - g_bootMs) > 3000) {
    applySelectedMode(false);
    g_modeAppliedAfterBoot = true;
  }

  // NEW: Cycle timer kontrolü
  cycleService();

  delayMicroseconds(1000);
}
