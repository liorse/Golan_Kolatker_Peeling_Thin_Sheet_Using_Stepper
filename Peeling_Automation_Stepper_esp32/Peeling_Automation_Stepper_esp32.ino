// =============================================================================
// Project   : Peeling Thin Sheet Using Stepper Motor — ESP32 Controller
// File      : Peeling_Automation_Stepper_esp32.ino
// Author    : Lior Segev
// Version   : 4.6.0-esp32
// Date      : November 25, 2026
// =============================================================================
//
// OVERVIEW
// --------
// Firmware for a stepper-motor-driven thin-sheet peeling instrument.
// Controls a NEMA 17 via DM542T driver on a Wemos D1 R32 (ESP32)
// with a 2.8″ 240×320 ST7789 display and 4 external buttons.
//
// HARDWARE
// --------
//   • Wemos D1 R32 (ESP32 dual-core)
//   • NEMA 17 stepper motor (0.4 A rated)
//   • DM542T (V4.0) stepper driver — active-low ENA-
//       – t1: ENA→first PUL ≥ 200 ms (firmware uses 500 ms delay)
//       – t2: DIR stable before PUL ≥ 5 µs (setDirectionPin 40 µs)
//   • Microswitches: X = home end, Y = far end
//   • 2.8″ ST7789 240×320 TFT display (SPI/VSPI; RST → GPIO 2)
//   • 4 external push-buttons: A (start/stop), B (settings/home), X (increment/CAL), Y (decrement)
//
// PIN ASSIGNMENT
// ---------------
//   GPIO 26  — ENA+ (active-high; ENA- tied to GND)
//   GPIO 25  — DIR+ (DIR- tied to GND)
//   GPIO 27  — PUL+ (PUL- tied to GND)
//   GPIO  4  — BTN_A  (UI: start/stop; settings: navigate up)
//   GPIO 33  — BTN_B  (UI: settings/home; settings: navigate down / exit+save)
//   GPIO 14  — BTN_X  (UI: settings: increment/CAL trigger; no-op outside settings)
//   GPIO 12  — BTN_Y  (UI: settings: decrement; no-op outside settings)
//   GPIO 15  — LIMIT_SW_X (home/X limit switch, active-low)
//   GPIO 13  — LIMIT_SW_Y (far/Y limit switch, active-low, INPUT_PULLUP)
//   GPIO  2  — TFT_RST
//   GPIO 17  — TFT_DC
//   GPIO  5  — TFT_CS
//   GPIO 18  — SPI SCK  (VSPI default, shared with MAX31856)
//   GPIO 23  — SPI MOSI (VSPI default, shared with MAX31856)
//   GPIO 19  — SPI MISO (VSPI default; MAX31856 SDO)
//   GPIO 16  — TFT_BL
//   GPIO 21  — MAX31856 CS  (thermocouple amplifier)
//   GPIO 22  — MAX31856 DRDY (data-ready; LOW when conversion complete)
//   GPIO 32  — HEATER_PIN (LEDC auto-ch, 1 kHz PWM → N-channel MOSFET gate)
//
// UNIT CONVERSION
// ---------------
//   d = 2 × L × cos(θ/2)  →  L = d / (2 × cos(θ/2))
//   d (motor)    = steps × (1500 / steps_per_rev) µm
//   L (peel)     = steps × (1500 / steps_per_rev) / (2 × cos(θ/2))
//   speed_µm_s   = steps/s × (1500 / steps_per_rev) / (2 × cos(θ/2))
//
// STATE MACHINE
// -------------
//   IDLE → [A, dist_xa>0] → MOVING_TO_START → [arrival+100ms] → PEELING
//   IDLE → [A, dist_xa=0] → show warning "RUN CAL FIRST"
//   IDLE → [B, pos=0]     → SETTINGS  (B navigates down: speed→profile→angle→start→CAL→temp→wait→IDLE+save)
//   IDLE → [B, pos>0]     → HOMING
//   PEELING → [A or LIMIT_SW] → IDLE
//   HOMING  → [LIMIT_SW]      → IDLE (pos := 0)
//   SETTINGS/CAL field → [X] → CAL_HOMING → CAL_RUNNING → IDLE (saves dist_xa)
//   Any moving state → [A]   → IDLE (abort)
//   SETTINGS: A=up, B=down/exit+save, X=+/CAL, Y=-
//   PEELING → [waypoint, WAIT TEMP on, temp off by >2 °C] → WAITING_FOR_TEMP → PEELING
//
// SPEED / TEMPERATURE PROFILE
// ---------------------------
//   Up to 32 waypoints {position µm from home, speed µm/s, heater °C or NAN}.
//   From each waypoint on, the peel runs at that speed (step change, no ramp)
//   and, if set, at that heater setpoint. SPD / TEMP apply before the first one.
//   Edited in SETTINGS → PROFILE; stored in EEPROM with the other settings.
//
// SERIAL INTERFACE  (115200 baud)
// --------------------------------
//   Commands: 'm'<int32> move to step pos, 's' stop, 'v'<int> set Hz,
//             'h'<0-255> set heater duty, 'b'<A|B|X|Y><1|0> virtual button press/release
//   Heartbeat every 100 ms: JSON with state, position, speed, temperatures, heater,
//     WiFi/WebSocket info, and all settings (see sendWsJson() for full field list)
// =============================================================================

#include <FastAccelStepper.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <Adafruit_MAX31856.h>
#include <SPI.h>
#include <EEPROM.h>
#include <math.h>
#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <ESPmDNS.h>
#include "wifi_credentials.h"

#define ST77XX_ORANGE 0xFD20   // RGB565 ≈ (255, 165, 0)

// ---- Stepper driver pins ----------------------------------------------------
#define enablePinStepper  26
#define dirPinStepper     25
#define stepPinStepper    27

// ---- Display pins -----------------------------------------------------------
#define TFT_CS    5
#define TFT_DC   17
#define TFT_RST   2
#define TFT_BL   16

// ---- Button pins (active-low, INPUT_PULLUP) ---------------------------------
#define BTN_A    4   // UI: start / stop; in settings: navigate up
#define BTN_B   33   // UI: settings / home; in settings: navigate down / exit+save
#define BTN_X   14   // UI: in settings: increment (+) or trigger CAL; no-op outside settings
#define BTN_Y   12   // UI: in settings: decrement (−); no-op outside settings  GPIO12: strapping pin — WROOM pull-down holds it LOW at boot (safe)
#define LIMIT_SW_X 15  // home/X limit switch (active-low, INPUT_PULLUP)
#define LIMIT_SW_Y 13  // far/Y  limit switch (active-low, INPUT_PULLUP)

// ---- MAX31856 thermocouple amplifier (VSPI shared with display) ---------------
#define MAX_CS    21
#define MAX_DRDY  22

// ---- Heater MOSFET (LEDC, 1 kHz, 8-bit) ------------------------------------
#define HEATER_PIN  32

// ---- Display geometry -------------------------------------------------------
#define SCREEN_W   320
#define SCREEN_H   240
#define X_OFF        0
#define LEFT_W     200   // stepper UI column width (px)
#define TCOL_X     201   // temperature bar column start (1 px gap = vertical divider)

// Temperature bar geometry (right column)
#define TBAR_X     209   // bar left edge (centered with size-2 label in right column)
#define TBAR_W      40   // bar width in px
#define TBAR_TOP    46   // top of bar = 120 °C
#define TBAR_BOT   220   // bottom of bar = 0 °C
#define TBAR_H     (TBAR_BOT - TBAR_TOP)   // 174 px

#define BTN_W       52
#define BTN_H       28
#define BTN_LEFT_X   3
#define BTN_RIGHT_X (LEFT_W - BTN_W - 3)   // = 145; both button pairs stay in left column
#define BTN_TOP_Y    3
#define BTN_BOT_Y   (SCREEN_H - BTN_H - 3)

#define DIV_TOP_Y   33
#define DIV_BOT_Y  207

// Content y positions (run screen)
#define STATE_Y    36   // textSize 2 (16 px) → ends 52
#define POS_Y      56   //                    → ends 72
#define SETSPD_Y   76   //                    → ends 92
#define RUNSPD_Y   96   //                    → ends 112
#define ANGLE_Y   116   //                    → ends 132
#define TOEND_Y   136   //                    → ends 152
#define PEELT_Y   156   //                    → ends 172 (unused since PLT was removed)
#define BAR_X       20
#define BAR_Y     178   // 12 px bar → ends 190; bottom divider at 207
#define BAR_W     168   // shortened to stay in left column (20 + 168 = 188 < 200)
#define BAR_H      12
// TEMP_Y removed — temperature is shown in the right-column bar

// ---- Physical constants -----------------------------------------------------
// 1 full motor revolution = 1.5 mm linear travel.
// Step size = 1500 / steps_per_rev µm  (runtime variable: microns_per_step).
// Homing, CAL and move-to-start run at travelSpeedHz() (TRAVEL_SPEED_UM_S = 3 mm/s at motor).

// ---- FastAccelStepper -------------------------------------------------------
FastAccelStepperEngine engine = FastAccelStepperEngine();
FastAccelStepper       *stepper = NULL;

// ---- Display ----------------------------------------------------------------
Adafruit_ST7789 tft = Adafruit_ST7789(&SPI, TFT_CS, TFT_DC, TFT_RST);

// ---- Thermocouple -----------------------------------------------------------
Adafruit_MAX31856 thermo(MAX_CS);   // hardware VSPI; DRDY read via digitalRead(MAX_DRDY)
float         lastTempC      = NAN; // NAN until first valid reading
constexpr unsigned long TC_TIMEOUT_MS = 1000;
constexpr unsigned long TC_RESET_MS = 2000;
constexpr unsigned long TC_RETRY_MS = 3000;
constexpr unsigned long TC_POLL_MS = 25;
constexpr float HEATER_LIMIT_C = 120.0f;
unsigned long lastValidTempMs = 0;
uint8_t tcFault = 0;                    // raw MAX31856 status, independent of DRDY
const char *tcStatus = "INIT";          // short enough for the TFT bar
bool tcInitialized = false;

// ---- Heater state -----------------------------------------------------------
uint8_t heaterDuty = 0;            // current LEDC duty (0–255); updated by 'h' serial command

// ---- Temperature controller state ------------------------------------------
float tempSetpoint       = 50.0f;  // target °C (0–120)
bool  tempControlActive  = false;  // PID loop enabled (control loop deferred to next step)
bool  waitForTemp        = false;  // hold peel until temp reaches setpoint
bool  tempCtrlAutoEnabled = false; // true when GO auto-enabled temp control (so we auto-disable on end)
float kp                 = 60.0f;  // proportional gain
float ki                 =  0.15f; // integral gain
float kd                 = 900.0f; // derivative gain

// ---- PID runtime state (reset on activation) --------------------------------
#define PID_BAND  4.0f             // °C — bang-bang outside, PID inside
float         pidIntegral      = 0.0f;
float         pidLastError     = 0.0f;
float         pidFilteredDeriv = 0.0f;
unsigned long lastPidRunMs     = 0;    // 0 = first tick, skip computation

enum TempField { TFIELD_BACK, TFIELD_SETPOINT, TFIELD_KP, TFIELD_KI, TFIELD_KD, TFIELD_STARTSTOP };

bool      inTempSubMenu    = false;
TempField tempField        = TFIELD_BACK;
int       prevTempFieldIdx = -1;   // -1 = first draw needed in temp sub-menu

// ---- Persistent storage -----------------------------------------------------
#define EEPROM_MAGIC     0x50454C37u   // "PEL7" — speed/temperature profile added
#define EEPROM_MAGIC_V6  0x50454C36u   // "PEL6" — previous layout; its block is read into SettingsCore
#define EEPROM_ADDR   0
#define EEPROM_SIZE   512

#define MAX_WAYPOINTS 32

struct Waypoint {
  float pos_um;       // peel position measured from home (same scale as POS)
  float speed_um_s;   // peel speed from this position on
  float temp_c;       // heater setpoint from this position on; NAN = no change
};

// Layout must stay identical to the PEL6 SavedSettings so old blocks migrate.
struct SettingsCore {
  uint32_t magic;
  int      angle_deg;
  float    speed_um_s;
  float    start_pos_um;
  int32_t  dist_xa_steps;
  float    tempSetpoint;
  float    kp;
  float    ki;
  float    kd;
  bool     tempControlActive;
  bool     waitForTemp;
};

struct SavedSettings {
  SettingsCore core;
  bool         profileEnabled;
  uint8_t      wpCount;
  Waypoint     waypoints[MAX_WAYPOINTS];
};
static_assert(sizeof(SavedSettings) <= EEPROM_SIZE, "SavedSettings exceeds EEPROM_SIZE");

// ---- Application state ------------------------------------------------------
enum AppState {
  IDLE,
  MOVING,            // serial-commanded move (no auto-peel)
  MOVING_TO_START,   // button-triggered: moves to start_pos, then auto-peels
  WAITING_FOR_TEMP,  // motor at start pos, waiting for temperature to reach setpoint
  PEELING,
  PAUSED,            // mid-peel stop: A=CONT resumes, B=HOME discards
  HOMING,
  SETTINGS,
  CAL_HOMING,
  CAL_RUNNING
};
AppState appState = IDLE;

enum SettingsField { FIELD_SPEED, FIELD_PROFILE, FIELD_ANGLE, FIELD_START, FIELD_CAL, FIELD_TEMP, FIELD_WAIT_TEMP, FIELD_COUNT };
int settingsTop = 0;   // first settings field shown in the 6-row window
SettingsField settingsField = FIELD_SPEED;

// ---- User-configurable values -----------------------------------------------
const int steps_per_rev  = 12800;      // 1/64 microstepping (200 × 64) — must match DM542T DIP switches
float   microns_per_step = 1500.0f / steps_per_rev;  // 0.1171875 µm/step
int     angle_deg      = 30;
float   speed_um_s     = 1.0f;
float   start_pos_um   = 0.0f;
int32_t dist_xa_steps  = 0;          // calibrated X→A distance in steps (0 = uncalibrated)

// ---- Speed / temperature profile --------------------------------------------
Waypoint waypoints[MAX_WAYPOINTS];
uint8_t  wpCount          = 0;
bool     profileEnabled   = false;
uint16_t wpRev            = 0;          // bumped on every profile edit → web clients get the new list
bool     wpDeleteMark[MAX_WAYPOINTS] = {};  // marked in the sub-menu, removed on exit
int      nextWp           = 0;          // index of the next waypoint ahead of the motor
int32_t  nextWpSteps      = INT32_MAX;
float    baseTempSetpoint = 0.0f;       // TEMP setpoint before the run; restored when it ends
bool     profileRunActive = false;

enum ProfileRowKind { PROW_BACK, PROW_ENABLE, PROW_POS, PROW_SPEED, PROW_TEMP, PROW_ADD };
bool inProfileSubMenu = false;
int  profileRow       = 0;    // 0 BACK, 1 ON/OFF, then POS/SPEED/TEMP per waypoint, last ADD
int  profileTop       = 0;    // first row shown in the 6-row window
int  prevProfileRow   = -1;   // -1 = first draw needed in profile sub-menu

// ---- Motor state ------------------------------------------------------------
bool motorEnabled = false;

// ---- Peel sequencing --------------------------------------------------------
unsigned long startPeelAt   = 0;   // millis() target for MOVING_TO_START→PEELING (0=not armed)
unsigned long peel_start_ms = 0;

// ---- Button tracking --------------------------------------------------------
#define IDX_A 0
#define IDX_B 1
#define IDX_X 2
#define IDX_Y 3

bool          btnDown[4]      = {};
unsigned long btnPressAt[4]   = {};
bool          btnLongFired[4] = {};
unsigned long btnRepeatAt[4]  = {};

const unsigned long LONG_PRESS_MS = 500;
const unsigned long REPEAT_MS     = 100;

// ---- Limit switch edge detection (for safety abort in moving states) --------
bool          limitXPrev     = false;
bool          limitYPrev     = false;
bool          hasHomed       = false;
unsigned long limitXStableAt = 0;
unsigned long limitYStableAt = 0;
const unsigned long LIMIT_DEBOUNCE_MS = 20;

// ---- Warning overlay --------------------------------------------------------
unsigned long warningUntil = 0;

// ---- Periodic update --------------------------------------------------------
unsigned long previousMillis = 0;
const unsigned long HEARTBEAT_MS = 100;

// ---- WiFi / WebSocket -------------------------------------------------------
AsyncWebServer  webServer(80);
AsyncWebSocket  ws("/ws");
static portMUX_TYPE wsMux        = portMUX_INITIALIZER_UNLOCKED;
volatile bool   virtualBtn[4]    = {};   // written by WS callback (core 0), read by loop() (core 1)
char            wifiIpStr[40]    = "WiFi: connecting";
static bool     serverStarted    = false;
static unsigned long wifiStartMs = 0;
static int      prevRssiBars     = -1;   // tracks last drawn WiFi icon level
// Last STA disconnect (written by the WiFi event task, read by loop()) — for diagnosing
// failed connections: reason = wifi_err_reason_t (201 = AP not found, 15/204 = bad password,
// 2/202/203 = auth/assoc rejected), rssi = AP signal at the failed attempt (0 = AP not seen)
volatile uint8_t wifiDiscReason  = 0;
volatile int8_t  wifiDiscRssi    = 0;
volatile uint32_t wifiDiscCount  = 0;
static int      prevClientCount  = -1;   // tracks last drawn WebSocket client count
static bool     ipStripDirty    = true;  // forces IP strip redraw after updateButtons()
static bool     runScreenDirty  = false; // forces full run-screen redraw after settings exit

// ESPAsyncWebServer (mathieucarbou ≥ 3.3.x) is thread-safe: ws.textAll() and
// webServer.begin() may be called directly from loop() on core 1.
void onWsEvent(AsyncWebSocket *, AsyncWebSocketClient *, AwsEventType, void *, uint8_t *, size_t);  // forward decl


// ---- Screen mode tracking (for clean transitions) ---------------------------
bool inSettingsScreen     = false;
bool settingsDirty        = true;
bool justEnteredSettings  = false;
int  prevSettingsFieldIdx = -1;   // -1 = first draw needed


// =============================================================================
// Unit conversion
// =============================================================================
// Travel speed for homing, calibration and the move to the start position —
// linear travel at the motor (lead screw), independent of the peel angle
const float TRAVEL_SPEED_UM_S = 3000.0f;
int travelSpeedHz() {
  int hz = (int)(TRAVEL_SPEED_UM_S / microns_per_step);   // 25600 Hz at 1/64
  return hz < 1 ? 1 : hz;
}

float stepToUmFactor() {
  return 1.0f / (2.0f * cosf((float)angle_deg * (float)M_PI / 360.0f));
}

float stepsToUm(int32_t steps) {
  return (float)steps * microns_per_step * stepToUmFactor();
}

int32_t umToSteps(float um) {
  float d = microns_per_step * stepToUmFactor();
  if (d < 1e-4f) d = 1e-4f;
  return (int32_t)(um / d);
}

uint32_t speedUmToMilliHz(float um_s) {
  float d = microns_per_step * stepToUmFactor();
  if (d < 1e-4f) d = 1e-4f;
  uint32_t mhz = (uint32_t)(um_s / d * 1000.0f);
  return mhz < 1 ? 1 : mhz;
}


// =============================================================================
// Speed / temperature profile
// =============================================================================
bool profileActive() { return profileEnabled && wpCount > 0; }

int32_t wpSteps(int i) { return umToSteps(waypoints[i].pos_um); }

bool profileHasTemp() {
  for (int i = 0; i < wpCount; i++) if (!isnan(waypoints[i].temp_c)) return true;
  return false;
}

// Speed in effect at a motor position: the last waypoint at or before it, else SPD.
float speedAtSteps(int32_t steps) {
  float v = speed_um_s, best = -1.0f;
  if (!profileActive()) return v;
  for (int i = 0; i < wpCount; i++) {
    if (wpSteps(i) <= steps && waypoints[i].pos_um >= best) {
      best = waypoints[i].pos_um;
      v    = waypoints[i].speed_um_s;
    }
  }
  return v;
}

// Heater setpoint in effect at a motor position: the last waypoint with a temperature, else base.
float tempAtSteps(int32_t steps, float base) {
  float t = base, best = -1.0f;
  if (!profileActive()) return t;
  for (int i = 0; i < wpCount; i++) {
    if (!isnan(waypoints[i].temp_c) && wpSteps(i) <= steps && waypoints[i].pos_um >= best) {
      best = waypoints[i].pos_um;
      t    = waypoints[i].temp_c;
    }
  }
  return t;
}

// 0 = before the first waypoint (SPD), n = after waypoint n
int segmentAtSteps(int32_t steps) {
  int k = 0;
  if (profileActive()) for (int i = 0; i < wpCount; i++) if (wpSteps(i) <= steps) k++;
  return k;
}

// Time left for the whole peel, summed over the remaining segments (list is sorted).
float timeToEndS(int32_t steps) {
  if (steps >= dist_xa_steps) return 0.0f;
  float p   = stepsToUm(steps);
  float end = stepsToUm(dist_xa_steps);
  float v   = speedAtSteps(steps);
  float t   = 0.0f;
  if (profileActive()) {
    for (int i = 0; i < wpCount; i++) {
      if (wpSteps(i) <= steps) continue;
      float wp = waypoints[i].pos_um;
      if (wp >= end) break;
      t += (wp - p) / v;
      p  = wp;
      v  = waypoints[i].speed_um_s;
    }
  }
  return t + (end - p) / v;
}

void armNextWaypoint(int32_t steps) {
  nextWp = profileActive() ? 0 : wpCount;
  while (nextWp < wpCount && wpSteps(nextWp) <= steps) nextWp++;
  nextWpSteps = (nextWp < wpCount) ? wpSteps(nextWp) : INT32_MAX;
}

void endProfileRun() {
  if (profileRunActive) {
    tempSetpoint     = baseTempSetpoint;
    profileRunActive = false;
  }
}

// Drop waypoints marked for deletion and sort the rest by position.
void compactProfile() {
  int n = 0;
  for (int i = 0; i < wpCount; i++) {
    if (!wpDeleteMark[i]) waypoints[n++] = waypoints[i];
    wpDeleteMark[i] = false;
  }
  wpCount = n;
  for (int i = 1; i < wpCount; i++) {
    Waypoint w = waypoints[i];
    int j = i - 1;
    while (j >= 0 && waypoints[j].pos_um > w.pos_um) { waypoints[j + 1] = waypoints[j]; j--; }
    waypoints[j + 1] = w;
  }
  wpRev++;
}


// =============================================================================
// EEPROM persistence
// =============================================================================
void loadPrefs() {
  EEPROM.begin(EEPROM_SIZE);
  SavedSettings s;
  EEPROM.get(EEPROM_ADDR, s);
  if (s.core.magic != EEPROM_MAGIC && s.core.magic != EEPROM_MAGIC_V6) return;
  angle_deg          = s.core.angle_deg;
  speed_um_s         = s.core.speed_um_s;
  start_pos_um       = s.core.start_pos_um;
  dist_xa_steps      = s.core.dist_xa_steps;
  tempSetpoint       = s.core.tempSetpoint;
  kp                 = s.core.kp;
  ki                 = s.core.ki;
  kd                 = s.core.kd;
  tempControlActive  = false;  // always boot with control off — safety gate
  waitForTemp        = s.core.waitForTemp;
  if (s.core.magic != EEPROM_MAGIC || s.wpCount > MAX_WAYPOINTS) return;  // PEL6: no profile yet
  for (int i = 0; i < s.wpCount; i++) {
    const Waypoint &w = s.waypoints[i];
    bool ok = isfinite(w.pos_um) && w.pos_um >= 0.0f &&
              isfinite(w.speed_um_s) && w.speed_um_s >= 1.0f && w.speed_um_s <= 5000.0f &&
              (isnan(w.temp_c) || (w.temp_c >= 0.0f && w.temp_c <= 120.0f));
    if (!ok) return;           // corrupt block — start with an empty profile
  }
  profileEnabled = s.profileEnabled;
  wpCount        = s.wpCount;
  for (int i = 0; i < wpCount; i++) waypoints[i] = s.waypoints[i];
}

void saveAll() {
  SavedSettings s = {};
  s.core.magic             = EEPROM_MAGIC;
  s.core.angle_deg         = angle_deg;
  s.core.speed_um_s        = speed_um_s;
  s.core.start_pos_um      = start_pos_um;
  s.core.dist_xa_steps     = dist_xa_steps;
  s.core.tempSetpoint      = tempSetpoint;
  s.core.kp                = kp;
  s.core.ki                = ki;
  s.core.kd                = kd;
  s.core.tempControlActive = tempControlActive;
  s.core.waitForTemp       = waitForTemp;
  s.profileEnabled         = profileEnabled;
  s.wpCount                = wpCount;
  for (int i = 0; i < wpCount; i++) s.waypoints[i] = waypoints[i];
  EEPROM.put(EEPROM_ADDR, s);
  EEPROM.commit();
}

void saveSettings()    { saveAll(); }
void saveCalibration() { saveAll(); }


// HTML page served from PROGMEM.  The same file is also used by the Python
// serial bridge (serial_bridge/index.html).  Keep both in sync when editing.
static const char HTML_PAGE[] PROGMEM = R"rawhtml(<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Peeling Controller</title>
<style>
body{margin:0;background:#111;display:flex;flex-direction:column;align-items:center;justify-content:center;min-height:100vh;}
canvas{image-rendering:pixelated;width:640px;aspect-ratio:4/3;max-width:100vw;}
#ws-status{color:#888;font-size:12px;margin-top:6px;font-family:sans-serif;}
#serial-badge{display:none;color:#00fc00;font-weight:bold;margin-left:8px;font-size:13px;}
#log-status{font-family:monospace;font-size:11px;margin-top:4px;text-align:center;line-height:1.6;min-height:1.6em;}
</style>
</head>
<body>
<canvas id="c" width="320" height="240"></canvas>
<div id="ws-status">connecting... <span id="serial-badge">&#128268; SERIAL</span></div>
<div id="log-status"></div>
<script>
const SW=320,SH=240;
const LEFT_W=200;
const BTN_W=52,BTN_H=28,BTN_LEFT_X=3,BTN_RIGHT_X=LEFT_W-BTN_W-3,BTN_TOP_Y=3,BTN_BOT_Y=SH-BTN_H-3;
const DIV_TOP_Y=33,DIV_BOT_Y=207;
const STATE_Y=36,POS_Y=56,SETSPD_Y=76,RUNSPD_Y=96,ANGLE_Y=116,TOEND_Y=136,PEELT_Y=156;
const BAR_X=20,BAR_Y=178,BAR_W=168,BAR_H=12;
const fieldY=[60,82,104,126,148,170];
const MAX_WP=32;
let profile={rev:-1,on:false,wp:[]};  // waypoint list [pos_um,speed,temp|null,marked], sent apart from the heartbeat
const tempFieldY=[60,82,104,126,148,170];
const TCOL_X=200,TCOL_W=120;
const TBAR_X=209,TBAR_W=40,TBAR_TOP=46,TBAR_BOT=220,TBAR_H=TBAR_BOT-TBAR_TOP;
const C={BK:'#000000',WH:'#ffffff',CY:'#00f8ff',GR:'#00fc00',YE:'#f8fc00',RE:'#f80000',GY:'#848484',OR:'#ff8000'};
const STATE_COL={IDLE:C.GR,MOVING:C.YE,TO_START:C.YE,WAIT_TEMP:C.YE,PEELING:C.YE,PAUSED:C.OR,HOMING:C.CY,CAL_HOME:C.CY,CAL_RUN:C.CY,SETTINGS:C.GR};

const cv=document.getElementById('c');
const ctx=cv.getContext('2d');

function setFont(sz){ctx.font='bold '+(8*sz)+'px monospace';ctx.textBaseline='top';}
function cw(sz){return 6*sz;}
function ch(sz){return 8*sz;}

function drawText(text,x,y,sz,col,bg){
  setFont(sz);
  if(bg){ctx.fillStyle=bg;ctx.fillRect(x,y,text.length*cw(sz),ch(sz));}
  ctx.fillStyle=col;
  for(let i=0;i<text.length;i++) ctx.fillText(text[i],x+i*cw(sz),y);
}

function roundRect(x,y,w,h,r,fill,stroke){
  ctx.beginPath();
  ctx.moveTo(x+r,y);ctx.lineTo(x+w-r,y);ctx.quadraticCurveTo(x+w,y,x+w,y+r);
  ctx.lineTo(x+w,y+h-r);ctx.quadraticCurveTo(x+w,y+h,x+w-r,y+h);
  ctx.lineTo(x+r,y+h);ctx.quadraticCurveTo(x,y+h,x,y+h-r);
  ctx.lineTo(x,y+r);ctx.quadraticCurveTo(x,y,x+r,y);ctx.closePath();
  if(fill){ctx.fillStyle=fill;ctx.fill();}
  if(stroke){ctx.strokeStyle=stroke;ctx.lineWidth=1;ctx.stroke();}
}

function drawButtonBox(x,y,label,pressed,sz,color){
  sz=sz||2;
  const c=color||C.CY;
  const bg=pressed?C.WH:C.BK, fg=pressed?C.BK:c;
  roundRect(x,y,BTN_W,BTN_H,4,bg,c);
  const tx=x+Math.floor((BTN_W-label.length*cw(sz))/2);
  const ty=y+Math.floor((BTN_H-ch(sz))/2);
  drawText(label,tx,ty,sz,fg,bg);
}

function drawDividers(){
  ctx.strokeStyle=C.CY;ctx.lineWidth=1;
  ctx.beginPath();ctx.moveTo(0,DIV_TOP_Y);ctx.lineTo(LEFT_W,DIV_TOP_Y);ctx.stroke();
  ctx.beginPath();ctx.moveTo(0,DIV_BOT_Y);ctx.lineTo(LEFT_W,DIV_BOT_Y);ctx.stroke();
  ctx.beginPath();ctx.moveTo(TCOL_X-1,0);ctx.lineTo(TCOL_X-1,SH);ctx.stroke();
}

function rssiToBars(rssi){
  if(!rssi||rssi===0) return 0;
  if(rssi>-60) return 4;
  if(rssi>-70) return 3;
  if(rssi>-80) return 2;
  return 1;
}

function drawWifiIcon(rssi,clients){
  const cx=100,cy=26,bars=rssiToBars(rssi);  // centred in gap (x=55..145) between buttons
  ctx.fillStyle=C.BK;ctx.fillRect(cx-14,cy-14,28,18);
  ctx.fillStyle=C.BK;ctx.fillRect(114,18,22,10);

  let color;
  if(bars>=3) color=C.GR;
  else if(bars===2) color=C.YE;
  else if(bars===1) color=C.RE;
  else color=C.GY;

  if(bars===0){
    ctx.strokeStyle=color;ctx.lineWidth=1;
    ctx.beginPath();ctx.moveTo(cx-7,cy-11);ctx.lineTo(cx+7,cy-1);ctx.stroke();
    ctx.beginPath();ctx.moveTo(cx+7,cy-11);ctx.lineTo(cx-7,cy-1);ctx.stroke();
    setFont(1);ctx.fillStyle=C.CY;ctx.fillText(String(clients||0),116,20);
    ctx.fillStyle='#848484';ctx.fillText('v4.6.0',82,4);
    return;
  }
  // dot
  ctx.fillStyle=color;ctx.beginPath();ctx.arc(cx,cy,2,0,Math.PI*2);ctx.fill();
  // arcs: upper semicircle (Math.PI to 0 = left to right over top)
  const radii=[];
  if(bars>=2) radii.push(5);
  if(bars>=3) radii.push(9);
  if(bars>=4) radii.push(13);
  ctx.strokeStyle=color;ctx.lineWidth=1;
  radii.forEach(r=>{
    ctx.beginPath();ctx.arc(cx,cy,r,Math.PI,0);ctx.stroke();
  });
  setFont(1);ctx.fillStyle=C.CY;ctx.fillText(String(clients||0),116,20);
  ctx.fillStyle='#848484';ctx.fillText('v4.6.0',82,4);
}

function drawButtons(d){
  const btn=d.btn||[false,false,false,false];
  if(d.state==='SETTINGS'){
    drawButtonBox(BTN_LEFT_X,BTN_TOP_Y,'UP',btn[0],2);
    drawButtonBox(BTN_LEFT_X,BTN_BOT_Y,'DOWN',btn[1],2);
    let xLbl='+',yLbl='-';
    if(d.in_temp_sub){
      if(d.temp_field===0) xLbl='BACK';
      else if(d.temp_field===5) xLbl='ON';
      yLbl=(d.temp_field===5)?'OFF':'-';
    }else if(d.in_prof_sub){
      const r=profileRow(d.prof_row,d.wp_count||0),w=r.w;
      if(r.kind==='back'){xLbl='BACK';yLbl='';}
      else if(r.kind==='enable'){xLbl='ON';yLbl='OFF';}
      else if(r.kind==='add'){xLbl=(d.wp_count||0)<MAX_WP?'ADD':'';yLbl='';}
      else if(w&&r.kind==='speed'){if(w[3]){xLbl='KEEP';yLbl='';}else if(w[1]<=1) yLbl='DEL';}
      else if(w&&r.kind==='temp'){if(w[3]){xLbl='';yLbl='';}else if(w[2]===null){xLbl='SET';yLbl='';}else if(w[2]<=25) yLbl='--';}
    }else{
      const f=d.settings_field;
      if(f===4) xLbl='CAL';
      else if(f===1||f===5) xLbl='OPEN';
      else if(f===6){xLbl='YES';yLbl='NO';}
    }
    drawButtonBox(BTN_RIGHT_X,BTN_TOP_Y,xLbl,btn[2],2);
    drawButtonBox(BTN_RIGHT_X,BTN_BOT_Y,yLbl,btn[3],2);
  }else if(d.state==='PAUSED'){
    drawButtonBox(BTN_LEFT_X,BTN_TOP_Y,'CONT',btn[0],2,C.OR);
    drawButtonBox(BTN_LEFT_X,BTN_BOT_Y,'HOME',btn[1],2);
    roundRect(BTN_RIGHT_X,BTN_TOP_Y,BTN_W,BTN_H,4,C.BK,null);
    roundRect(BTN_RIGHT_X,BTN_BOT_Y,BTN_W,BTN_H,4,C.BK,null);
  }else{
    let aLbl,bLbl;
    if(d.state==='IDLE'){aLbl=d.dist_xa_steps>0?'GO':'!CAL';bLbl=d.has_homed?'SET':'HOME';}
    else{aLbl='STOP';bLbl='----';}
    drawButtonBox(BTN_LEFT_X,BTN_TOP_Y,aLbl,btn[0],2);
    drawButtonBox(BTN_LEFT_X,BTN_BOT_Y,bLbl,btn[1],2);
    roundRect(BTN_RIGHT_X,BTN_TOP_Y,BTN_W,BTN_H,4,C.BK,null);
    roundRect(BTN_RIGHT_X,BTN_BOT_Y,BTN_W,BTN_H,4,C.BK,null);
  }
}

function pad(v,n){return String(v).padStart(n);}
function padEnd(v,n){return String(v).padEnd(n);}

function drawRunScreen(d){
  const st=d.state||'IDLE';
  const col=STATE_COL[st]||C.GR;
  let label=st;
  if(d.profile_on&&d.wp_count>0&&(st==='PEELING'||st==='PAUSED'||st==='WAIT_TEMP')) label=st+' '+(d.wp_seg+1)+'/'+(d.wp_count+1);
  const padded=label.padStart(Math.floor((16+label.length)/2)).padEnd(16);
  drawText(padded,4,STATE_Y,2,col,C.BK);  // 16 chars centred: (200-192)/2=4

  if(d.warning_active){
    drawText('!CAL FIRST!        ',6,POS_Y,2,C.RE,C.BK);
  } else {
    drawText('POS:',6,POS_Y,2,C.CY,C.BK);
    drawText(pad(d.pos_um.toFixed(1),7),6+4*12,POS_Y,2,C.WH,C.BK);
    drawText('um      ',6+11*12,POS_Y,2,C.CY,C.BK);
  }
  const setSpd=d.speed_active!==undefined?d.speed_active:d.speed_set;
  drawText('SET:'+pad(setSpd.toFixed(1),7)+'um/s',6,SETSPD_Y,2,C.CY,C.BK);
  drawText('RUN:'+pad(d.speed_um.toFixed(1),7)+'um/s',6,RUNSPD_Y,2,C.WH,C.BK);
  drawText('ANG:'+pad(d.angle,7)+' deg',6,ANGLE_Y,2,C.CY,C.BK);

  // Time left for the whole peel (hh:mm:ss), summed over the remaining segments by the firmware
  let endStr='END:  --:--:-- ';
  if(d.time_left_s>=0){
    const left=d.time_left_s,z=v=>String(v).padStart(2,'0');
    endStr='END:'+pad(z(Math.floor(left/3600))+':'+z(Math.floor(left/60)%60)+':'+z(left%60),10)+' ';
  }
  drawText(endStr,6,TOEND_Y,2,C.CY,C.BK);

  ctx.strokeStyle=C.CY;ctx.lineWidth=1;ctx.strokeRect(BAR_X,BAR_Y,BAR_W,BAR_H);
  let filled=0;
  if(d.dist_xa_steps>0&&d.position>0){
    filled=Math.max(0,Math.min(BAR_W-2,Math.floor((BAR_W-2)*d.position/d.dist_xa_steps)));
  }
  ctx.fillStyle=C.CY;ctx.fillRect(BAR_X+1,BAR_Y+1,filled,BAR_H-2);
  ctx.fillStyle=C.BK;ctx.fillRect(BAR_X+1+filled,BAR_Y+1,BAR_W-2-filled,BAR_H-2);

  // Waypoint ticks above / below the bar
  ctx.fillStyle=C.BK;ctx.fillRect(BAR_X,BAR_Y-4,BAR_W,4);ctx.fillRect(BAR_X,BAR_Y+BAR_H,BAR_W,4);
  if(d.profile_on&&d.dist_xa_um>0){
    ctx.fillStyle=C.YE;
    for(const w of profile.wp){
      if(w[0]<=0||w[0]>=d.dist_xa_um) continue;
      const x=BAR_X+1+Math.floor((BAR_W-2)*w[0]/d.dist_xa_um);
      ctx.fillRect(x,BAR_Y-4,1,4);ctx.fillRect(x,BAR_Y+BAR_H,1,4);
    }
  }

}

function drawMenuRow(y,text,active,col){
  ctx.fillStyle=C.BK;ctx.fillRect(0,y,LEFT_W,20);
  if(active){drawText('>',6,y,2,C.YE,C.BK);drawText(text,22,y,2,col||C.YE,C.BK);}
  else drawText(text,16,y,1,col||C.GY,C.BK);
}

// ▲ / ▼ at the right edge when rows are hidden above / below the 6-row window
function drawScrollMarks(top,count){
  ctx.fillStyle=C.BK;ctx.fillRect(189,fieldY[0]+2,10,7);ctx.fillRect(189,fieldY[5]+12,10,7);
  ctx.fillStyle=C.CY;
  if(top>0){ctx.beginPath();ctx.moveTo(190,fieldY[0]+8);ctx.lineTo(198,fieldY[0]+8);ctx.lineTo(194,fieldY[0]+2);ctx.closePath();ctx.fill();}
  if(top+6<count){ctx.beginPath();ctx.moveTo(190,fieldY[5]+12);ctx.lineTo(198,fieldY[5]+12);ctx.lineTo(194,fieldY[5]+18);ctx.closePath();ctx.fill();}
}

function settingsFieldText(d,idx,active){
  const n=d.wp_count||0,on=d.profile_on?'ON':'OFF';
  if(active) switch(idx){
    case 0:return 'SPD:'+d.speed_set.toFixed(1)+'um/s';
    case 1:return 'PROF:'+n+'pt '+on;
    case 2:return 'ANG: '+pad(d.angle,2)+' deg';
    case 3:return 'ST: '+d.start_pos_um.toFixed(0)+'um';
    case 4:return 'CAL:press CAL';
    case 5:return 'TEMP SETTINGS';
    case 6:return d.wait_for_temp?'WAIT:YES':'WAIT:NO';
  }
  switch(idx){
    case 0:return 'SPD: '+d.speed_set.toFixed(1)+' um/s';
    case 1:return 'PROFILE: '+n+' pts '+on;
    case 2:return 'ANG: '+d.angle+' deg';
    case 3:return 'START: '+d.start_pos_um.toFixed(0)+' um';
    case 4:return 'CAL (press CAL)';
    case 5:return 'TEMP (press OPEN)';
    case 6:return d.wait_for_temp?'WAIT TEMP: YES':'WAIT TEMP: NO';
  }
  return '';
}

// Profile sub-menu rows: BACK, ON/OFF, then AT / V / T per waypoint, then ADD
function profileRow(row,n){
  if(row===0) return {kind:'back'};
  if(row===1) return {kind:'enable'};
  if(row>=2+3*n) return {kind:'add'};
  const i=Math.floor((row-2)/3);
  return {kind:['pos','speed','temp'][(row-2)%3],i,w:profile.wp[i]};
}

function profileRowText(d,r,active){
  switch(r.kind){
    case 'back':return '< BACK';
    case 'enable':return (active?'PROF: ':'PROFILE: ')+(d.profile_on?'ON':'OFF');
    case 'add':return (d.wp_count||0)<MAX_WP?'+ ADD POINT':'MAX 32 PTS';
  }
  const w=r.w,n=r.i+1;
  if(!w) return '';   // list not received yet
  if(r.kind==='pos') return active?n+' AT:'+w[0].toFixed(0)+'um':'WP'+n+' AT: '+w[0].toFixed(0)+' um';
  if(r.kind==='speed'){
    if(w[3]) return active?n+' V: DEL':'WP'+n+' SPD: DELETE';
    const v=w[1]>=1000?w[1].toFixed(0):w[1].toFixed(1);
    return active?n+' V:'+v+'um/s':'WP'+n+' SPD: '+v+' um/s';
  }
  if(w[2]===null) return active?n+' T: --':'WP'+n+' TEMP: no change';
  return active?n+' T:'+w[2].toFixed(1)+'C':'WP'+n+' TEMP: '+w[2].toFixed(1)+' C';
}

function drawTempSubField(d,idx,active){
  ctx.fillStyle=C.BK;ctx.fillRect(0,tempFieldY[idx],LEFT_W,20);
  const sp=d.temp_setpoint!==undefined?d.temp_setpoint:50;
  const kp_=d.kp!==undefined?d.kp:60;
  const ki_=d.ki!==undefined?d.ki:0.15;
  const kd_=d.kd!==undefined?d.kd:900;
  const ctrlOn=!!d.temp_ctrl_active;
  let vbuf;
  if(active){
    drawText('>',6,tempFieldY[idx],2,C.YE,C.BK);
    switch(idx){
      case 0:vbuf='< BACK       ';break;
      case 1:vbuf='SP: '+pad(sp.toFixed(1),5)+' C  ';break;
      case 2:vbuf='Kp: '+pad(kp_.toFixed(1),5)+'   ';break;
      case 3:vbuf='Ki: '+pad(ki_.toFixed(2),5)+'   ';break;
      case 4:vbuf='Kd: '+pad(kd_.toFixed(0),5)+'   ';break;
      case 5:vbuf=ctrlOn?'CTRL: ON     ':'CTRL: OFF    ';break;
    }
    drawText(vbuf,22,tempFieldY[idx],2,C.YE,C.BK);
  }else{
    switch(idx){
      case 0:vbuf='< BACK';break;
      case 1:vbuf='SP: '+sp.toFixed(1)+' C';break;
      case 2:vbuf='Kp: '+kp_.toFixed(1);break;
      case 3:vbuf='Ki: '+ki_.toFixed(2);break;
      case 4:vbuf='Kd: '+kd_.toFixed(0);break;
      case 5:vbuf=ctrlOn?'CTRL: ON':'CTRL: OFF';break;
    }
    drawText(vbuf,16,tempFieldY[idx],1,C.GY,C.BK);
  }
}

function drawSettingsScreen(d){
  if(d.in_temp_sub){
    drawText('TEMP SET',Math.floor((LEFT_W-8*12)/2),STATE_Y,2,C.WH,C.BK);
    ctx.fillStyle=C.BK;ctx.fillRect(0,54,LEFT_W,6);
    for(let i=0;i<6;i++) drawTempSubField(d,i,i===d.temp_field);
  }else if(d.in_prof_sub){
    drawText('PROFILE ',Math.floor((LEFT_W-8*12)/2),STATE_Y,2,C.WH,C.BK);
    ctx.fillStyle=C.BK;ctx.fillRect(0,54,LEFT_W,6);
    const n=d.wp_count||0,count=3+3*n,top=d.prof_top||0;
    for(let k=0;k<6;k++){
      const row=top+k;
      if(row>=count){ctx.fillStyle=C.BK;ctx.fillRect(0,fieldY[k],LEFT_W,20);continue;}
      const r=profileRow(row,n),act=row===d.prof_row,marked=r.w&&r.w[3];
      const col=marked?(act?C.RE:'#a04040'):(r.kind==='add'&&!act?C.CY:null);
      drawMenuRow(fieldY[k],profileRowText(d,r,act),act,col);
    }
    drawScrollMarks(top,count);
    ctx.fillStyle=C.BK;ctx.fillRect(0,190,LEFT_W,4);
    drawText(padEnd(pad(n,2)+'/'+MAX_WP+' POINTS',22),6,194,1,C.CY,C.BK);
  }else{
    drawText('SETTINGS',Math.floor((LEFT_W-8*12)/2),STATE_Y,2,C.WH,C.BK);
    ctx.fillStyle=C.BK;ctx.fillRect(0,54,LEFT_W,6);
    const top=d.settings_top||0;
    for(let k=0;k<6;k++){
      const idx=top+k,act=idx===d.settings_field;
      drawMenuRow(fieldY[k],settingsFieldText(d,idx,act),act);
    }
    drawScrollMarks(top,7);
    ctx.fillStyle=C.BK;ctx.fillRect(0,190,LEFT_W,4);
    if(d.dist_xa_steps>0){
      drawText(padEnd('X-A: '+d.dist_xa_um.toFixed(1)+' um',22),6,194,1,C.GR,C.BK);
    }else{
      drawText('NOT CALIBRATED      ',6,194,1,C.RE,C.BK);
    }
  }
}

function drawTempColumn(d){
  const tempC=d.temp_c;
  const setpoint=d.temp_setpoint!==undefined?d.temp_setpoint:50;
  const ctrlActive=!!d.temp_ctrl_active;
  const heaterPct=Math.round((d.heater_duty||0)/255*100);
  const fault=(tempC===null||tempC===undefined);
  const stable=!fault&&ctrlActive&&Math.abs(tempC-setpoint)<=2.0;

  ctx.fillStyle=C.BK;ctx.fillRect(TCOL_X,0,TCOL_W,SH);

  let statusText,statusColor;
  if(!ctrlActive){
    statusText='OFF ';statusColor=C.GY;
  }else if(stable){
    statusText='OK  ';statusColor=C.GR;
  }else{
    const blink=Math.floor(Date.now()/500)%2;
    statusText='HEAT';statusColor=blink?C.YE:C.BK;
  }
  drawText(statusText,TCOL_X+2,2,2,statusColor,C.BK);

  const pwrStr='PWR:'+String(heaterPct).padStart(3)+'%';
  drawText(pwrStr,TCOL_X+2,19,2,C.CY,C.BK);

  ctx.strokeStyle=C.CY;ctx.lineWidth=1;ctx.strokeRect(TBAR_X,TBAR_TOP,TBAR_W,TBAR_H);

  const labelX=TBAR_X+TBAR_W+3;
  const spFrac=Math.max(0,Math.min(1,setpoint/120));
  const spY=TBAR_BOT-1-Math.floor((TBAR_H-2)*spFrac);

  if(fault){
    ctx.fillStyle=C.RE;ctx.fillRect(TBAR_X+1,TBAR_TOP+1,TBAR_W-2,TBAR_H-2);
    const ftx=TBAR_X+Math.floor((TBAR_W-3*6)/2);
    drawText('FLT',ftx,TBAR_TOP+Math.floor(TBAR_H/2)-4,1,C.WH,C.RE);
    const why=d.tc_fault?'0x'+d.tc_fault.toString(16).toUpperCase().padStart(2,'0'):d.tc_status;
    drawText(why||'INIT',TBAR_X+2,TBAR_TOP+Math.floor(TBAR_H/2)+8,1,C.WH,C.RE);
    ctx.fillStyle=C.BK;ctx.fillRect(labelX,TBAR_TOP,TCOL_X+TCOL_W-labelX-1,TBAR_H);
  }else{
    const clampedT=Math.max(0,Math.min(120,tempC));
    const fillH=Math.max(0,Math.min(TBAR_H-2,Math.floor((TBAR_H-2)*clampedT/120)));
    const fillY=TBAR_BOT-1-fillH;
    const barColor=stable?C.GR:C.RE;
    ctx.fillStyle=C.BK;ctx.fillRect(TBAR_X+1,TBAR_TOP+1,TBAR_W-2,TBAR_H-2-fillH);
    if(fillH>0){ctx.fillStyle=barColor;ctx.fillRect(TBAR_X+1,fillY,TBAR_W-2,fillH);}

    ctx.fillStyle=C.BK;ctx.fillRect(labelX,TBAR_TOP,TCOL_X+TCOL_W-labelX-1,TBAR_H);

    // Temp label centered in fill region
    const fillCenter=fillY+Math.floor(fillH/2);
    let lY=Math.max(TBAR_TOP,Math.min(TBAR_BOT-16,fillCenter-8));
    if(Math.abs(lY-spY)<12) lY=Math.min(TBAR_BOT-16,spY+2);
    drawText(tempC.toFixed(1),labelX,lY,2,C.WH,C.BK);

    // Setpoint label above the line
    const spLabelY=Math.max(TBAR_TOP,Math.min(TBAR_BOT-16,spY-17));
    drawText(setpoint.toFixed(1),labelX,spLabelY,2,C.WH,C.BK);
  }

  ctx.strokeStyle=C.WH;ctx.lineWidth=1;
  ctx.beginPath();ctx.moveTo(TBAR_X-4,spY);ctx.lineTo(TBAR_X+TBAR_W+4,spY);ctx.stroke();

  ctx.strokeStyle=C.CY;ctx.lineWidth=1;
  ctx.beginPath();ctx.moveTo(TCOL_X-1,0);ctx.lineTo(TCOL_X-1,SH);ctx.stroke();
}

let lastInSettings=null;
let lastInTempSub=null;
let lastInProfSub=null;
const serialBadge=document.getElementById('serial-badge');
const logStatusEl=document.getElementById('log-status');

function render(d){
  if(d.type==='profile'){profile=d;return;}
  if(d.transport==='serial') serialBadge.style.display='inline';

  if(d.serial_lost){
    statusEl.firstChild.textContent='reconnecting... ';
    logStatusEl.innerHTML='';
    return;
  }

  if(d.log_info&&d.log_info.active){
    logStatusEl.innerHTML=
      '&#x1F4DD;&nbsp;<span style="color:#f8fc00">'+d.log_info.filename+'</span><br>'
      +'<span style="color:#888">&#8594;&nbsp;'+d.log_info.folder+'</span>';
  }else{
    logStatusEl.innerHTML='';
  }

  statusEl.firstChild.textContent='connected ';
  const inSettings=d.state==='SETTINGS';
  const inTempSub=!!d.in_temp_sub;
  const inProfSub=!!d.in_prof_sub;
  if(inSettings!==lastInSettings||inTempSub!==lastInTempSub||inProfSub!==lastInProfSub){
    ctx.fillStyle=C.BK;ctx.fillRect(0,DIV_TOP_Y+1,LEFT_W,DIV_BOT_Y-DIV_TOP_Y-1);
    lastInSettings=inSettings;
    lastInTempSub=inTempSub;
    lastInProfSub=inProfSub;
  }
  if(inSettings) drawSettingsScreen(d); else drawRunScreen(d);
  drawButtons(d);
  drawTempColumn(d);
  drawWifiIcon(d.rssi||0,d.clients||0);
  drawDividers();
}

ctx.fillStyle=C.BK;ctx.fillRect(0,0,SW,SH);
drawDividers();
// Draw initial temp column so bar outline is visible before first WebSocket frame

// WebSocket URL: use port 8081 when served from Python bridge on localhost;
// use the page host (port 80) when served directly from the ESP32.
const wsUrl=(location.hostname==='localhost'||location.hostname==='127.0.0.1')
  ? 'ws://'+location.hostname+':8082/ws'
  : 'ws://'+location.host+'/ws';

let sock;
const statusEl=document.getElementById('ws-status');
function connect(){
  sock=new WebSocket(wsUrl);
  sock.onopen=()=>{statusEl.firstChild.textContent='connected ';};
  sock.onclose=()=>{statusEl.firstChild.textContent='disconnected — reconnecting... ';setTimeout(connect,2000);};
  sock.onerror=()=>{sock.close();};
  sock.onmessage=e=>{try{render(JSON.parse(e.data));}catch(_){}};
}
connect();

function hitRegion(x,y){
  if(x>=BTN_LEFT_X&&x<=BTN_LEFT_X+BTN_W&&y>=BTN_TOP_Y&&y<=BTN_TOP_Y+BTN_H) return 'A';
  if(x>=BTN_RIGHT_X&&x<=BTN_RIGHT_X+BTN_W&&y>=BTN_TOP_Y&&y<=BTN_TOP_Y+BTN_H) return 'X';
  if(x>=BTN_LEFT_X&&x<=BTN_LEFT_X+BTN_W&&y>=BTN_BOT_Y&&y<=BTN_BOT_Y+BTN_H) return 'B';
  if(x>=BTN_RIGHT_X&&x<=BTN_RIGHT_X+BTN_W&&y>=BTN_BOT_Y&&y<=BTN_BOT_Y+BTN_H) return 'Y';
  return null;
}
function cvCoords(e){
  const r=cv.getBoundingClientRect();
  const t=e.touches?e.touches[0]:e;
  return{x:(t.clientX-r.left)*SW/r.width,y:(t.clientY-r.top)*SH/r.height};
}
function sendBtn(btn,action){if(sock&&sock.readyState===1)sock.send(JSON.stringify({btn,action}));}
cv.addEventListener('mousedown',e=>{const{x,y}=cvCoords(e);const b=hitRegion(x,y);if(b)sendBtn(b,'press');});
cv.addEventListener('mouseup',  e=>{const{x,y}=cvCoords(e);const b=hitRegion(x,y);if(b)sendBtn(b,'release');});
cv.addEventListener('touchstart',e=>{e.preventDefault();const{x,y}=cvCoords(e);const b=hitRegion(x,y);if(b)sendBtn(b,'press');},{passive:false});
cv.addEventListener('touchend',e=>{
  e.preventDefault();
  const r=cv.getBoundingClientRect(),t=e.changedTouches[0];
  const x=(t.clientX-r.left)*SW/r.width,y=(t.clientY-r.top)*SH/r.height;
  const b=hitRegion(x,y);if(b)sendBtn(b,'release');
},{passive:false});
</script>
</body>
</html>)rawhtml";


// =============================================================================
// WebSocket event handler
// =============================================================================
void onWsEvent(AsyncWebSocket *server, AsyncWebSocketClient *client,
               AwsEventType type, void *arg, uint8_t *data, size_t len) {
  if (type != WS_EVT_DATA) return;
  AwsFrameInfo *info = (AwsFrameInfo *)arg;
  if (!info->final || info->index != 0 || info->len != len) return;
  if (info->opcode != WS_TEXT) return;

  char buf[64];
  size_t n = len < sizeof(buf) - 1 ? len : sizeof(buf) - 1;
  memcpy(buf, data, n);
  buf[n] = '\0';

  int idx = -1;
  if      (strstr(buf, "\"A\"")) idx = IDX_A;
  else if (strstr(buf, "\"B\"")) idx = IDX_B;
  else if (strstr(buf, "\"X\"")) idx = IDX_X;
  else if (strstr(buf, "\"Y\"")) idx = IDX_Y;
  if (idx < 0) return;

  bool pressed = strstr(buf, "\"press\"") != NULL;
  portENTER_CRITICAL(&wsMux);
  virtualBtn[idx] = pressed;
  portEXIT_CRITICAL(&wsMux);
}


// =============================================================================
// Settings field increment / decrement
// =============================================================================
void doIncrement(int dir, bool fast) {
  float dist_xa_um = stepsToUm(dist_xa_steps);
  switch (settingsField) {
    case FIELD_ANGLE:
      angle_deg = constrain(angle_deg + dir, 0, 89);
      break;
    case FIELD_SPEED:
      speed_um_s = constrain(speed_um_s + (float)dir * (fast ? 10.0f : 1.0f),
                             1.0f, 5000.0f);
      break;
    case FIELD_START: {
      float maxStart = (dist_xa_um > 0.0f) ? dist_xa_um : 1e6f;
      start_pos_um = constrain(start_pos_um + (float)dir * (fast ? 100.0f : 10.0f),
                               0.0f, maxStart);
      break;
    }
    case FIELD_PROFILE:
    case FIELD_CAL:
    case FIELD_TEMP:
    case FIELD_WAIT_TEMP:
    case FIELD_COUNT:
      break;
  }
  settingsDirty = true;
}

int profileRowCount() { return 3 + 3 * wpCount; }   // BACK, ON/OFF, 3 rows per waypoint, ADD

ProfileRowKind profileRowKind(int row, int *wp) {
  *wp = -1;
  if (row == 0) return PROW_BACK;
  if (row == 1) return PROW_ENABLE;
  if (row >= profileRowCount() - 1) return PROW_ADD;
  *wp = (row - 2) / 3;
  return (ProfileRowKind)(PROW_POS + (row - 2) % 3);
}

// Heater setpoint a waypoint inherits: the closest earlier waypoint with a temperature, else TEMP.
float tempBeforeWaypoint(int i) {
  float t = tempSetpoint, best = -1.0f;
  for (int j = 0; j < wpCount; j++) {
    if (j == i || wpDeleteMark[j] || isnan(waypoints[j].temp_c)) continue;
    if (waypoints[j].pos_um <= waypoints[i].pos_um && waypoints[j].pos_um >= best) {
      best = waypoints[j].pos_um;
      t    = waypoints[j].temp_c;
    }
  }
  return t;
}

// held = long press / repeat: never marks DEL or clears a temperature, so a hold can't do it by accident
void doProfileIncrement(int dir, bool fast, bool held) {
  int i;
  ProfileRowKind kind = profileRowKind(profileRow, &i);
  if (i < 0 || wpDeleteMark[i]) return;
  Waypoint &w = waypoints[i];
  float maxPos = (dist_xa_steps > 0) ? stepsToUm(dist_xa_steps) : 1e6f;
  switch (kind) {
    case PROW_POS:
      w.pos_um = constrain(w.pos_um + (float)dir * (fast ? 100.0f : 10.0f), 0.0f, maxPos);
      break;
    case PROW_SPEED:
      if (dir < 0 && w.speed_um_s <= 1.0f && !held) { wpDeleteMark[i] = true; break; }
      w.speed_um_s = constrain(w.speed_um_s + (float)dir * (fast ? 10.0f : 1.0f), 1.0f, 5000.0f);
      break;
    case PROW_TEMP:
      if (isnan(w.temp_c)) {
        if (dir > 0 && !held) w.temp_c = tempBeforeWaypoint(i);
        break;
      }
      if (dir < 0 && w.temp_c <= 25.0f && !held) { w.temp_c = NAN; break; }
      w.temp_c = constrain(w.temp_c + (float)dir * (fast ? 5.0f : 1.0f), 25.0f, 120.0f);
      break;
    default:
      return;
  }
  wpRev++;
  settingsDirty = true;
}

void addWaypoint() {
  if (wpCount >= MAX_WAYPOINTS) return;
  int last = -1;
  for (int i = 0; i < wpCount; i++)
    if (!wpDeleteMark[i] && (last < 0 || waypoints[i].pos_um > waypoints[last].pos_um)) last = i;
  float maxPos = (dist_xa_steps > 0) ? stepsToUm(dist_xa_steps) : 1e6f;
  Waypoint w;
  w.pos_um     = fminf(maxPos, (last >= 0 ? waypoints[last].pos_um : start_pos_um) + 1000.0f);
  w.speed_um_s = (last >= 0) ? waypoints[last].speed_um_s : speed_um_s;
  w.temp_c     = NAN;
  wpDeleteMark[wpCount] = false;
  waypoints[wpCount++]  = w;
  profileRow = 2 + 3 * (wpCount - 1);   // cursor on the new point's AT row
  wpRev++;
  settingsDirty = true;
}

void doTempIncrement(int dir, bool fast) {
  switch (tempField) {
    case TFIELD_SETPOINT:
      tempSetpoint = constrain(tempSetpoint + (float)dir, 0.0f, 120.0f);
      break;
    case TFIELD_KP:
      kp = constrain(kp + (float)dir * (fast ? 10.0f : 1.0f), 0.0f, 200.0f);
      break;
    case TFIELD_KI:
      ki = constrain(ki + (float)dir * (fast ? 0.1f : 0.01f), 0.0f, 2.0f);
      ki = roundf(ki * 100.0f) / 100.0f;  // clamp float drift to 2 decimal places
      break;
    case TFIELD_KD:
      kd = constrain(kd + (float)dir * (fast ? 100.0f : 10.0f), 0.0f, 2000.0f);
      break;
    default: break;
  }
  settingsDirty = true;
}

void clearContent();  // forward declaration

void enterTempSubMenu() {
  inTempSubMenu    = true;
  tempField        = TFIELD_BACK;
  prevTempFieldIdx = -1;
  clearContent();
  settingsDirty    = true;
}

void exitTempSubMenu() {
  inTempSubMenu        = false;
  prevSettingsFieldIdx = -1;  // force full main-settings redraw
  clearContent();
  settingsDirty        = true;
}

void enterProfileSubMenu() {
  inProfileSubMenu = true;
  profileRow       = 0;
  profileTop       = 0;
  prevProfileRow   = -1;
  clearContent();
  settingsDirty    = true;
}

void exitProfileSubMenu() {
  compactProfile();
  inProfileSubMenu     = false;
  prevSettingsFieldIdx = -1;  // force full main-settings redraw
  clearContent();
  settingsDirty        = true;
}

void cycleProfileRow() {
  if (profileRow >= profileRowCount() - 1) {
    exitProfileSubMenu();
    return;
  }
  profileRow++;
  settingsDirty = true;
}

void cycleTempField() {
  switch (tempField) {
    case TFIELD_BACK:      tempField = TFIELD_SETPOINT;  break;
    case TFIELD_SETPOINT:  tempField = TFIELD_KP;        break;
    case TFIELD_KP:        tempField = TFIELD_KI;        break;
    case TFIELD_KI:        tempField = TFIELD_KD;        break;
    case TFIELD_KD:        tempField = TFIELD_STARTSTOP; break;
    case TFIELD_STARTSTOP:
      exitTempSubMenu();
      return;
  }
  settingsDirty = true;
}


// =============================================================================
// Motor helpers
// =============================================================================
void serviceThermocouple();

void enableMotor() {
  if (!motorEnabled) {
    stepper->enableOutputs();
    motorEnabled = true;
    // Keep monitoring during the driver's settling interval.
    const unsigned long enabledAt = millis();
    while (motorEnabled && millis() - enabledAt < 500) {
      serviceThermocouple();
      delay(5);
    }
  }
}

void disableMotor() {
  stepper->disableOutputs();
  motorEnabled = false;
}

void abortAndIdle() {
  if (stepper->isRunning()) {
    stepper->stopMove();
    while (stepper->isRunning()) {}
  }
  disableMotor();
  startPeelAt = 0;
  endProfileRun();
  if (tempCtrlAutoEnabled) {
    tempControlActive   = false;
    heaterDuty          = 0;
    ledcWrite(HEATER_PIN, 0);
    tempCtrlAutoEnabled = false;
  }
  appState = IDLE;
}

void pauseAndWait() {
  if (stepper->isRunning()) {
    stepper->stopMove();
    while (stepper->isRunning()) {}
  }
  disableMotor();
  // hasHomed stays true so position counter remains valid for CONT
  appState = PAUSED;
}

void resumePeeling() {
  enableMotor();
  if (appState != PAUSED) return;  // sensor trip during motor settling
  int32_t pos = stepper->getCurrentPosition();
  stepper->setSpeedInMilliHz(speedUmToMilliHz(speedAtSteps(pos)));
  stepper->moveTo(dist_xa_steps);
  armNextWaypoint(pos);
  peel_start_ms = millis();
  appState = PEELING;
}

bool heaterAllowed() {
  return isfinite(lastTempC) && lastTempC < HEATER_LIMIT_C &&
         millis() - lastValidTempMs < TC_TIMEOUT_MS;
}

bool runRequiresTemperature() {
  return waitForTemp || (profileActive() && profileHasTemp());
}

void startMoveToStart() {
  const bool needsHeat = runRequiresTemperature();
  if (needsHeat && !heaterAllowed()) return;
  if (needsHeat && !tempControlActive) {
    pidIntegral         = 0.0f;
    pidLastError        = 0.0f;
    pidFilteredDeriv    = 0.0f;
    lastPidRunMs        = 0;
    tempControlActive   = true;
    tempCtrlAutoEnabled = true;
  } else {
    tempCtrlAutoEnabled = false;
  }
  baseTempSetpoint = tempSetpoint;
  profileRunActive = true;
  tempSetpoint     = tempAtSteps(umToSteps(start_pos_um), baseTempSetpoint);
  peel_start_ms    = 0;   // 0 = not started; startPeeling() arms it once
  appState = MOVING_TO_START;
  enableMotor();
  if (appState != MOVING_TO_START) return;  // sensor trip during motor settling
  stepper->setSpeedInHz(travelSpeedHz() + 1); // Force FastAccelStepper ramp update
  stepper->setSpeedInHz(travelSpeedHz());
  stepper->moveTo(umToSteps(start_pos_um));
  startPeelAt = 0;
}

void startPeeling() {
  // Motor stays enabled from startMoveToStart (or a waypoint temperature hold) — no re-enable needed.
  int32_t pos = stepper->getCurrentPosition();
  stepper->setSpeedInMilliHz(speedUmToMilliHz(speedAtSteps(pos)));
  stepper->moveTo(dist_xa_steps);
  armNextWaypoint(pos);
  if (peel_start_ms == 0) peel_start_ms = millis();  // keep the timer across temperature holds
  appState = PEELING;
}

void startHoming() {
  appState = HOMING;
  enableMotor();
  if (!digitalRead(LIMIT_SW_X)) {          // already at home switch — no need to move
    stepper->setCurrentPosition(0);
    hasHomed = true;
    disableMotor();
    appState = IDLE;
    updateButtons();
    return;
  }
  stepper->setSpeedInHz(travelSpeedHz() + 1); // Force FastAccelStepper ramp update
  stepper->setSpeedInHz(travelSpeedHz());
  stepper->runBackward();
}

void startCal() {
  enableMotor();
  stepper->setSpeedInHz(travelSpeedHz() + 1); // Force FastAccelStepper ramp update
  stepper->setSpeedInHz(travelSpeedHz());
  if (!digitalRead(LIMIT_SW_X)) {          // already at home switch — skip homing
    stepper->setCurrentPosition(0);
    limitYStableAt = 0;
    limitYPrev     = false;
    stepper->runForward();
    appState = CAL_RUNNING;
  } else {
    stepper->runBackward();
    appState = CAL_HOMING;
  }
}

void cycleSettingsField() {
  switch (settingsField) {
    case FIELD_SPEED:     settingsField = FIELD_PROFILE;   break;
    case FIELD_PROFILE:   settingsField = FIELD_ANGLE;     break;
    case FIELD_ANGLE:     settingsField = FIELD_START;     break;
    case FIELD_START:     settingsField = FIELD_CAL;       break;
    case FIELD_CAL:       settingsField = FIELD_TEMP;      break;
    case FIELD_TEMP:      settingsField = FIELD_WAIT_TEMP; break;
    case FIELD_WAIT_TEMP:
    case FIELD_COUNT:
      saveSettings();
      appState = IDLE;
      return;
  }
  settingsDirty = true;
}


// =============================================================================
// Button event handlers
// =============================================================================
void onButtonPress(int idx) {
  switch (appState) {
    case IDLE:
      if (idx == IDX_A) {          // A = UI start button
        if (dist_xa_steps == 0) {
          warningUntil = millis() + 3000;
        } else {
          startMoveToStart();
        }
      } else if (idx == IDX_B) {
        if (hasHomed) {
          appState            = SETTINGS;
          settingsField       = FIELD_SPEED;
          settingsTop         = 0;
          settingsDirty       = true;
          justEnteredSettings = true;
        } else {
          startHoming();
        }
      }
      break;

    case SETTINGS:
      if (inTempSubMenu) {
        if (idx == IDX_A) {
          switch (tempField) {
            case TFIELD_SETPOINT:  tempField = TFIELD_BACK;      break;
            case TFIELD_KP:        tempField = TFIELD_SETPOINT;  break;
            case TFIELD_KI:        tempField = TFIELD_KP;        break;
            case TFIELD_KD:        tempField = TFIELD_KI;        break;
            case TFIELD_STARTSTOP: tempField = TFIELD_KD;        break;
            default: break;  // TFIELD_BACK: already at top, no-op
          }
          settingsDirty = true;
        } else if (idx == IDX_X) {
          if (tempField == TFIELD_BACK) {
            exitTempSubMenu();
          } else if (tempField == TFIELD_STARTSTOP) {
            if (!tempControlActive && heaterAllowed()) {
              pidIntegral      = 0.0f;
              pidLastError     = 0.0f;
              pidFilteredDeriv = 0.0f;
              lastPidRunMs     = 0;
              tempControlActive = true;
            }
            settingsDirty = true;
          } else {
            doTempIncrement(+1, false);
          }
        } else if (idx == IDX_Y) {
          if (tempField == TFIELD_STARTSTOP) {
            if (tempControlActive) {
              tempControlActive = false;
              heaterDuty = 0;
              ledcWrite(HEATER_PIN, 0);
            }
            settingsDirty = true;
          } else if (tempField != TFIELD_BACK) {
            doTempIncrement(-1, false);
          }
        }
      } else if (inProfileSubMenu) {
        int wp;
        ProfileRowKind kind = profileRowKind(profileRow, &wp);
        if (idx == IDX_A) {
          if (profileRow > 0) profileRow--;
          settingsDirty = true;
        } else if (idx == IDX_X) {
          switch (kind) {
            case PROW_BACK:   exitProfileSubMenu();                  break;
            case PROW_ENABLE: profileEnabled = true; wpRev++;        break;
            case PROW_ADD:    addWaypoint();                         break;
            case PROW_SPEED:
              if (wpDeleteMark[wp]) { wpDeleteMark[wp] = false; wpRev++; }   // KEEP
              else doProfileIncrement(+1, false, false);
              break;
            default:          doProfileIncrement(+1, false, false);  break;
          }
          settingsDirty = true;
        } else if (idx == IDX_Y) {
          if (kind == PROW_ENABLE) { profileEnabled = false; wpRev++; }
          else doProfileIncrement(-1, false, false);
          settingsDirty = true;
        }
      } else {
        if (idx == IDX_A) {          // A = navigate up
          switch (settingsField) {
            case FIELD_PROFILE:   settingsField = FIELD_SPEED;     break;
            case FIELD_ANGLE:     settingsField = FIELD_PROFILE;   break;
            case FIELD_START:     settingsField = FIELD_ANGLE;     break;
            case FIELD_CAL:       settingsField = FIELD_START;     break;
            case FIELD_TEMP:      settingsField = FIELD_CAL;       break;
            case FIELD_WAIT_TEMP: settingsField = FIELD_TEMP;      break;
            default: break;          // FIELD_SPEED: already at top, no-op
          }
          settingsDirty = true;
        } else if (idx == IDX_X) {   // X = increment, CAL trigger, TEMP sub-menu, or WAIT YES
          if (settingsField == FIELD_CAL) {
            startCal();
          } else if (settingsField == FIELD_TEMP) {
            enterTempSubMenu();
          } else if (settingsField == FIELD_PROFILE) {
            enterProfileSubMenu();
          } else if (settingsField == FIELD_WAIT_TEMP) {
            waitForTemp   = true;
            settingsDirty = true;
          } else {
            doIncrement(+1, false);
          }
        } else if (idx == IDX_Y) {   // Y = decrement (no-op on CAL/TEMP; NO on WAIT_TEMP)
          if (settingsField == FIELD_WAIT_TEMP) {
            waitForTemp   = false;
            settingsDirty = true;
          } else if (settingsField != FIELD_CAL && settingsField != FIELD_TEMP && settingsField != FIELD_PROFILE) {
            doIncrement(-1, false);
          }
        }
      }
      // B: handled in onButtonRelease (navigate down / exit+save)
      break;

    case WAITING_FOR_TEMP:
      if (idx == IDX_A && peel_start_ms != 0) {   // holding at a waypoint mid-peel: pause, don't discard
        pauseAndWait();
        updateButtons();
        break;
      }
      // fall through — still at START before the peel began: full abort
    case MOVING:
    case MOVING_TO_START:
    case HOMING:
    case CAL_HOMING:
    case CAL_RUNNING:
      if (idx == IDX_A) {          // A = UI stop button (full abort)
        hasHomed = false;
        abortAndIdle();
      }
      break;

    case PEELING:
      if (idx == IDX_A) {          // A = pause (STOP → CONT)
        pauseAndWait();
        updateButtons();
      }
      break;

    case PAUSED:
      if (idx == IDX_A) {          // A = CONT: resume from current position
        resumePeeling();
        updateButtons();
      } else if (idx == IDX_B) {   // B = HOME: abandon peel, re-home
        abortAndIdle();
        startHoming();
        updateButtons();
      }
      break;
  }
}

void onButtonRelease(int idx) {
  if (appState == SETTINGS && idx == IDX_B && !btnLongFired[IDX_B]) {
    if (justEnteredSettings) {
      justEnteredSettings = false;  // swallow the release that opened settings
    } else if (inTempSubMenu) {
      cycleTempField();
    } else if (inProfileSubMenu) {
      cycleProfileRow();
    } else {
      cycleSettingsField();
    }
  }
}

void onButtonLong(int idx) {
  if (appState != SETTINGS) return;
  if (inTempSubMenu) {
    if (tempField == TFIELD_BACK || tempField == TFIELD_STARTSTOP) return;
    if (idx == IDX_X) doTempIncrement(+1, false);
    else if (idx == IDX_Y) doTempIncrement(-1, false);
  } else if (inProfileSubMenu) {
    if (idx == IDX_X) doProfileIncrement(+1, false, true);
    else if (idx == IDX_Y) doProfileIncrement(-1, false, true);
  } else {
    if (settingsField == FIELD_CAL || settingsField == FIELD_TEMP || settingsField == FIELD_WAIT_TEMP ||
        settingsField == FIELD_PROFILE) return;
    if (idx == IDX_X) doIncrement(+1, false);
    else if (idx == IDX_Y) doIncrement(-1, false);
  }
}

void onButtonRepeat(int idx) {
  if (appState != SETTINGS) return;
  if (inTempSubMenu) {
    if (tempField == TFIELD_BACK || tempField == TFIELD_STARTSTOP) return;
    if (idx == IDX_X) doTempIncrement(+1, true);
    else if (idx == IDX_Y) doTempIncrement(-1, true);
  } else if (inProfileSubMenu) {
    if (idx == IDX_X) doProfileIncrement(+1, true, true);
    else if (idx == IDX_Y) doProfileIncrement(-1, true, true);
  } else {
    if (settingsField == FIELD_CAL || settingsField == FIELD_TEMP || settingsField == FIELD_WAIT_TEMP ||
        settingsField == FIELD_PROFILE) return;
    if (idx == IDX_X) doIncrement(+1, true);
    else if (idx == IDX_Y) doIncrement(-1, true);
  }
}


// =============================================================================
// Display helpers
// =============================================================================
void drawButtonBox(int16_t x, int16_t y, const char *label, bool pressed, uint8_t sz = 2, uint16_t color = ST77XX_CYAN) {
  uint16_t bg = pressed ? ST77XX_WHITE : ST77XX_BLACK;
  uint16_t fg = pressed ? ST77XX_BLACK : color;
  tft.fillRoundRect(x, y, BTN_W, BTN_H, 4, bg);
  tft.drawRoundRect(x, y, BTN_W, BTN_H, 4, color);
  tft.setTextSize(sz);
  tft.setTextColor(fg, bg);
  int len = strlen(label);
  int cw  = (sz == 1) ? 6 : 12;
  int ch  = (sz == 1) ? 8 : 16;
  tft.setCursor(x + (BTN_W - len * cw) / 2, y + (BTN_H - ch) / 2);
  tft.print(label);
}

void updateButtons() {
  char aLbl[8], bLbl[8];

  if (appState == SETTINGS) {
    drawButtonBox(BTN_LEFT_X,  BTN_TOP_Y, "UP",   btnDown[IDX_A]);
    drawButtonBox(BTN_LEFT_X,  BTN_BOT_Y, "DOWN", btnDown[IDX_B]);
    const char *xLbl, *yLbl;
    if (inTempSubMenu) {
      if      (tempField == TFIELD_BACK)      xLbl = "BACK";
      else if (tempField == TFIELD_STARTSTOP) xLbl = "ON";
      else                                    xLbl = "+";
      yLbl = (tempField == TFIELD_STARTSTOP) ? "OFF" : "-";
    } else if (inProfileSubMenu) {
      int wp;
      xLbl = "+";
      yLbl = "-";
      switch (profileRowKind(profileRow, &wp)) {
        case PROW_BACK:   xLbl = "BACK"; yLbl = "";    break;
        case PROW_ENABLE: xLbl = "ON";   yLbl = "OFF"; break;
        case PROW_ADD:    xLbl = (wpCount < MAX_WAYPOINTS) ? "ADD" : ""; yLbl = ""; break;
        case PROW_SPEED:
          if (wpDeleteMark[wp])                       { xLbl = "KEEP"; yLbl = ""; }
          else if (waypoints[wp].speed_um_s <= 1.0f)  yLbl = "DEL";
          break;
        case PROW_TEMP:
          if (wpDeleteMark[wp])                       { xLbl = ""; yLbl = ""; }
          else if (isnan(waypoints[wp].temp_c))       { xLbl = "SET"; yLbl = ""; }
          else if (waypoints[wp].temp_c <= 25.0f)     yLbl = "--";
          break;
        default: break;
      }
    } else {
      if      (settingsField == FIELD_CAL)       xLbl = "CAL";
      else if (settingsField == FIELD_TEMP)      xLbl = "OPEN";
      else if (settingsField == FIELD_PROFILE)   xLbl = "OPEN";
      else if (settingsField == FIELD_WAIT_TEMP) xLbl = "YES";
      else                                       xLbl = "+";
      yLbl = (settingsField == FIELD_WAIT_TEMP) ? "NO" : "-";
    }
    drawButtonBox(BTN_RIGHT_X, BTN_TOP_Y, xLbl, btnDown[IDX_X]);
    drawButtonBox(BTN_RIGHT_X, BTN_BOT_Y, yLbl, btnDown[IDX_Y]);
  } else if (appState == PAUSED) {
    drawButtonBox(BTN_LEFT_X, BTN_TOP_Y, "CONT", btnDown[IDX_A], 2, ST77XX_ORANGE);
    drawButtonBox(BTN_LEFT_X, BTN_BOT_Y, "HOME", btnDown[IDX_B]);
    tft.fillRoundRect(BTN_RIGHT_X, BTN_TOP_Y, BTN_W, BTN_H, 4, ST77XX_BLACK);
    tft.fillRoundRect(BTN_RIGHT_X, BTN_BOT_Y, BTN_W, BTN_H, 4, ST77XX_BLACK);
  } else {
    if (appState == IDLE) {
      strcpy(aLbl, dist_xa_steps > 0 ? "GO" : "!CAL");
      strcpy(bLbl, hasHomed ? "SET" : "HOME");
    } else {
      strcpy(aLbl, "STOP");
      strcpy(bLbl, "----");
    }
    // Physical layout (setRotation 2): A=top-left, B=bottom-left, X/Y right side (blank)
    drawButtonBox(BTN_LEFT_X, BTN_TOP_Y, aLbl, btnDown[IDX_A]);
    drawButtonBox(BTN_LEFT_X, BTN_BOT_Y, bLbl, btnDown[IDX_B]);
    tft.fillRoundRect(BTN_RIGHT_X, BTN_TOP_Y, BTN_W, BTN_H, 4, ST77XX_BLACK);
    tft.fillRoundRect(BTN_RIGHT_X, BTN_BOT_Y, BTN_W, BTN_H, 4, ST77XX_BLACK);
  }
  ipStripDirty = true;  // button backgrounds may have overwritten IP text
}

void clearContent() {
  tft.fillRect(0, DIV_TOP_Y + 1, LEFT_W, DIV_BOT_Y - DIV_TOP_Y - 1, ST77XX_BLACK);
}


// =============================================================================
// Run screen
// =============================================================================
void updateRunContent() {
  static char    prevSb[18]    = {0};
  static int32_t prevPosSteps  = INT32_MIN;
  static bool    prevWarning   = false;
  static char    prevSetBuf[20]= {0};
  static char    prevRunBuf[20]= {0};
  static int     prevAngle     = INT_MIN;
  static char    prevEndBuf[20]= {0};
  static int32_t prevFilled    = -1;

  if (runScreenDirty) {
    prevSb[0]      = '\0';
    prevPosSteps   = INT32_MIN;
    prevWarning    = true;   // force mismatch — actual warning is computed fresh below
    prevSetBuf[0]  = '\0';
    prevRunBuf[0]  = '\0';
    prevAngle      = INT_MIN;
    prevEndBuf[0]  = '\0';
    prevFilled     = -1;
    runScreenDirty = false;
  }

  char    buf[32];
  int32_t pos_steps   = stepper->getCurrentPosition();
  float   pos_um      = stepsToUm(pos_steps);
  float   actual_hz   = fabsf(stepper->getCurrentSpeedInMilliHz() / 1000.0f);
  float   actual_um_s = actual_hz * microns_per_step * stepToUmFactor();
  float   dist_xa_um  = stepsToUm(dist_xa_steps);
  bool    peelActive  = (appState == PEELING || appState == PAUSED || appState == WAITING_FOR_TEMP);

  // ---- State label ----
  const char *stateStr = "IDLE";
  uint16_t    stateCol = ST77XX_GREEN;
  switch (appState) {
    case MOVING:           stateStr = "MOVING";    stateCol = ST77XX_YELLOW; break;
    case MOVING_TO_START:  stateStr = "TO START";  stateCol = ST77XX_YELLOW; break;
    case WAITING_FOR_TEMP: stateStr = "WAIT TMP";  stateCol = ST77XX_YELLOW; break;
    case PEELING:          stateStr = "PEELING";   stateCol = ST77XX_YELLOW; break;
    case PAUSED:           stateStr = "PAUSED";    stateCol = ST77XX_ORANGE; break;
    case HOMING:           stateStr = "HOMING";    stateCol = ST77XX_CYAN;   break;
    case CAL_HOMING:       stateStr = "CAL HOME";  stateCol = ST77XX_CYAN;   break;
    case CAL_RUNNING:      stateStr = "CAL RUN";   stateCol = ST77XX_CYAN;   break;
    default: break;
  }
  char segBuf[17];
  if (peelActive && profileActive()) {   // e.g. "PEELING 3/4" — segment n of waypoints+1
    snprintf(segBuf, sizeof(segBuf), "%s %d/%d", stateStr, segmentAtSteps(pos_steps) + 1, wpCount + 1);
    stateStr = segBuf;
  }
  {
    // 16 chars × 12 px = 192 px — fits within LEFT_W=200 without overflowing into temp column
    char sb[17];
    int  len = strlen(stateStr);
    int  lp  = (16 - len) / 2;
    int  i   = 0;
    while (i < lp)       sb[i++] = ' ';
    for (int j = 0; j < len; j++) sb[i++] = stateStr[j];
    while (i < 16)       sb[i++] = ' ';
    sb[i] = '\0';
    if (strcmp(sb, prevSb) != 0) {
      tft.setTextSize(2);
      tft.setTextColor(stateCol, ST77XX_BLACK);
      tft.setCursor((LEFT_W - 16 * 12) / 2, STATE_Y);  // centre 192 px in 200 px left column
      tft.print(sb);
      memcpy(prevSb, sb, sizeof(sb));
    }
  }

  tft.setTextSize(2);

  // ---- Position (or warning) ----
  bool warning = (millis() < warningUntil);
  bool needPos = (warning != prevWarning) || (!warning && pos_steps != prevPosSteps);
  if (needPos) {
    // 16 chars from x=6 → ends at x=198, stays within LEFT_W=200
    tft.setCursor(6 + X_OFF, POS_Y);
    if (warning) {
      tft.setTextColor(ST77XX_RED, ST77XX_BLACK);
      tft.print("!CAL FIRST!     ");   // 16 chars
    } else {
      tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
      tft.print("POS:");
      tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
      snprintf(buf, sizeof(buf), "%7.1f", pos_um);
      tft.print(buf);
      tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
      tft.print("um   ");              // 5 chars: total 4+7+5=16
    }
    prevPosSteps = pos_steps;
    prevWarning  = warning;
  }

  // ---- Set speed ----
  snprintf(buf, sizeof(buf), "SET:%7.1fum/s", peelActive ? speedAtSteps(pos_steps) : speed_um_s);
  if (strcmp(buf, prevSetBuf) != 0) {
    tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
    tft.setCursor(6 + X_OFF, SETSPD_Y);
    tft.print(buf);
    memcpy(prevSetBuf, buf, sizeof(prevSetBuf));
  }

  // ---- Run speed ----
  snprintf(buf, sizeof(buf), "RUN:%7.1fum/s", actual_um_s);
  if (strcmp(buf, prevRunBuf) != 0) {
    tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
    tft.setCursor(6 + X_OFF, RUNSPD_Y);
    tft.print(buf);
    memcpy(prevRunBuf, buf, sizeof(prevRunBuf));
  }

  // ---- Angle ----
  if (angle_deg != prevAngle) {
    tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
    tft.setCursor(6 + X_OFF, ANGLE_Y);
    snprintf(buf, sizeof(buf), "ANG:%7d deg", angle_deg);
    tft.print(buf);
    prevAngle = angle_deg;
  }

  // ---- Time left for the whole peel (hh:mm:ss) — drawn in the former PLT row ----
  {
    char endBuf[20];
    if (peelActive && pos_steps < dist_xa_steps) {
      unsigned long left_s = (unsigned long)ceilf(timeToEndS(pos_steps));
      char hms[14];
      snprintf(hms, sizeof(hms), "%02lu:%02lu:%02lu", left_s / 3600UL, (left_s / 60UL) % 60UL, left_s % 60UL);
      snprintf(endBuf, sizeof(endBuf), "END:%10s ", hms);
    } else {
      snprintf(endBuf, sizeof(endBuf), "END:  --:--:-- ");
    }
    if (strcmp(endBuf, prevEndBuf) != 0) {
      tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
      tft.setCursor(6 + X_OFF, TOEND_Y);
      tft.print(endBuf);
      memcpy(prevEndBuf, endBuf, sizeof(prevEndBuf));
    }
  }

  // ---- Waypoint ticks above / below the progress bar ----
  static uint16_t prevTickRev = 0xFFFF;
  if (prevFilled < 0 || wpRev != prevTickRev) {
    tft.fillRect(BAR_X, BAR_Y - 4,     BAR_W, 4, ST77XX_BLACK);
    tft.fillRect(BAR_X, BAR_Y + BAR_H, BAR_W, 4, ST77XX_BLACK);
    if (profileActive() && dist_xa_steps > 0) {
      for (int i = 0; i < wpCount; i++) {
        int32_t s = wpSteps(i);
        if (s <= 0 || s >= dist_xa_steps) continue;
        int16_t x = BAR_X + 1 + (int16_t)((int64_t)(BAR_W - 2) * s / dist_xa_steps);
        tft.drawFastVLine(x, BAR_Y - 4,     4, ST77XX_YELLOW);
        tft.drawFastVLine(x, BAR_Y + BAR_H, 4, ST77XX_YELLOW);
      }
    }
    prevTickRev = wpRev;
  }

  // ---- Progress bar ----
  int32_t filled = 0;
  if (dist_xa_steps > 0 && pos_steps > 0) {
    filled = (int32_t)(BAR_W - 2) * pos_steps / dist_xa_steps;
    filled = constrain(filled, 0L, (int32_t)(BAR_W - 2));
  }
  if (filled != prevFilled) {
    tft.drawRect(BAR_X, BAR_Y, BAR_W, BAR_H, ST77XX_CYAN);
    tft.fillRect(BAR_X + 1,          BAR_Y + 1, filled,              BAR_H - 2, ST77XX_CYAN);
    tft.fillRect(BAR_X + 1 + filled, BAR_Y + 1, BAR_W - 2 - filled, BAR_H - 2, ST77XX_BLACK);
    prevFilled = filled;
  }
}


// =============================================================================
// Settings screen
// =============================================================================
// 6 visible rows, 22 px apart; last row ends at 170+20=190, status line at 192.
const int MENU_ROW_Y[6] = { 60, 82, 104, 126, 148, 170 };

// Keep `sel` inside the 6-row window starting at `top`.
int scrollTop(int sel, int top, int count) {
  if (sel < top)     top = sel;
  if (sel > top + 5) top = sel - 5;
  return constrain(top, 0, max(0, count - 6));
}

// ▲ / ▼ at the right edge when rows are hidden above / below the window
void drawScrollMarks(int top, int count) {
  tft.fillRect(189, MENU_ROW_Y[0] + 2, 10, 7, ST77XX_BLACK);
  tft.fillRect(189, MENU_ROW_Y[5] + 12, 10, 7, ST77XX_BLACK);
  if (top > 0)
    tft.fillTriangle(190, MENU_ROW_Y[0] + 8, 198, MENU_ROW_Y[0] + 8, 194, MENU_ROW_Y[0] + 2, ST77XX_CYAN);
  if (top + 6 < count)
    tft.fillTriangle(190, MENU_ROW_Y[5] + 12, 198, MENU_ROW_Y[5] + 12, 194, MENU_ROW_Y[5] + 18, ST77XX_CYAN);
}

void drawSettingsField(int idx, bool active) {
  int slot = idx - settingsTop;
  if (slot < 0 || slot > 5) return;
  int y = MENU_ROW_Y[slot];
  tft.fillRect(0, y, LEFT_W, 20, ST77XX_BLACK);
  char vbuf[28];
  if (active) {
    tft.setTextSize(2);
    tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK);
    tft.setCursor(6, y);
    tft.print(">");
    tft.setCursor(22, y);
    switch (idx) {
      case FIELD_PROFILE:   snprintf(vbuf, sizeof(vbuf), "PROF:%dpt %s", wpCount, profileEnabled ? "ON" : "OFF"); break;
      case FIELD_ANGLE:     snprintf(vbuf, sizeof(vbuf), "ANG: %2d deg  ", angle_deg);                       break;
      case FIELD_SPEED:     snprintf(vbuf, sizeof(vbuf), "SPD:%.1fum/s ", speed_um_s);                       break;
      case FIELD_START:     snprintf(vbuf, sizeof(vbuf), "ST: %.0fum   ", start_pos_um);                     break;
      case FIELD_CAL:       snprintf(vbuf, sizeof(vbuf), "CAL:press CAL");                                   break;
      case FIELD_TEMP:      snprintf(vbuf, sizeof(vbuf), "TEMP SETTINGS");                                   break;
      case FIELD_WAIT_TEMP: snprintf(vbuf, sizeof(vbuf), waitForTemp ? "WAIT:YES     " : "WAIT:NO      ");   break;
    }
    tft.print(vbuf);
  } else {
    tft.setTextSize(1);
    tft.setTextColor(0x8410, ST77XX_BLACK);
    tft.setCursor(16, y);
    switch (idx) {
      case FIELD_PROFILE:   snprintf(vbuf, sizeof(vbuf), "PROFILE: %d pts %s", wpCount, profileEnabled ? "ON" : "OFF"); break;
      case FIELD_ANGLE:     snprintf(vbuf, sizeof(vbuf), "ANG: %d deg", angle_deg);                      break;
      case FIELD_SPEED:     snprintf(vbuf, sizeof(vbuf), "SPD: %.1f um/s", speed_um_s);                  break;
      case FIELD_START:     snprintf(vbuf, sizeof(vbuf), "START: %.0f um", start_pos_um);                break;
      case FIELD_CAL:       snprintf(vbuf, sizeof(vbuf), "CAL (press CAL)");                             break;
      case FIELD_TEMP:      snprintf(vbuf, sizeof(vbuf), "TEMP (press OPEN)");                           break;
      case FIELD_WAIT_TEMP: snprintf(vbuf, sizeof(vbuf), waitForTemp ? "WAIT TEMP: YES" : "WAIT TEMP: NO"); break;
    }
    tft.print(vbuf);
  }
}

void drawTempSubField(int idx, bool active) {
  const int fieldY[6] = { 60, 82, 104, 126, 148, 170 };
  tft.fillRect(0, fieldY[idx], LEFT_W, 20, ST77XX_BLACK);
  char vbuf[24];
  if (active) {
    tft.setTextSize(2);
    tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK);
    tft.setCursor(6, fieldY[idx]);
    tft.print(">");
    tft.setCursor(22, fieldY[idx]);
    switch (idx) {
      case TFIELD_BACK:      snprintf(vbuf, sizeof(vbuf), "< BACK       ");                              break;
      case TFIELD_SETPOINT:  snprintf(vbuf, sizeof(vbuf), "SP: %5.1f C  ", tempSetpoint);               break;
      case TFIELD_KP:        snprintf(vbuf, sizeof(vbuf), "Kp: %5.1f    ", kp);                         break;
      case TFIELD_KI:        snprintf(vbuf, sizeof(vbuf), "Ki: %5.2f    ", ki);                          break;
      case TFIELD_KD:        snprintf(vbuf, sizeof(vbuf), "Kd: %5.0f    ", kd);                         break;
      case TFIELD_STARTSTOP: snprintf(vbuf, sizeof(vbuf), tempControlActive ? "CTRL: ON     " : "CTRL: OFF    "); break;
    }
    tft.print(vbuf);
  } else {
    tft.setTextSize(1);
    tft.setTextColor(0x8410, ST77XX_BLACK);
    tft.setCursor(16, fieldY[idx]);
    switch (idx) {
      case TFIELD_BACK:      snprintf(vbuf, sizeof(vbuf), "< BACK");                                    break;
      case TFIELD_SETPOINT:  snprintf(vbuf, sizeof(vbuf), "SP: %.1f C", tempSetpoint);                  break;
      case TFIELD_KP:        snprintf(vbuf, sizeof(vbuf), "Kp: %.1f", kp);                              break;
      case TFIELD_KI:        snprintf(vbuf, sizeof(vbuf), "Ki: %.2f", ki);                               break;
      case TFIELD_KD:        snprintf(vbuf, sizeof(vbuf), "Kd: %.0f", kd);                              break;
      case TFIELD_STARTSTOP: snprintf(vbuf, sizeof(vbuf), tempControlActive ? "CTRL: ON" : "CTRL: OFF"); break;
    }
    tft.print(vbuf);
  }
}

void drawProfileRow(int row, bool active) {
  int slot = row - profileTop;
  if (slot < 0 || slot > 5) return;
  int y = MENU_ROW_Y[slot];
  tft.fillRect(0, y, LEFT_W, 20, ST77XX_BLACK);
  int wp;
  ProfileRowKind kind = profileRowKind(row, &wp);
  bool marked = (wp >= 0 && wpDeleteMark[wp]);
  const Waypoint *w = (wp >= 0) ? &waypoints[wp] : NULL;
  char vbuf[28];
  switch (kind) {
    case PROW_BACK:   snprintf(vbuf, sizeof(vbuf), "< BACK"); break;
    case PROW_ENABLE: snprintf(vbuf, sizeof(vbuf), active ? "PROF: %s" : "PROFILE: %s", profileEnabled ? "ON" : "OFF"); break;
    case PROW_POS:    snprintf(vbuf, sizeof(vbuf), active ? "%d AT:%.0fum" : "WP%d AT: %.0f um", wp + 1, w->pos_um); break;
    case PROW_SPEED:
      if (marked)     snprintf(vbuf, sizeof(vbuf), active ? "%d V: DEL" : "WP%d SPD: DELETE", wp + 1);
      else            snprintf(vbuf, sizeof(vbuf), active ? "%d V:%.*fum/s" : "WP%d SPD: %.*f um/s",
                               wp + 1, w->speed_um_s >= 1000.0f ? 0 : 1, w->speed_um_s);
      break;
    case PROW_TEMP:
      if (isnan(w->temp_c)) snprintf(vbuf, sizeof(vbuf), active ? "%d T: --" : "WP%d TEMP: no change", wp + 1);
      else                  snprintf(vbuf, sizeof(vbuf), active ? "%d T:%.1fC" : "WP%d TEMP: %.1f C", wp + 1, w->temp_c);
      break;
    case PROW_ADD:    snprintf(vbuf, sizeof(vbuf), wpCount < MAX_WAYPOINTS ? "+ ADD POINT" : "MAX 32 PTS"); break;
  }
  if (active) {
    tft.setTextSize(2);
    tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK);
    tft.setCursor(6, y);
    tft.print(">");
    tft.setTextColor(marked ? ST77XX_RED : ST77XX_YELLOW, ST77XX_BLACK);
    tft.setCursor(22, y);
  } else {
    tft.setTextSize(1);
    tft.setTextColor(marked ? 0xA208 : (kind == PROW_ADD ? ST77XX_CYAN : 0x8410), ST77XX_BLACK);
    tft.setCursor(16, y);
  }
  tft.print(vbuf);
}

void drawSettingsHint(int) {
  tft.fillRect(0, 52, LEFT_W, 8, ST77XX_BLACK);
}


// =============================================================================
// Temperature bar column (right column, x = TCOL_X..SCREEN_W-1)
// Called every heartbeat tick (100 ms) from both run and settings screens.
// Dirty-state tracking: only repaints pixels that actually changed.
// =============================================================================
void updateTempColumn() {
  // Dirty-state: all statics start at sentinel values that force first draw.
  static int      prevFillH      = -1;
  static int      prevSpY        = -1;
  static uint16_t prevBarColor   = 0;
  static int      prevHeaterDuty = -1;
  static int      prevCtrlStatus = -1;  // 0=off 1=heat-dim 2=heat-blink 3=stable
  static float    prevTempDrawn  = NAN;
  static int      prevTempLabelY = -1;
  static bool     prevFault      = false;

  const int labelX = TBAR_X + TBAR_W + 3;  // label column starts here (right of bar)
  bool forceBarRedraw = false;

  // ---- Ctrl status (size-2, y=2) — only repaint when state changes or blink ticks ----
  int ctrlStatus;
  static bool stableState = false;
  
  if (!tempControlActive || isnan(lastTempC)) {
    stableState = false;
  } else {
    float err = fabsf(lastTempC - tempSetpoint);
    if (stableState && err > 3.0f) stableState = false;
    else if (!stableState && err <= 1.5f) stableState = true;
  }

  if (!tempControlActive) {
    ctrlStatus = 0;
  } else if (stableState) {
    ctrlStatus = 3;
  } else {
    ctrlStatus = ((millis() / 500) % 2) ? 2 : 1;
  }
  if (ctrlStatus != prevCtrlStatus) {
    tft.fillRect(TCOL_X + 1, 2, SCREEN_W - TCOL_X - 2, 16, ST77XX_BLACK);
    tft.setTextSize(2);
    tft.setCursor(TCOL_X + 2, 2);
    switch (ctrlStatus) {
      case 0: tft.setTextColor(0x8410,        ST77XX_BLACK); tft.print("OFF "); break;
      case 1: tft.setTextColor(ST77XX_BLACK,   ST77XX_BLACK); tft.print("HEAT"); break;
      case 2: tft.setTextColor(ST77XX_YELLOW,  ST77XX_BLACK); tft.print("HEAT"); break;
      case 3: tft.setTextColor(ST77XX_GREEN,   ST77XX_BLACK); tft.print("OK  "); break;
    }
    prevCtrlStatus = ctrlStatus;
  }

  // ---- Power % (size-2, y=19) — only repaint when duty changes ----
  int duty = (int)heaterDuty;
  if (duty != prevHeaterDuty) {
    char buf[12];
    snprintf(buf, sizeof(buf), "PWR:%3d%%", (int)((float)duty / 255.0f * 100.0f + 0.5f));
    tft.fillRect(TCOL_X + 1, 19, SCREEN_W - TCOL_X - 2, 16, ST77XX_BLACK);
    tft.setTextSize(2);
    tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
    tft.setCursor(TCOL_X + 2, 19);
    tft.print(buf);
    prevHeaterDuty = duty;
  }

  // ---- Setpoint line + label — only repaint when spY changes ----
  int spY = TBAR_BOT - 1 - (int)((float)(TBAR_H - 2) * constrain(tempSetpoint, 0.0f, 120.0f) / 120.0f);
  if (spY != prevSpY) {
    // Erase old line (full overhang width)
    if (prevSpY >= 0)
      tft.drawFastHLine(TBAR_X - 4, prevSpY, TBAR_W + 8, ST77XX_BLACK);
    // Clear entire label column so old temp + setpoint labels are gone
    tft.fillRect(labelX, TBAR_TOP, SCREEN_W - labelX - 1, TBAR_H, ST77XX_BLACK);
    prevTempLabelY = -1;   // force temp label redraw with updated collision check
    prevTempDrawn  = NAN;
    forceBarRedraw = true; // restore bar fill pixels overwritten by line erase

    // Draw new setpoint line (white, extends 4 px beyond bar each side)
    tft.drawFastHLine(TBAR_X - 4, spY, TBAR_W + 8, ST77XX_WHITE);

    // Setpoint label: value above the line, right of bar
    int spLabelY = constrain(spY - 17, TBAR_TOP, TBAR_BOT - 16);
    char buf[8];
    snprintf(buf, sizeof(buf), "%5.1f", tempSetpoint);
    tft.setTextSize(2);
    tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
    tft.setCursor(labelX, spLabelY);
    tft.print(buf);

    prevSpY = spY;
  }

  // ---- Fault transition ----
  bool fault = isnan(lastTempC);
  static uint8_t prevTcFault = 0;
  static const char *prevTcStatus = "";
  if (fault != prevFault || prevTcFault != tcFault || prevTcStatus != tcStatus) {
    prevTcFault = tcFault;
    prevTcStatus = tcStatus;
    forceBarRedraw = true;
    prevFault      = fault;
    prevFillH      = -1;
    prevTempLabelY = -1;
    prevTempDrawn  = NAN;
  }

  // ---- Bar fill ----
  if (!fault) {
    float    clampedT = constrain(lastTempC, 0.0f, 120.0f);
    int      fillH    = (int)((float)(TBAR_H - 2) * clampedT / 120.0f);
    int      fillY    = TBAR_BOT - 1 - fillH;
    uint16_t barColor = stableState ? ST77XX_GREEN : ST77XX_RED;

    bool needFullBar = (barColor != prevBarColor) || forceBarRedraw || (prevFillH < 0);
    if (needFullBar) {
      tft.drawRect(TBAR_X, TBAR_TOP, TBAR_W, TBAR_H, ST77XX_CYAN);
      if (fillH < TBAR_H - 2)
        tft.fillRect(TBAR_X + 1, TBAR_TOP + 1, TBAR_W - 2, TBAR_H - 2 - fillH, ST77XX_BLACK);
      if (fillH > 0)
        tft.fillRect(TBAR_X + 1, fillY, TBAR_W - 2, fillH, barColor);
      tft.drawFastHLine(TBAR_X - 4, spY, TBAR_W + 8, ST77XX_WHITE);
      prevFillH    = fillH;
      prevBarColor = barColor;
    } else if (fillH != prevFillH) {
      // Delta draw: only repaint the rows that changed
      int prevFillY = TBAR_BOT - 1 - prevFillH;
      if (fillH > prevFillH) {
        tft.fillRect(TBAR_X + 1, fillY, TBAR_W - 2, prevFillY - fillY, barColor);
      } else {
        tft.fillRect(TBAR_X + 1, prevFillY, TBAR_W - 2, fillY - prevFillY, ST77XX_BLACK);
      }
      tft.drawFastHLine(TBAR_X - 4, spY, TBAR_W + 8, ST77XX_WHITE);
      prevFillH = fillH;
    }

    // ---- Temp label (size-2, centered vertically in fill region) ----
    char tBuf[8];
    snprintf(tBuf, sizeof(tBuf), "%5.1f", lastTempC);
    bool needsRedraw = (prevTempLabelY < 0);
    if (!needsRedraw) {
      char pBuf[8];
      snprintf(pBuf, sizeof(pBuf), "%5.1f", prevTempDrawn);
      needsRedraw = (strcmp(tBuf, pBuf) != 0);
    }
    if (needsRedraw) {
      int fillCenter = fillY + fillH / 2;
      int lY = constrain(fillCenter - 8, TBAR_TOP, TBAR_BOT - 16);
      if (abs(lY - spY) < 12)
        lY = constrain(spY + 2, TBAR_TOP, TBAR_BOT - 16);

      if (prevTempLabelY >= 0 && prevTempLabelY != lY)
        tft.fillRect(labelX, prevTempLabelY, SCREEN_W - labelX - 1, 16, ST77XX_BLACK);

      tft.setTextSize(2);
      tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
      tft.setCursor(labelX, lY);
      tft.print(tBuf);
      prevTempDrawn  = lastTempC;
      prevTempLabelY = lY;
    }
  } else {
    // Fault: red fill + "FLT"
    if (forceBarRedraw) {
      tft.drawRect(TBAR_X, TBAR_TOP, TBAR_W, TBAR_H, ST77XX_CYAN);
      tft.fillRect(TBAR_X + 1, TBAR_TOP + 1, TBAR_W - 2, TBAR_H - 2, ST77XX_RED);
      tft.setTextSize(1);
      tft.setTextColor(ST77XX_WHITE, ST77XX_RED);
      tft.setCursor(TBAR_X + 2, TBAR_TOP + TBAR_H / 2 - 4);
      tft.print("FLT");
      tft.setCursor(TBAR_X + 2, TBAR_TOP + TBAR_H / 2 + 8);
      if (tcFault) tft.printf("0x%02X", (unsigned)tcFault);
      else tft.print(tcStatus);
      tft.fillRect(labelX, TBAR_TOP, SCREEN_W - labelX, TBAR_H, ST77XX_BLACK);
      tft.drawFastHLine(TBAR_X - 4, spY, TBAR_W + 8, ST77XX_WHITE);
      // Restore setpoint label (erased by the label area clear above)
      {
        char buf[8];
        snprintf(buf, sizeof(buf), "%5.1f", tempSetpoint);
        int spLabelY = constrain(spY - 17, TBAR_TOP, TBAR_BOT - 16);
        tft.setTextSize(2);
        tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
        tft.setCursor(labelX, spLabelY);
        tft.print(buf);
      }
    }
  }
}

void updateSettingsContent() {
  if (!settingsDirty) return;
  settingsDirty = false;

  if (inTempSubMenu) {
    int  curIdx    = (int)tempField;
    bool firstDraw = (prevTempFieldIdx < 0);
    if (firstDraw) {
      tft.setTextSize(2);
      tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
      tft.setCursor((LEFT_W - 8 * 12) / 2, STATE_Y);
      tft.print("TEMP SET");
      drawSettingsHint(0);
      for (int i = 0; i < 6; i++) drawTempSubField(i, i == curIdx);
    } else if (prevTempFieldIdx != curIdx) {
      drawTempSubField(prevTempFieldIdx, false);
      drawTempSubField(curIdx, true);
      drawSettingsHint(0);
    } else {
      drawTempSubField(curIdx, true);
    }
    prevTempFieldIdx = curIdx;
  } else if (inProfileSubMenu) {
    static int prevTop = -1, prevCount = -1;
    int  count     = profileRowCount();
    profileRow     = constrain(profileRow, 0, count - 1);
    profileTop     = scrollTop(profileRow, profileTop, count);
    bool firstDraw = (prevProfileRow < 0);
    if (firstDraw) {
      tft.setTextSize(2);
      tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
      tft.setCursor((LEFT_W - 8 * 12) / 2, STATE_Y);
      tft.print("PROFILE ");
      drawSettingsHint(0);
    }
    if (firstDraw || profileTop != prevTop || count != prevCount) {
      for (int r = profileTop; r < profileTop + 6; r++) {
        if (r < count) drawProfileRow(r, r == profileRow);
        else           tft.fillRect(0, MENU_ROW_Y[r - profileTop], LEFT_W, 20, ST77XX_BLACK);
      }
    } else if (prevProfileRow != profileRow) {
      drawProfileRow(prevProfileRow, false);
      drawProfileRow(profileRow, true);
    } else {
      drawProfileRow(profileRow, true);
    }
    drawScrollMarks(profileTop, count);
    char vbuf[24];
    tft.setTextSize(1);
    tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
    tft.setCursor(6, 192);
    snprintf(vbuf, sizeof(vbuf), "%2d/%d POINTS        ", wpCount, MAX_WAYPOINTS);
    tft.print(vbuf);
    prevProfileRow = profileRow;
    prevTop        = profileTop;
    prevCount      = count;
  } else {
    static int prevTop = -1;
    int  curIdx    = (int)settingsField;
    settingsTop    = scrollTop(curIdx, settingsTop, FIELD_COUNT);
    bool firstDraw = (prevSettingsFieldIdx < 0);
    if (firstDraw || settingsTop != prevTop) {
      tft.setTextSize(2);
      tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
      tft.setCursor((LEFT_W - 8 * 12) / 2, STATE_Y);
      tft.print("SETTINGS");
      drawSettingsHint(curIdx);
      for (int i = settingsTop; i < settingsTop + 6; i++) drawSettingsField(i, i == curIdx);
      char  vbuf[24];
      float dist_xa_um = stepsToUm(dist_xa_steps);
      tft.setTextSize(1);
      tft.setCursor(6, 192);
      if (dist_xa_steps > 0) {
        tft.setTextColor(ST77XX_GREEN, ST77XX_BLACK);
        snprintf(vbuf, sizeof(vbuf), "X-A: %.1f um    ", dist_xa_um);
      } else {
        tft.setTextColor(ST77XX_RED, ST77XX_BLACK);
        snprintf(vbuf, sizeof(vbuf), "NOT CALIBRATED      ");
      }
      tft.print(vbuf);
    } else if (prevSettingsFieldIdx != curIdx) {
      drawSettingsField(prevSettingsFieldIdx, false);
      drawSettingsField(curIdx, true);
      drawSettingsHint(curIdx);
    } else {
      drawSettingsField(curIdx, true);
    }
    drawScrollMarks(settingsTop, FIELD_COUNT);
    prevSettingsFieldIdx = curIdx;
    prevTop              = settingsTop;
  }
}


// =============================================================================
// WiFi signal icon  (between A and X buttons, above top divider)
//   cx=100, cy=26: centred in the 90 px gap (x=55..145) between button boxes
//   bars: 0=disconnected(X), 1=poor, 2=fair, 3=good, 4=excellent
// =============================================================================
static int rssiToBars(int rssi) {
  if (rssi == 0)  return 0;
  if (rssi > -60) return 4;
  if (rssi > -70) return 3;
  if (rssi > -80) return 2;
  return 1;
}

static void drawTopArc(int16_t cx, int16_t cy, int16_t r, uint16_t color) {
  // Bresenham upper-semicircle: draws pixels where pixel_y <= cy
  int16_t x = 0, y = r, d = 3 - 2 * r;
  while (x <= y) {
    tft.drawPixel(cx + x, cy - y, color);
    tft.drawPixel(cx - x, cy - y, color);
    tft.drawPixel(cx + y, cy - x, color);
    tft.drawPixel(cx - y, cy - x, color);
    if (d < 0) d += 4 * x + 6;
    else { d += 4 * (x - y) + 10; y--; }
    x++;
  }
}

void drawWifiIcon(int bars) {
  const int16_t cx = 100, cy = 26;  // centred between buttons (gap x=55..145, centre=100)
  tft.fillRect(cx - 14, cy - 14, 28, 18, ST77XX_BLACK);  // erase old icon

  uint16_t color;
  switch (bars) {
    case 4: case 3: color = ST77XX_GREEN;  break;
    case 2:         color = ST77XX_YELLOW; break;
    case 1:         color = ST77XX_RED;    break;
    default:        color = 0x8410;        break;  // gray = disconnected
  }

  if (bars == 0) {
    // X mark — disconnected
    tft.drawLine(cx - 7, cy - 11, cx + 7, cy - 1, color);
    tft.drawLine(cx + 7, cy - 11, cx - 7, cy - 1, color);
    return;
  }
  tft.fillCircle(cx, cy, 2, color);
  if (bars >= 2) drawTopArc(cx, cy,  5, color);
  if (bars >= 3) drawTopArc(cx, cy,  9, color);
  if (bars >= 4) drawTopArc(cx, cy, 13, color);
}


// =============================================================================
// Full UI init (called once in setup)
// =============================================================================
void initUI() {
  tft.fillScreen(ST77XX_BLACK);
  tft.drawFastHLine(0, DIV_TOP_Y, LEFT_W, ST77XX_CYAN);
  tft.drawFastHLine(0, DIV_BOT_Y, LEFT_W, ST77XX_CYAN);
  tft.drawFastVLine(TCOL_X - 1, 0, SCREEN_H, ST77XX_CYAN);  // column divider
  updateButtons();

  // Draw Version number above wifi icon
  tft.setTextSize(1);
  tft.setTextColor(0x8410, ST77XX_BLACK); // dark gray
  tft.setCursor(82, 3);
  tft.print("v4.6.0");

  drawWifiIcon(0);
  updateRunContent();
  updateTempColumn();
}


// =============================================================================
// Thermocouple supervision and heater control
// =============================================================================
bool configureThermocouple() {
  if (!thermo.begin()) return false;
  thermo.setThermocoupleType(MAX31856_TCTYPE_K);
  thermo.setNoiseFilter(MAX31856_NOISE_FILTER_50HZ);
  thermo.setConversionMode(MAX31856_CONTINUOUS);
  return true;
}

void stopHeating() {
  if (heaterDuty || tempControlActive) {
    ledcWrite(HEATER_PIN, 0);
    heaterDuty = 0;
    tempControlActive = false;
    settingsDirty = true;
  }
  tempCtrlAutoEnabled = false;
  // Cancel heat-dependent profiles even during a waypoint hold or pause.
  // A fresh reading alone must never restart the heater or resume the run.
  if (profileRunActive && runRequiresTemperature() &&
      (appState == MOVING_TO_START || appState == WAITING_FOR_TEMP ||
       appState == PEELING || appState == PAUSED)) {
    hasHomed = false;
    abortAndIdle();
    updateButtons();
  }
}

void reportTcFault(const char *reason, uint8_t status) {
  lastTempC = NAN;
  stopHeating();
  if (tcFault == status && strcmp(tcStatus, reason) == 0) return;
  tcFault = status;
  tcStatus = reason;
  Serial.printf("[TC] %s status=0x%02X DRDY=%d; heater off\n",
                reason, (unsigned)status, digitalRead(MAX_DRDY));
}

void runHeaterPid(unsigned long nowMs) {
  if (!tempControlActive) return;
  if (lastPidRunMs == 0) {
    // First tick: record timestamp, skip computation to get a valid dt next tick
    lastPidRunMs = nowMs;
  } else {
    float dt    = (nowMs - lastPidRunMs) / 1000.0f;
    lastPidRunMs = nowMs;
    float error = tempSetpoint - lastTempC;
    float duty_pct;

    if (error > PID_BAND) {
      duty_pct = 100.0f;                 // bang-bang: full power
    } else if (error < -PID_BAND) {
      duty_pct = 0.0f;                   // bang-bang: off
    } else {
      // PID zone
      float p_term = kp * error;

      pidIntegral += error * dt;
      float i_limit = 50.0f / ki;
      pidIntegral  = constrain(pidIntegral, -i_limit, i_limit);
      float i_term = ki * pidIntegral;

      float raw_deriv     = (error - pidLastError) / dt;
      pidFilteredDeriv    = 0.7f * pidFilteredDeriv + 0.3f * raw_deriv;
      float d_term        = kd * pidFilteredDeriv;
      pidLastError        = error;

      duty_pct = constrain(p_term + i_term + d_term, 0.0f, 100.0f);
    }

    heaterDuty = (uint8_t)(duty_pct * 255.0f / 100.0f + 0.5f);
    ledcWrite(HEATER_PIN, heaterDuty);
  }
}

void serviceThermocouple() {
  static unsigned long lastPollMs = 0;
  static unsigned long lastResetMs = 0;
  static bool retrying = false;
  const unsigned long now = millis();
  const unsigned long age = now - lastValidTempMs;

  // Check before accepting a late sample, even if DRDY is already asserted.
  if (age >= TC_TIMEOUT_MS && isfinite(lastTempC)) {
    reportTcFault(digitalRead(MAX_DRDY) == HIGH ? "HIGH" : "LOW", 0);
  }
  if (now - lastPollMs < TC_POLL_MS) return;
  lastPollMs = now;

  if (!tcInitialized) {
    reportTcFault("INIT", 0);
  } else {
    // OV/UV can suspend conversions. Poll status even when DRDY stays high.
    const bool ready = digitalRead(MAX_DRDY) == LOW;
    const float sample = ready ? thermo.readThermocoupleTemperature() : NAN;
    const bool released = ready && digitalRead(MAX_DRDY) == HIGH;
    const uint8_t status = thermo.readFault();
    if (status) {
      reportTcFault("FLT", status);
    } else if (released) {
      // Reading the temperature must release DRDY. Repeated reads of a stuck
      // low pin must never refresh the watchdog, even for plausible values.
      if (isfinite(sample)) {
        const bool recovered = !isfinite(lastTempC);
        lastValidTempMs = now;
        lastTempC = sample;
        tcFault = 0;
        tcStatus = "OK";
        retrying = false;
        if (sample >= HEATER_LIMIT_C) {
          const bool wasHeating = heaterDuty || tempControlActive;
          stopHeating();
          if (wasHeating) Serial.println("[TC] over temperature; heater off");
        } else {
          runHeaterPid(now);
        }
        if (recovered) Serial.println("[TC] fresh temperature available");
        return;
      }
      reportTcFault("DATA", 0);
    } else if (age >= TC_TIMEOUT_MS) {
      reportTcFault(ready ? "LOW" : "HIGH", 0);
    }
  }

  // Only a verified conversion ends the outage. A successful begin() alone
  // cannot authorize heating or restart an interrupted PID session.
  if (retrying ? now - lastResetMs >= TC_RETRY_MS : age >= TC_RESET_MS) {
    retrying = true;
    lastResetMs = now;
    Serial.println("[TC] reinitializing MAX31856");
    tcInitialized = configureThermocouple();
  }
}

// =============================================================================
// setup
// =============================================================================
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(50);  // keep parseInt from blocking 1 s per 'm'/'v' command

  // Display — VSPI defaults: SCK=18, MISO=19, MOSI=23
  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, LOW);   // keep backlight OFF until display is fully initialized
  SPI.begin(18, 19, 23, -1);
  tft.init(240, 320);
  tft.setRotation(3);
  tft.invertDisplay(false);

  // MAX31856 thermocouple amplifier (shares VSPI; SPI.begin() already called above)
  pinMode(MAX_DRDY, INPUT);
  tcInitialized = configureThermocouple();
  lastValidTempMs = millis();  // startup grace only; NAN still blocks heating

  // Heater MOSFET — LEDC 1 kHz, 8-bit, starts off (10Hz is too low for ESP32 hardware timer divider and causes interrupt/timer stalls!)
  bool heaterOk = ledcAttach(HEATER_PIN, 1000, 8);
  ledcWrite(HEATER_PIN, 0);
  Serial.printf("[heater] ledcAttach GPIO%d: %s\n", HEATER_PIN, heaterOk ? "OK" : "FAILED");

  // Buttons
  pinMode(BTN_A, INPUT_PULLUP);
  pinMode(BTN_B, INPUT_PULLUP);
  pinMode(BTN_X, INPUT_PULLUP);
  pinMode(BTN_Y, INPUT_PULLUP);
  pinMode(LIMIT_SW_X, INPUT_PULLUP);
  pinMode(LIMIT_SW_Y, INPUT_PULLUP);
  hasHomed = !digitalRead(LIMIT_SW_X);  // already at home position on boot

  // Load saved settings (also calls updateMicronsPerStep internally)
  loadPrefs();

  // Stepper (must be before initUI so getCurrentPosition() reads 0, not garbage)
  engine.init();
  stepper = engine.stepperConnectToPin(stepPinStepper);
  if (stepper) {
    stepper->setDirectionPin(dirPinStepper, false, 40);   // false = DIR LOW counts up (motor direction reversed for new PCB)
    stepper->setEnablePin(enablePinStepper, true);  // active HIGH: ENA- tied to GND, MCU drives ENA+
    stepper->setAutoEnable(false);
    stepper->disableOutputs();
    stepper->setCurrentPosition(0);
    stepper->setSpeedInMilliHz(speedUmToMilliHz(speed_um_s));
    stepper->setAcceleration(2147483647);
  }

  // Draw UI, then enable backlight so users never see the white uninitialized screen
  initUI();
  digitalWrite(TFT_BL, HIGH);

  // WiFi — non-blocking station mode; server starts once connected (see loop)
  WiFi.onEvent([](arduino_event_id_t, arduino_event_info_t info) {
    // 36 (STA_LEAVING) is the core's own retry tearing down the attempt — keep the real cause
    if (info.wifi_sta_disconnected.reason == WIFI_REASON_STA_LEAVING) return;
    wifiDiscReason = info.wifi_sta_disconnected.reason;
    wifiDiscRssi   = info.wifi_sta_disconnected.rssi;
    wifiDiscCount  = wifiDiscCount + 1;
  }, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  WiFi.mode(WIFI_STA);
  // Campus SSIDs are served by many APs: scan every channel and join the strongest,
  // instead of the first AP found (default fast scan)
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
  WiFi.setSleep(false);           // disable modem sleep — prevents periodic disconnections
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);  // 19.5 dBm max — must follow begin(): rejected before STA starts
  wifiStartMs = millis();

  delay(500);  // ESP32 UART is always ready; brief pause for USB-CDC enumeration
}


// =============================================================================
// Immediate WebSocket status push (also called by the 100 ms heartbeat)
// =============================================================================
static void buildStatusJson(char *json, size_t jsonSize) {
  unsigned long now   = millis();
  int32_t pos_steps   = stepper->getCurrentPosition();
  float pos_um        = stepsToUm(pos_steps);
  bool  peelActive    = (appState == PEELING || appState == PAUSED || appState == WAITING_FOR_TEMP);
  float actual_hz     = stepper->getCurrentSpeedInMilliHz() / 1000.0f;
  float actual_um_s   = actual_hz * microns_per_step * stepToUmFactor();
  float dist_xa_um    = stepsToUm(dist_xa_steps);
  unsigned long peel_elapsed = (appState == PEELING) ? (now - peel_start_ms) : 0UL;
  int rssi = (WiFi.status() == WL_CONNECTED) ? WiFi.RSSI() : 0;

  const char *stateStr;
  switch (appState) {
    case MOVING:           stateStr = "MOVING";     break;
    case MOVING_TO_START:  stateStr = "TO_START";   break;
    case WAITING_FOR_TEMP: stateStr = "WAIT_TEMP";  break;
    case PEELING:          stateStr = "PEELING";    break;
    case PAUSED:           stateStr = "PAUSED";     break;
    case HOMING:           stateStr = "HOMING";     break;
    case SETTINGS:         stateStr = "SETTINGS";   break;
    case CAL_HOMING:       stateStr = "CAL_HOME";   break;
    case CAL_RUNNING:      stateStr = "CAL_RUN";    break;
    default:               stateStr = "IDLE";       break;
  }

  char tempBuf[12];
  if (isnan(lastTempC)) snprintf(tempBuf, sizeof(tempBuf), "null");
  else                  snprintf(tempBuf, sizeof(tempBuf), "%.1f", lastTempC);

  snprintf(json, jsonSize,
    "{\"state\":\"%s\","
    "\"position\":%d,"
    "\"speed\":%d,"
    "\"pos_um\":%.2f,"
    "\"speed_um\":%.2f,"
    "\"speed_set\":%.1f,"
    "\"angle\":%d,"
    "\"spr\":%d,"
    "\"dist_xa_steps\":%d,"
    "\"dist_xa_um\":%.2f,"
    "\"start_pos_um\":%.1f,"
    "\"peel_elapsed_ms\":%lu,"
    "\"warning_active\":%s,"
    "\"settings_field\":%d,"
    "\"in_temp_sub\":%s,"
    "\"temp_field\":%d,"
    "\"btn\":[%s,%s,%s,%s],"
    "\"rssi\":%d,"
    "\"wifi_reason\":%u,"
    "\"wifi_disc_rssi\":%d,"
    "\"clients\":%d,"
    "\"temp_c\":%s,\"tc_status\":\"%s\",\"tc_fault\":%u,"
    "\"heater_duty\":%d,"
    "\"temp_setpoint\":%.1f,"
    "\"temp_ctrl_active\":%s,"
    "\"wait_for_temp\":%s,"
    "\"kp\":%.2f,"
    "\"ki\":%.3f,"
    "\"kd\":%.1f,"
    "\"ip\":\"%s\","
    "\"has_homed\":%s,"
    "\"speed_active\":%.1f,"
    "\"time_left_s\":%.0f,"
    "\"profile_on\":%s,"
    "\"wp_count\":%d,"
    "\"wp_seg\":%d,"
    "\"wp_rev\":%u,"
    "\"settings_top\":%d,"
    "\"in_prof_sub\":%s,"
    "\"prof_row\":%d,"
    "\"prof_top\":%d}",
    stateStr,
    (int)stepper->getCurrentPosition(),
    (int)actual_hz,
    pos_um,
    actual_um_s,
    speed_um_s,
    angle_deg,
    steps_per_rev,
    (int)dist_xa_steps,
    dist_xa_um,
    start_pos_um,
    peel_elapsed,
    (millis() < warningUntil) ? "true" : "false",
    (int)settingsField,
    inTempSubMenu ? "true" : "false",
    (int)tempField,
    btnDown[IDX_A] ? "true" : "false",
    btnDown[IDX_B] ? "true" : "false",
    btnDown[IDX_X] ? "true" : "false",
    btnDown[IDX_Y] ? "true" : "false",
    rssi,
    (unsigned)wifiDiscReason, (int)wifiDiscRssi,
    (int)ws.count(),
    tempBuf, tcStatus, (unsigned)tcFault,
    (int)heaterDuty,
    tempSetpoint,
    tempControlActive ? "true" : "false",
    waitForTemp ? "true" : "false",
    kp,
    ki,
    kd,
    wifiIpStr,
    hasHomed ? "true" : "false",
    peelActive ? speedAtSteps(pos_steps) : speed_um_s,
    (peelActive && pos_steps < dist_xa_steps) ? ceilf(timeToEndS(pos_steps)) : -1.0f,
    profileEnabled ? "true" : "false",
    (int)wpCount,
    peelActive ? segmentAtSteps(pos_steps) : 0,
    (unsigned)wpRev,
    settingsTop,
    inProfileSubMenu ? "true" : "false",
    profileRow,
    profileTop
  );

}

// Waypoint list — sent apart from the 100 ms heartbeat (up to ~800 bytes):
// on change (at most every 500 ms) and every 5 s for clients that connect later.
static void sendProfileJson() {
  char json[900];
  int n = snprintf(json, sizeof(json), "{\"type\":\"profile\",\"rev\":%u,\"on\":%s,\"wp\":[",
                   (unsigned)wpRev, profileEnabled ? "true" : "false");
  for (int i = 0; i < wpCount && n < (int)sizeof(json) - 40; i++) {
    char t[12];
    if (isnan(waypoints[i].temp_c)) snprintf(t, sizeof(t), "null");
    else                            snprintf(t, sizeof(t), "%.1f", waypoints[i].temp_c);
    n += snprintf(json + n, sizeof(json) - n, "%s[%.0f,%.1f,%s,%d]", i ? "," : "",
                  waypoints[i].pos_um, waypoints[i].speed_um_s, t, wpDeleteMark[i] ? 1 : 0);
  }
  snprintf(json + n, sizeof(json) - n, "]}");
  if (Serial && Serial.availableForWrite() >= (int)strlen(json)) Serial.println(json);
  if (ws.count() > 0) ws.textAll(json);
}


// =============================================================================
// Immediate WebSocket status push (also called by the 100 ms heartbeat)
// =============================================================================
static void sendWsJson() {
  if (ws.count() == 0) return;
  char json[1024];
  buildStatusJson(json, sizeof(json));

  if (Serial) {
    if (Serial.availableForWrite() >= strlen(json)) {
      Serial.println(json);
    }
  }
  ws.cleanupClients();
  if (ws.count() > 0) {
    bool canSend = true;
    for (AsyncWebSocketClient& c : ws.getClients()) {
      if (c.queueIsFull()) {
        canSend = false;
        break;
      }
    }
    if (canSend) ws.textAll(json);
  }
}


// =============================================================================
// loop
// =============================================================================
void loop() {
  serviceThermocouple();
  unsigned long now = millis();

  // ---- Non-blocking WiFi / web server start ------------------------------------
  static bool webServerRegistered = false;
  static wl_status_t prevWifiStatus = WL_IDLE_STATUS;
  wl_status_t wifiStatus = WiFi.status();

  if (wifiStatus != prevWifiStatus) {
    if (wifiStatus == WL_CONNECTED) {
      String ip = WiFi.localIP().toString();
      snprintf(wifiIpStr, sizeof(wifiIpStr), "WiFi: %s", ip.c_str());
      MDNS.begin("peeling");
      if (!webServerRegistered) {
        ws.onEvent(onWsEvent);
        webServer.addHandler(&ws);
        webServer.on("/", HTTP_GET, [](AsyncWebServerRequest *req){
          req->send_P(200, "text/html", HTML_PAGE);
        });
        webServer.begin();
        webServerRegistered = true;
      }
      serverStarted = true;
    } else if (prevWifiStatus == WL_CONNECTED) {
      snprintf(wifiIpStr, sizeof(wifiIpStr), "WiFi: reconnecting");
    }
    prevWifiStatus = wifiStatus;
  }

  // Report failed connection attempts on serial (at most every 5 s; non-JSON lines are ignored by the bridges)
  {
    static uint32_t prevDiscCount = 0;
    static unsigned long lastDiscLogMs = 0;
    if (wifiDiscCount != prevDiscCount && wifiStatus != WL_CONNECTED && now - lastDiscLogMs >= 5000) {
      lastDiscLogMs = now;
      Serial.printf("[wifi] '%s' failed: reason=%u (%s) rssi=%d dBm attempts=%lu\n",
                    WIFI_SSID, wifiDiscReason,
                    WiFi.disconnectReasonName((wifi_err_reason_t)wifiDiscReason),
                    wifiDiscRssi, (unsigned long)wifiDiscCount);
      prevDiscCount = wifiDiscCount;
    }
  }

  if (!serverStarted && millis() - wifiStartMs > 10000) {
    serverStarted = true;  // give up — run offline
    snprintf(wifiIpStr, sizeof(wifiIpStr), wifiDiscReason == WIFI_REASON_NO_AP_FOUND
             ? "WiFi: NO AP" : "WiFi: offline");   // NO AP = SSID not heard (out of range / wrong name)
  }

  // ---- Button processing -------------------------------------------------------
  bool virtDown[4];
  portENTER_CRITICAL(&wsMux);
  for (int i = 0; i < 4; i++) virtDown[i] = virtualBtn[i];
  portEXIT_CRITICAL(&wsMux);

  bool curDown[4] = {
    !digitalRead(BTN_A) || virtDown[IDX_A],
    !digitalRead(BTN_B) || virtDown[IDX_B],
    !digitalRead(BTN_X) || virtDown[IDX_X],
    !digitalRead(BTN_Y) || virtDown[IDX_Y]
  };

  bool btnChanged = false;
  for (int i = 0; i < 4; i++) {
    if (curDown[i] && !btnDown[i]) {
      // Press
      btnDown[i]      = true;
      btnPressAt[i]   = now;
      btnLongFired[i] = false;
      btnRepeatAt[i]  = now + LONG_PRESS_MS;
      onButtonPress(i);
      btnChanged = true;
    } else if (!curDown[i] && btnDown[i]) {
      // Release
      btnDown[i] = false;
      onButtonRelease(i);
      btnChanged = true;
    } else if (curDown[i] && btnDown[i]) {
      if (!btnLongFired[i] && now >= btnPressAt[i] + LONG_PRESS_MS) {
        // Long press fires once
        btnLongFired[i] = true;
        btnRepeatAt[i]  = now + REPEAT_MS;
        onButtonLong(i);
        btnChanged = true;
      } else if (btnLongFired[i] && now >= btnRepeatAt[i]) {
        // Repeat
        btnRepeatAt[i] = now + REPEAT_MS;
        onButtonRepeat(i);
        btnChanged = true;
      }
    }
  }
  if (btnChanged) {
    updateButtons();
    sendWsJson();   // immediate push — don't wait for 100 ms heartbeat
  }

  // ---- Limit switch polling ---------------------------------------------------
  bool curLimX = !digitalRead(LIMIT_SW_X);
  bool curLimY = !digitalRead(LIMIT_SW_Y);

  // Edge + debounce for MOVING safety abort: a switch may already be pressed when
  // a new move is commanded (e.g. right after homing), so level-only detection
  // would abort the move before the motor escapes the switch.
  if  (curLimX && !limitXPrev) limitXStableAt = now;
  else if (!curLimX)            limitXStableAt = 0;
  if  (curLimY && !limitYPrev) limitYStableAt = now;
  else if (!curLimY)            limitYStableAt = 0;
  bool xNewPress = curLimX && limitXStableAt > 0 && (now - limitXStableAt) >= LIMIT_DEBOUNCE_MS;
  bool yNewPress = curLimY && limitYStableAt > 0 && (now - limitYStableAt) >= LIMIT_DEBOUNCE_MS;
  if (xNewPress) limitXStableAt = 0;   // consume: fire once per press
  if (yNewPress) limitYStableAt = 0;
  limitXPrev = curLimX;
  limitYPrev = curLimY;

  if (appState == HOMING || appState == CAL_HOMING) {
    if (xNewPress) {                            // home-end switch triggered (edge+debounce, same as MOVING)
      stepper->stopMove();
      while (stepper->isRunning()) {}           // wait for PIO to flush buffered steps
      stepper->setCurrentPosition(0);
      if (appState == CAL_HOMING) {
        stepper->setSpeedInHz(travelSpeedHz());
        stepper->runForward();
        limitYStableAt = 0;   // discard any Y noise accumulated during homing
        limitYPrev     = false;
        appState = CAL_RUNNING;
      } else {
        hasHomed = true;
        disableMotor();
        appState = IDLE;
      }
      updateButtons();
    }
  } else if (appState == CAL_RUNNING) {
    if (yNewPress) {                            // far-end switch (GPIO 15): edge+debounce guards against motor-startup transients
      dist_xa_steps = stepper->getCurrentPosition();
      stepper->stopMove();
      while (stepper->isRunning()) {}
      disableMotor();
      saveCalibration();
      hasHomed = false;
      appState = IDLE;
      updateButtons();
    }
  } else if (appState == MOVING || appState == MOVING_TO_START || appState == WAITING_FOR_TEMP || appState == PEELING || appState == PAUSED) {
    if (xNewPress || yNewPress) {               // new contact only — not a stale press
      if (yNewPress) {
        hasHomed = false;          // at far end — need to home before settings
      } else if (xNewPress) {
        hasHomed = true;
        stepper->stopMove();
        while (stepper->isRunning()) {}
        stepper->setCurrentPosition(0);
      }
      abortAndIdle();
      updateButtons();
    }
  } else if (appState == IDLE) {
    if (xNewPress || yNewPress) {
      if (yNewPress) hasHomed = false;
      if (xNewPress) {
        hasHomed = true;
        stepper->setCurrentPosition(0);
      }
      updateButtons();
    }
  }

  // ---- Serial command parser ---------------------------------------------------
  if (Serial.available() > 0) {
    char cmd = Serial.read();
    switch (cmd) {
      case 's':
        hasHomed = false;
        abortAndIdle();
        updateButtons();
        break;
      case 'v': {
        int32_t hz = Serial.parseInt();
        if (hz > 0) stepper->setSpeedInHz(hz);
        break;
      }
      case 'm': {
        int32_t pos = Serial.parseInt();
        int32_t maxPos = dist_xa_steps > 0 ? dist_xa_steps : 239042;   // ≈28 mm at 1/64
        pos = constrain(pos, (int32_t)0, maxPos);
        appState = MOVING;
        enableMotor();
        stepper->setSpeedInHz(100);
        stepper->moveTo(pos);
        updateButtons();
        break;
      }
      case 'h': {
        // h<duty>  — set heater duty 0–255 (e.g. h128 = 50%)
        int32_t duty = Serial.parseInt();
        if (tempControlActive) {
          Serial.println("{\"error\":\"heater manual override blocked — temp control is active\"}");
        } else {
          if (duty > 0 && !heaterAllowed()) {
            Serial.println("{\"error\":\"heater blocked: temperature unavailable or over limit\"}");
            break;
          }
          duty = constrain(duty, 0, 255);
          heaterDuty = (uint8_t)duty;
          ledcWrite(HEATER_PIN, heaterDuty);
          Serial.printf("{\"heater_duty\":%d,\"heater_freq_hz\":%u}\n",
                        (int)heaterDuty, (unsigned)ledcReadFreq(HEATER_PIN));
        }
        break;
      }
      case 'b': {
        // Virtual button inject from serial bridge: bA1=pressA  bA0=releaseA
        // Format: 'b' <letter A/B/X/Y> <'1'=press / '0'=release>
        unsigned long t0 = millis();
        while (Serial.available() < 2 && millis() - t0 < 10) { /* spin ≤10 ms */ }
        if (Serial.available() >= 2) {
          char letter = (char)Serial.read();
          char state  = (char)Serial.read();
          int  idx    = -1;
          if      (letter == 'A') idx = IDX_A;
          else if (letter == 'B') idx = IDX_B;
          else if (letter == 'X') idx = IDX_X;
          else if (letter == 'Y') idx = IDX_Y;
          if (idx >= 0) {
            bool pressed = (state == '1');
            portENTER_CRITICAL(&wsMux);
            virtualBtn[idx] = pressed;
            portEXIT_CRITICAL(&wsMux);
          }
        }
        break;
      }
    }
  }

  serviceThermocouple();  // recheck after button handling and serial parsing

  // ---- State machine -----------------------------------------------------------
  switch (appState) {
    case MOVING:
      if (!stepper->isRunning()) {
        disableMotor();
        if (stepper->getCurrentPosition() != 0) {
          hasHomed = false;
        }
        appState = IDLE;
        updateButtons();
      }
      break;

    case HOMING:
      // Motor runs backward until limit switch triggers (handled in switch debounce section above)
      break;

    case MOVING_TO_START:
      // Arm peel timer on arrival
      if (startPeelAt == 0 && !stepper->isRunning()) {
        startPeelAt = now + 100;
      }
      // After 100 ms pause: enter WAITING_FOR_TEMP or start peeling immediately
      if (startPeelAt > 0 && now >= startPeelAt) {
        startPeelAt = 0;
        if (waitForTemp) {
          appState = WAITING_FOR_TEMP;
        } else {
          startPeeling();
        }
        updateButtons();
      }
      break;

    case WAITING_FOR_TEMP:
      // Start peel once temperature is within ±2 °C of setpoint
      if (tempControlActive && heaterAllowed() && fabsf(lastTempC - tempSetpoint) <= 2.0f) {
        startPeeling();
        updateButtons();
      }
      break;

    case PEELING:
      // Waypoint reached: switch speed and heater setpoint; with WAIT TEMP, hold until within ±2 °C
      if (nextWp < wpCount && stepper->getCurrentPosition() >= nextWpSteps) {
        int32_t pos = stepper->getCurrentPosition();
        bool tempChanged = false;
        while (nextWp < wpCount && wpSteps(nextWp) <= pos) {
          float t = waypoints[nextWp].temp_c;
          if (!isnan(t) && t != tempSetpoint) { tempSetpoint = t; tempChanged = true; }
          nextWp++;
        }
        nextWpSteps = (nextWp < wpCount) ? wpSteps(nextWp) : INT32_MAX;
        if (tempChanged && waitForTemp && (isnan(lastTempC) || fabsf(lastTempC - tempSetpoint) > 2.0f)) {
          stepper->stopMove();
          while (stepper->isRunning()) {}
          appState = WAITING_FOR_TEMP;   // motor stays enabled; startPeeling() continues from here
          updateButtons();
          break;
        }
        stepper->setSpeedInMilliHz(speedUmToMilliHz(speedAtSteps(pos)));
        stepper->applySpeedAcceleration();
      }
      // Motor reached dist_xa_steps
      if (!stepper->isRunning()) {
        disableMotor();
        endProfileRun();
        if (tempCtrlAutoEnabled) {
          tempControlActive   = false;
          heaterDuty          = 0;
          ledcWrite(HEATER_PIN, 0);
          tempCtrlAutoEnabled = false;
        }
        hasHomed = false;
        appState = IDLE;
        updateButtons();
      }
      break;

    default:
      break;
  }

  // ---- Periodic display + serial heartbeat (100 ms) ---------------------------
  if (now - previousMillis >= HEARTBEAT_MS) {
    previousMillis = now;

    // Screen mode transition: clear content area on mode switch
    bool needSettings = (appState == SETTINGS);
    if (needSettings != inSettingsScreen) {
      clearContent();
      inSettingsScreen = needSettings;
      settingsDirty    = true;
      if (needSettings) prevSettingsFieldIdx = -1;
      else              runScreenDirty = true;  // force full run-screen redraw
    }

    if (inSettingsScreen) {
      updateSettingsContent();
    } else {
      updateRunContent();
    }

    // Redraw dividers and temperature column (may be overwritten by clearContent)
    tft.drawFastHLine(0, DIV_TOP_Y, LEFT_W, ST77XX_CYAN);
    tft.drawFastHLine(0, DIV_BOT_Y, LEFT_W, ST77XX_CYAN);
    tft.drawFastVLine(TCOL_X - 1, 0, SCREEN_H, ST77XX_CYAN);
    updateTempColumn();

    // IP address centered between bottom buttons (run screen only, redraws only on change).
    {
      static char prevIpDrawn[32] = "\x01";  // sentinel — forces first draw
      char ipDisp[32];
      if (!inSettingsScreen) {
        const char *src = (strncmp(wifiIpStr, "WiFi: ", 6) == 0)
                          ? wifiIpStr + 6 : wifiIpStr;
        strncpy(ipDisp, src, sizeof(ipDisp) - 1);
        ipDisp[sizeof(ipDisp) - 1] = '\0';
      } else {
        ipDisp[0] = '\0';
      }
      if (strcmp(ipDisp, prevIpDrawn) != 0 || ipStripDirty) {
        ipStripDirty = false;
        // Clear only the space between the two button boxes (left column)
        const int areaX = BTN_LEFT_X + BTN_W + 1;            // 56
        const int areaW = BTN_RIGHT_X - areaX - 1;            // 89 px
        const int ipY   = BTN_BOT_Y + (BTN_H - 16) / 2;     // vertically centred (215)
        tft.fillRect(areaX, BTN_BOT_Y, areaW, BTN_H, ST77XX_BLACK);
        if (ipDisp[0] != '\0') {
          int textW = (int)strlen(ipDisp) * 12;               // textSize 2 → 12 px/char
          int textX = (BTN_LEFT_X + BTN_W + BTN_RIGHT_X - textW) / 2;
          if (textX < areaX) textX = areaX;                   // left clamp
          tft.setTextSize(2);
          tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
          tft.setCursor(textX, ipY);
          tft.print(ipDisp);
        }
        strncpy(prevIpDrawn, ipDisp, sizeof(prevIpDrawn) - 1);
        prevIpDrawn[sizeof(prevIpDrawn) - 1] = '\0';
      }
    }

    // Periodic JSON heartbeat — Serial + WebSocket broadcast
    {
      int rssi = (WiFi.status() == WL_CONNECTED) ? WiFi.RSSI() : 0;
      int currBars    = rssiToBars(rssi);
      int clientCount = (int)ws.count();
      if (currBars != prevRssiBars || clientCount != prevClientCount) {
        drawWifiIcon(currBars);
        // client count to the right of WiFi icon (icon centre cx=100, ends ~x=113)
        tft.fillRect(114, 18, 22, 10, ST77XX_BLACK);
        tft.setTextSize(1);
        tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
        tft.setCursor(116, 20);
        tft.print(clientCount);
        prevRssiBars   = currBars;
        prevClientCount = clientCount;
      }

      char json[1024];
      buildStatusJson(json, sizeof(json));

      if (Serial) Serial.println(json);
      ws.cleanupClients();
      if (ws.count() > 0) ws.textAll(json);

      static uint16_t      sentWpRev     = 0xFFFF;
      static unsigned long lastProfileMs = 0;
      if ((wpRev != sentWpRev && now - lastProfileMs >= 500) || now - lastProfileMs >= 5000) {
        sendProfileJson();
        sentWpRev     = wpRev;
        lastProfileMs = now;
      }
    }
  }
}
