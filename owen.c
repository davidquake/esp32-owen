#include <WiFi.h>
#include <WebServer.h>
#include <HTTPUpdateServer.h>
#include <Preferences.h>
#include <FS.h>
#include <LittleFS.h>
#include <FFat.h>
#include <time.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>

// ================= 用户基础配置 =================
const char* ssid     = "your wifi ssid ";
const char* password = "wifi password";

// 网页 OTA 升级账号密码（访问 http://IP/update 时验证）
const char* otaUser  = "admin";
const char* otaPass  = "123456";

// 设为 true 用虚拟模型测试；接好 LM393 模块后改为 false
#define SIMULATE_OVEN true

// 引脚定义
#define PIN_NTC_AO    1   // LM393 模拟温度输出 (AO)
#define PIN_HEATER    4   // 加热管 SSR
#define PIN_FAN       5   // 风机继电器
#define PIN_TURNTABLE 6   // 转盘继电器
#define PIN_RGB       48  // 板载 RGB 指示灯

// 1.8寸 ST7735S 屏幕 SPI 引脚（预留 MISO=13, CS=10 给后续热电偶）
#define TFT_SCLK      12
#define TFT_MISO      13
#define TFT_MOSI      11
#define TFT_CS        9
#define TFT_DC        14
#define TFT_RST       15
#define TFT_BL        16

// 安全上限温度与时间窗口
#define MAX_SAFE_TEMP 260.0f
#define PWM_WINDOW_MS 2000UL
// ================================================

Adafruit_ST7735 tft = Adafruit_ST7735(&SPI, TFT_CS, TFT_DC, TFT_RST);
WebServer server(80);
HTTPUpdateServer httpUpdater;
Preferences prefs;
fs::FS* storageFS = nullptr;

enum SysState { STATE_IDLE, STATE_SCHEDULED, STATE_RUNNING, STATE_AUTOTUNE };
SysState sysState = STATE_IDLE;

// 分段加热数据结构（最多支持 12 段，掉电保存至 NVS）
struct Stage {
  float targetTemp;
  float rampMin;
  float holdMin;
};
const int MAX_STAGES = 12;
int activeStageCount = 3;
Stage stages[MAX_STAGES] = {
  {80.0,  2.0, 2.0},
  {150.0, 3.0, 3.0},
  {180.0, 2.0, 5.0}
};

float currentTemp = 25.0f;
float activeSetpoint = 25.0f;
float pidOutput = 0.0f;

bool heaterOn = false;
bool fanOn = false;
bool turntableOn = false;

int currentStageIdx = 0;
bool inHoldPhase = false;
float stageStartTemp = 25.0f;
unsigned long phaseStartMs = 0;

int schedHour = -1;
int schedMin  = -1;

float Kp = 4.5f, Ki = 0.08f, Kd = 15.0f;
float pidIntegral = 0.0f;
float pidLastInput = 25.0f;
unsigned long lastPidMs = 0;

float tuneSetpoint = 100.0f;
bool tuneRelayHigh = true;
float tunePeakHigh = -999.0f, tunePeakLow = 999.0f;
int tuneCycleCount = 0;
unsigned long tuneLastCrossMs = 0;
float tunePuSum = 0.0f, tuneAmpSum = 0.0f;

unsigned long windowStartMs = 0;
unsigned long lastTftMs = 0;

// ================= 24小时温度历史记录（支持掉电保存） =================
struct TempRecord {
  uint32_t ts;     // Unix 时间戳
  int16_t temp10;  // 当前温度 * 10
  int16_t setp10;  // 目标温度 * 10
};
const int HISTORY_SIZE = 1440;
const uint32_t HIST_MAGIC = 0x54454D50; // "TEMP"

struct HistoryStore {
  uint32_t magic;
  int head;
  int count;
  TempRecord buf[HISTORY_SIZE];
};
HistoryStore histStore = { HIST_MAGIC, 0, 0 };

unsigned long lastLogMs = 0;
int unsavedLogCount = 0;
const unsigned long LOG_INTERVAL_MS = 60000UL; // 每 60 秒记录 1 个点

void initStorage() {
  if (LittleFS.begin(true)) {
    storageFS = &LittleFS;
    Serial.println("存储挂载成功: LittleFS");
  } else if (FFat.begin(true)) {
    storageFS = &FFat;
    Serial.println("存储挂载成功: FFat");
  } else {
    Serial.println("警告: 未找到可用文件系统分区，历史温度仅保存在内存中");
  }
}

void saveHistoryToFlash() {
  if (!storageFS) return;
  File f = storageFS->open("/history.bin", FILE_WRITE);
  if (!f) return;
  histStore.magic = HIST_MAGIC;
  f.write((uint8_t*)&histStore, sizeof(HistoryStore));
  f.close();
  unsavedLogCount = 0;
}

void loadHistoryFromFlash() {
  if (!storageFS || !storageFS->exists("/history.bin")) return;
  File f = storageFS->open("/history.bin", FILE_READ);
  if (!f) return;

  if (f.size() == sizeof(HistoryStore)) {
    f.read((uint8_t*)&histStore, sizeof(HistoryStore));
    if (histStore.magic == HIST_MAGIC && histStore.count >= 0 && histStore.count <= HISTORY_SIZE && histStore.head >= 0 && histStore.head < HISTORY_SIZE) {
      Serial.printf("已恢复历史温度记录: %d 条\n", histStore.count);
    } else {
      // 数据损坏时重置
      histStore.magic = HIST_MAGIC;
      histStore.head = 0;
      histStore.count = 0;
    }
  }
  f.close();
}

void logTemperature(bool force = false, bool flushNow = false) {
  unsigned long now = millis();
  if (!force && (now - lastLogMs < LOG_INTERVAL_MS)) return;
  lastLogMs = now;

  time_t nowSec;
  time(&nowSec);
  uint32_t ts = (nowSec > 1700000000) ? (uint32_t)nowSec : (uint32_t)(now / 1000UL);

  histStore.buf[histStore.head].ts     = ts;
  histStore.buf[histStore.head].temp10 = (int16_t)round(currentTemp * 10.0f);
  histStore.buf[histStore.head].setp10 = (int16_t)round(activeSetpoint * 10.0f);

  histStore.head = (histStore.head + 1) % HISTORY_SIZE;
  if (histStore.count < HISTORY_SIZE) histStore.count++;

  unsavedLogCount++;
  // 每 5 分钟或状态切换时落盘一次，兼顾掉电保护与 Flash 寿命
  if (flushNow || unsavedLogCount >= 5) {
    saveHistoryToFlash();
  }
}

// ================= 分段参数 NVS 掉电保存/读取 =================
void saveStagesToNVS() {
  prefs.begin("oven", false);
  prefs.putInt("stgCnt", activeStageCount);
  prefs.putBytes("stages", stages, sizeof(stages));
  prefs.end();
}

void loadStagesFromNVS() {
  prefs.begin("oven", true);
  int cnt = prefs.getInt("stgCnt", -1);
  if (cnt >= 1 && cnt <= MAX_STAGES && prefs.getBytesLength("stages") == sizeof(stages)) {
    activeStageCount = cnt;
    prefs.getBytes("stages", stages, sizeof(stages));
  }
  prefs.end();
}

// ================= 屏幕初始化与局部刷新 =================
void initDisplay() {
  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH);

  SPI.begin(TFT_SCLK, TFT_MISO, TFT_MOSI, TFT_CS);
  tft.initR(INITR_BLACKTAB); // 若花屏/反色可改 INITR_GREENTAB 或 INITR_REDTAB
  tft.setRotation(1);        // 横屏 160x128
  tft.fillScreen(ST77XX_BLACK);

  tft.drawFastHLine(0, 18, 160, 0x4208);
  tft.drawFastHLine(0, 72, 160, 0x4208);
  tft.drawFastHLine(0, 108, 160, 0x4208);

  tft.setTextSize(1);
  tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
  tft.setCursor(4, 24);  tft.print("CUR:");
  tft.setCursor(4, 52);  tft.print("SET:");
}

void drawBadge(int x, int y, const char* label, bool active, uint16_t activeColor) {
  uint16_t bg = active ? activeColor : 0x2104;
  uint16_t fg = active ? ST77XX_WHITE : 0x7BEF;
  tft.fillRoundRect(x, y, 48, 16, 3, bg);
  tft.setTextSize(1);
  tft.setTextColor(fg, bg);
  tft.setCursor(x + 8, y + 4);
  tft.print(label);
}

void updateDisplay() {
  unsigned long now = millis();
  if (now - lastTftMs < 500) return;
  lastTftMs = now;

  const char* stText = "IDLE   ";
  uint16_t stColor = 0xBDF7;
  if (sysState == STATE_SCHEDULED)      { stText = "SCHED  "; stColor = ST77XX_CYAN; }
  else if (sysState == STATE_RUNNING)   { stText = "HEATING"; stColor = ST77XX_RED; }
  else if (sysState == STATE_AUTOTUNE)  { stText = "TUNING "; stColor = ST77XX_YELLOW; }

  tft.setTextSize(1);
  tft.setTextColor(stColor, ST77XX_BLACK);
  tft.setCursor(4, 5);
  tft.print(stText);

  char timeBuf[12] = "--:--:--";
  struct tm ti;
  if (getLocalTime(&ti, 5)) {
    snprintf(timeBuf, sizeof(timeBuf), "%02d:%02d:%02d", ti.tm_hour, ti.tm_min, ti.tm_sec);
  }
  tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
  tft.setCursor(104, 5);
  tft.print(timeBuf);

  char buf[20];
  tft.setTextSize(2);
  tft.setTextColor(ST77XX_ORANGE, ST77XX_BLACK);
  tft.setCursor(34, 24);
  snprintf(buf, sizeof(buf), "%5.1f C", currentTemp);
  tft.print(buf);

  tft.setTextColor(ST77XX_GREEN, ST77XX_BLACK);
  tft.setCursor(34, 48);
  snprintf(buf, sizeof(buf), "%5.1f C", activeSetpoint);
  tft.print(buf);

  tft.setTextSize(1);
  tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
  tft.setCursor(124, 26); tft.print("PWR");
  tft.setCursor(122, 40);
  snprintf(buf, sizeof(buf), "%3.0f%%", pidOutput);
  tft.print(buf);

  tft.setTextColor(0xCE59, ST77XX_BLACK);
  tft.setCursor(4, 76);
  if (sysState == STATE_RUNNING) {
    snprintf(buf, sizeof(buf), "STG %d/%d [%s]   ", currentStageIdx + 1, activeStageCount, inHoldPhase ? "HOLD" : "RAMP");
  } else if (sysState == STATE_AUTOTUNE) {
    snprintf(buf, sizeof(buf), "TUNE CYCLE: %d/4  ", tuneCycleCount);
  } else if (sysState == STATE_SCHEDULED) {
    snprintf(buf, sizeof(buf), "START AT %02d:%02d  ", schedHour, schedMin);
  } else {
    snprintf(buf, sizeof(buf), "READY / STANDBY ");
  }
  tft.print(buf);

  drawBadge(4,   88, "HEAT", heaterOn,    ST77XX_RED);
  drawBadge(56,  88, "FAN ", fanOn,       ST77XX_BLUE);
  drawBadge(108, 88, "TURN", turntableOn, 0x05E0);

  tft.setTextSize(1);
  tft.setTextColor(0x9CD3, ST77XX_BLACK);
  tft.setCursor(4, 114);
  tft.print("IP: ");
  tft.print(WiFi.localIP());
}

// ================= 硬件抽象层 =================
void setOutputs(bool heater, bool fan, bool turntable) {
  heaterOn = heater;
  fanOn = fan;
  turntableOn = turntable;
  digitalWrite(PIN_HEATER, heater ? HIGH : LOW);
  digitalWrite(PIN_FAN, fan ? HIGH : LOW);
  digitalWrite(PIN_TURNTABLE, turntable ? HIGH : LOW);
}

void updateStatusLed() {
  switch (sysState) {
    case STATE_IDLE:      rgbLedWrite(PIN_RGB, 0, 0, 0);    break;
    case STATE_SCHEDULED: rgbLedWrite(PIN_RGB, 0, 0, 40);   break;
    case STATE_RUNNING:   rgbLedWrite(PIN_RGB, 50, 0, 0);   break;
    case STATE_AUTOTUNE:  rgbLedWrite(PIN_RGB, 50, 35, 0);  break;
  }
}

float readTemperature() {
#if SIMULATE_OVEN
  static unsigned long lastSimMs = 0;
  unsigned long now = millis();
  if (now - lastSimMs >= 200) {
    float dt = (now - lastSimMs) / 1000.0f;
    lastSimMs = now;
    float heatPower = heaterOn ? 2.8f : 0.0f;
    float cooling = (currentTemp - 25.0f) * (fanOn ? 0.015f : 0.008f);
    currentTemp += (heatPower - cooling) * dt;
    if (currentTemp < 25.0f) currentTemp = 25.0f;
  }
  return currentTemp;
#else
  uint32_t mvSum = 0;
  for (int i = 0; i < 10; i++) {
    mvSum += analogReadMilliVolts(PIN_NTC_AO);
    delay(2);
  }
  float vOut = (mvSum / 10.0f) / 1000.0f;
  const float vIn = 3.3f;
  if (vOut <= 0.05f || vOut >= vIn - 0.05f) return currentTemp;

  // 若手捏升温反而显示降温，改为: float rNtc = 10000.0f * (vIn / vOut - 1.0f);
  float rNtc = 10000.0f * vOut / (vIn - vOut);
  float steinhart = log(rNtc / 10000.0f) / 3950.0f + (1.0f / 298.15f);
  currentTemp = (1.0f / steinhart) - 273.15f;
  return currentTemp;
#endif
}

// ================= 核心控制逻辑 =================
void stopAll() {
  bool wasRunning = (sysState == STATE_RUNNING || sysState == STATE_AUTOTUNE);
  sysState = STATE_IDLE;
  pidOutput = 0.0f;
  pidIntegral = 0.0f;
  setOutputs(false, false, false);
  updateStatusLed();
  if (wasRunning) saveHistoryToFlash();
}

void startMultiStage() {
  currentStageIdx = 0;
  while (currentStageIdx < activeStageCount && stages[currentStageIdx].targetTemp <= 0.1f) {
    currentStageIdx++;
  }
  if (currentStageIdx >= activeStageCount) { stopAll(); return; }
  sysState = STATE_RUNNING;
  inHoldPhase = false;
  stageStartTemp = currentTemp;
  phaseStartMs = millis();
  pidIntegral = 0.0f;
  pidLastInput = currentTemp;
  setOutputs(false, true, true); // 开始分段加热时开启风机与转盘
  updateStatusLed();
  logTemperature(true, true);
}

void startAutoTune(float target) {
  tuneSetpoint = constrain(target, 40.0f, MAX_SAFE_TEMP - 20.0f);
  sysState = STATE_AUTOTUNE;
  tuneRelayHigh = true;
  tunePeakHigh = -999.0f;
  tunePeakLow = 999.0f;
  tuneCycleCount = 0;
  tuneLastCrossMs = 0;
  tunePuSum = 0.0f;
  tuneAmpSum = 0.0f;
  setOutputs(true, true, false);
  updateStatusLed();
}

void runPidStep(float setpoint, float input, float dtSec) {
  float error = setpoint - input;
  float pTerm = Kp * error;
  float dInput = (input - pidLastInput) / dtSec;
  float dTerm = -Kd * dInput;

  float tentativeOut = pTerm + pidIntegral + dTerm;
  if ((tentativeOut < 100.0f && error > 0) || (tentativeOut > 0.0f && error < 0)) {
    pidIntegral += Ki * error * dtSec;
    pidIntegral = constrain(pidIntegral, 0.0f, 100.0f);
  }
  pidOutput = constrain(pTerm + pidIntegral + dTerm, 0.0f, 100.0f);
  pidLastInput = input;
}

void controlLoop() {
  unsigned long now = millis();
  float temp = readTemperature();
  logTemperature();

  if (temp >= MAX_SAFE_TEMP) { stopAll(); return; }

  if (sysState == STATE_SCHEDULED) {
    struct tm timeinfo;
    if (getLocalTime(&timeinfo, 5)) {
      if (timeinfo.tm_hour == schedHour && timeinfo.tm_min == schedMin) {
        schedHour = -1; schedMin = -1;
        startMultiStage();
      }
    }
    return;
  }

  if (sysState == STATE_RUNNING) {
    Stage& st = stages[currentStageIdx];
    float elapsedMin = (now - phaseStartMs) / 60000.0f;

    if (!inHoldPhase) {
      if (st.rampMin <= 0.01f) {
        activeSetpoint = st.targetTemp;
        if (temp >= st.targetTemp - 1.0f) { inHoldPhase = true; phaseStartMs = now; }
      } else {
        float progress = constrain(elapsedMin / st.rampMin, 0.0f, 1.0f);
        activeSetpoint = stageStartTemp + (st.targetTemp - stageStartTemp) * progress;
        if (elapsedMin >= st.rampMin) { inHoldPhase = true; phaseStartMs = now; }
      }
    } else {
      activeSetpoint = st.targetTemp;
      if (elapsedMin >= st.holdMin) {
        currentStageIdx++;
        while (currentStageIdx < activeStageCount && stages[currentStageIdx].targetTemp <= 0.1f) currentStageIdx++;
        if (currentStageIdx >= activeStageCount) { stopAll(); return; }
        else { inHoldPhase = false; stageStartTemp = temp; phaseStartMs = now; }
      }
    }

    if (now - lastPidMs >= 500) {
      float dt = (now - lastPidMs) / 1000.0f;
      lastPidMs = now;
      runPidStep(activeSetpoint, temp, dt);
    }

    if (now - windowStartMs >= PWM_WINDOW_MS) windowStartMs = now;
    bool shouldHeat = (now - windowStartMs) < (unsigned long)(PWM_WINDOW_MS * (pidOutput / 100.0f));
    setOutputs(shouldHeat, true, true);
  }
  else if (sysState == STATE_AUTOTUNE) {
    activeSetpoint = tuneSetpoint;
    const float hysteresis = 1.0f;
    if (temp > tunePeakHigh) tunePeakHigh = temp;
    if (temp < tunePeakLow)  tunePeakLow = temp;

    if (tuneRelayHigh && temp > tuneSetpoint + hysteresis) {
      tuneRelayHigh = false; setOutputs(false, true, false); pidOutput = 0.0f;
    } else if (!tuneRelayHigh && temp < tuneSetpoint - hysteresis) {
      tuneRelayHigh = true; setOutputs(true, true, false); pidOutput = 100.0f;
      if (tuneLastCrossMs > 0) {
        float pu = (now - tuneLastCrossMs) / 1000.0f;
        float amp = (tunePeakHigh - tunePeakLow) / 2.0f;
        if (tuneCycleCount >= 1 && amp > 0.1f) { tunePuSum += pu; tuneAmpSum += amp; }
        tuneCycleCount++;
      }
      tuneLastCrossMs = now;
      tunePeakHigh = temp; tunePeakLow = temp;

      if (tuneCycleCount >= 4) {
        float avgPu = tunePuSum / 3.0f;
        float avgAmp = tuneAmpSum / 3.0f;
        float Ku = (4.0f * 50.0f) / (3.14159f * avgAmp);
        Kp = Ku / 2.2f; Ki = Kp / (2.2f * avgPu); Kd = Kp * (avgPu / 6.3f);
        prefs.begin("oven", false);
        prefs.putFloat("kp", Kp); prefs.putFloat("ki", Ki); prefs.putFloat("kd", Kd);
        prefs.end();
        stopAll();
      }
    }
  }
}

// ================= WebServer 网页与 API（手机自适应优化） =================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>ESP32-S3 智能温控系统</title>
<style>
  * { box-sizing: border-box; }
  body { font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif; background: #121212; color: #eee; margin: 0; padding: 12px; -webkit-tap-highlight-color: transparent; }
  .card { background: #1e1e1e; border-radius: 12px; padding: 14px; margin-bottom: 12px; max-width: 640px; margin-inline: auto; }
  .header-row { display: flex; justify-content: space-between; align-items: center; margin-bottom: 10px; }
  h2 { margin: 0; font-size: 18px; color: #fff; }
  h3 { margin: 0 0 10px 0; font-size: 16px; color: #fff; display: flex; justify-content: space-between; align-items: center; }
  .grid2 { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; }
  .metric { background: #2a2a2a; padding: 12px 8px; border-radius: 10px; text-align: center; }
  .metric-label { font-size: 12px; color: #aaa; margin-bottom: 4px; }
  .val { font-size: 26px; font-weight: 700; color: #ff9f43; }
  .val-set { color: #2ecc71; }
  .status-line { font-size: 14px; margin: 12px 0 8px; color: #ccc; line-height: 1.5; }
  .badges { display: flex; gap: 8px; flex-wrap: wrap; }
  .badge { flex: 1; text-align: center; padding: 6px 8px; border-radius: 8px; font-size: 13px; background: #2c2c2c; color: #888; font-weight: 600; }
  .on { background: #27ae60; color: #fff; }
  .btn-row { display: flex; gap: 8px; flex-wrap: wrap; margin-top: 12px; }
  button, a.btn-link { flex: 1; min-width: 120px; padding: 12px 14px; border: none; border-radius: 8px; font-size: 15px; font-weight: 600; cursor: pointer; color: #fff; text-align: center; text-decoration: none; }
  .btn-start { background: #27ae60; } .btn-stop { background: #e74c3c; } .btn-blue { background: #2980b9; } .btn-warn { background: #d35400; } .btn-gray { background: #444; }
  .btn-sm { flex: none; min-width: auto; padding: 6px 12px; font-size: 13px; }
  .btn-del { flex: none; min-width: 36px; padding: 8px 0; background: #3a2222; color: #e74c3c; font-size: 16px; border-radius: 6px; }
  .stg-head { display: grid; grid-template-columns: 38px 1fr 1fr 1fr 36px; gap: 6px; font-size: 12px; color: #999; text-align: center; margin-bottom: 6px; }
  .stg-row { display: grid; grid-template-columns: 38px 1fr 1fr 1fr 36px; gap: 6px; align-items: center; margin-bottom: 8px; }
  .stg-idx { font-size: 13px; color: #bbb; text-align: center; font-weight: 600; }
  input[type=number], input[type=time] { width: 100%; padding: 8px 4px; font-size: 16px; border-radius: 6px; border: 1px solid #444; background: #2c2c2c; color: #fff; text-align: center; }
  .inline-form { display: flex; gap: 8px; align-items: center; flex-wrap: wrap; }
  .inline-form input { flex: 1; min-width: 110px; }
  canvas { width: 100%; height: 210px; background: #161616; border-radius: 8px; display: block; }
  .legend { display: flex; justify-content: space-between; align-items: center; font-size: 12px; color: #aaa; margin-top: 8px; flex-wrap: wrap; gap: 6px; }
</style>
</head>
<body>
<div class="card">
  <div class="header-row">
    <h2>ESP32-S3 温控中心</h2>
    <span id="clock" style="font-size:13px;color:#aaa">--:--:--</span>
  </div>
  <div class="grid2">
    <div class="metric"><div class="metric-label">当前温度</div><div class="val" id="temp">-- °C</div></div>
    <div class="metric"><div class="metric-label">实时目标</div><div class="val val-set" id="setp">-- °C</div></div>
  </div>
  <div class="status-line">
    状态：<strong id="state" style="color:#fff">--</strong> &nbsp;|&nbsp; 阶段：<span id="stage">--</span> &nbsp;|&nbsp; 功率：<span id="out">0%</span>
  </div>
  <div class="badges">
    <span class="badge" id="bHeat">加热</span>
    <span class="badge" id="bFan">风机</span>
    <span class="badge" id="bTurn">转盘</span>
  </div>
  <div class="btn-row">
    <button class="btn-start" onclick="api('/api/start')">开始分段加热</button>
    <button class="btn-stop" onclick="api('/api/stop')">紧急停止</button>
  </div>
</div>

<div class="card">
  <h3>24小时温度历史 <span id="histCount" style="font-size:12px;color:#aaa;font-weight:normal"></span></h3>
  <canvas id="chart"></canvas>
  <div class="legend">
    <div><span style="color:#ff9f43">■ 实际温度</span> &nbsp; <span style="color:#2ecc71">--- 目标温度</span></div>
    <div>
      <button class="btn-gray btn-sm" onclick="loadHistory()">刷新</button>
      <button class="btn-gray btn-sm" onclick="clearHistory()">清空</button>
    </div>
  </div>
</div>

<div class="card">
  <h3>1. 分段加热设置 <span style="font-size:12px;color:#aaa;font-weight:normal">最多12段·掉电保存</span></h3>
  <div class="stg-head"><div>段</div><div>目标(°C)</div><div>升温(分)</div><div>恒温(分)</div><div></div></div>
  <div id="stageList"></div>
  <div class="btn-row">
    <button class="btn-gray" onclick="addStage()">+ 增加分段</button>
    <button class="btn-blue" onclick="saveStages()">保存分段参数</button>
  </div>
</div>

<div class="card">
  <h3>2. 定时开启分段加热 <span id="schedInfo" style="font-size:12px;color:#3498db;font-weight:normal"></span></h3>
  <div class="inline-form">
    <input id="schedTime" type="time" value="08:00">
    <button class="btn-blue" onclick="setSchedule()">设定预约</button>
  </div>
</div>

<div class="card">
  <h3>3. PID 自整定与固件升级</h3>
  <p style="font-size:13px;color:#bbb;margin:0 0 10px">当前 PID：Kp=<span id="kp">-</span> | Ki=<span id="ki">-</span> | Kd=<span id="kd">-</span></p>
  <div class="inline-form">
    <input id="tuneT" type="number" value="100" placeholder="自整定温度">
    <button class="btn-warn" onclick="startTune()">PID 自整定</button>
  </div>
  <div class="btn-row">
    <a class="btn-link btn-gray" href="/update" target="_blank">OTA 固件升级 (.bin)</a>
  </div>
</div>

<script>
const MAX_STAGES = 12;
let stageData = [[80, 2, 2]];

function api(url) { fetch(url).then(() => poll()); }

function renderStages() {
  const box = document.getElementById('stageList');
  box.innerHTML = '';
  stageData.forEach((s, i) => {
    const row = document.createElement('div');
    row.className = 'stg-row';
    row.innerHTML = `
      <div class="stg-idx">#${i + 1}</div>
      <input type="number" step="1" value="${s[0]}" onchange="stageData[${i}][0]=parseFloat(this.value)||0">
      <input type="number" step="0.5" value="${s[1]}" onchange="stageData[${i}][1]=parseFloat(this.value)||0">
      <input type="number" step="0.5" value="${s[2]}" onchange="stageData[${i}][2]=parseFloat(this.value)||0">
      <button class="btn-del" onclick="delStage(${i})">×</button>
    `;
    box.appendChild(row);
  });
}

function addStage() {
  if (stageData.length >= MAX_STAGES) { alert('最多支持 12 段'); return; }
  const last = stageData.length ? stageData[stageData.length - 1] : [100, 2, 5];
  stageData.push([last[0], 2, 5]);
  renderStages();
}

function delStage(idx) {
  if (stageData.length <= 1) { alert('至少保留 1 段'); return; }
  stageData.splice(idx, 1);
  renderStages();
}

function loadStages() {
  fetch('/api/get_stages').then(r => r.json()).then(arr => {
    if (Array.isArray(arr) && arr.length > 0) {
      stageData = arr;
      renderStages();
    }
  }).catch(() => renderStages());
}

function saveStages() {
  let q = [`cnt=${stageData.length}`];
  stageData.forEach((s, i) => {
    q.push(`t${i}=${s[0]}`);
    q.push(`r${i}=${s[1]}`);
    q.push(`h${i}=${s[2]}`);
  });
  fetch('/api/stages?' + q.join('&')).then(() => alert('分段参数已保存（掉电不丢失）'));
}

function setSchedule() {
  let v = document.getElementById('schedTime').value;
  if (!v) return;
  let [h, m] = v.split(':');
  api(`/api/schedule?h=${parseInt(h)}&m=${parseInt(m)}`);
}

function startTune() {
  let t = document.getElementById('tuneT').value;
  api(`/api/autotune?t=${t}`);
}

function clearHistory() {
  if (!confirm('确定要清空 24 小时历史温度数据吗？')) return;
  fetch('/api/clear_history').then(() => loadHistory());
}

function poll() {
  fetch('/api/status').then(r => r.json()).then(d => {
    document.getElementById('clock').innerText = d.time;
    document.getElementById('temp').innerText = d.temp.toFixed(1) + ' °C';
    document.getElementById('setp').innerText = d.setp.toFixed(1) + ' °C';
    document.getElementById('state').innerText = d.state;
    document.getElementById('stage').innerText = d.stage;
    document.getElementById('out').innerText = d.out.toFixed(0) + '%';
    document.getElementById('bHeat').className = 'badge' + (d.heat ? ' on' : '');
    document.getElementById('bFan').className  = 'badge' + (d.fan  ? ' on' : '');
    document.getElementById('bTurn').className = 'badge' + (d.turn ? ' on' : '');
    document.getElementById('kp').innerText = d.kp.toFixed(2);
    document.getElementById('ki').innerText = d.ki.toFixed(3);
    document.getElementById('kd').innerText = d.kd.toFixed(2);
    document.getElementById('schedInfo').innerText = d.sched;
  }).catch(()=>{});
}

function fmtTs(ts) {
  if (ts > 1700000000) {
    let d = new Date(ts * 1000);
    return String(d.getHours()).padStart(2,'0') + ':' + String(d.getMinutes()).padStart(2,'0');
  }
  return Math.floor(ts / 60) + 'm';
}

function loadHistory() {
  fetch('/api/history').then(r => r.json()).then(data => {
    document.getElementById('histCount').innerText = `(${data.length} 分钟)`;
    const cvs = document.getElementById('chart');
    const dpr = window.devicePixelRatio || 1;
    const rect = cvs.getBoundingClientRect();
    cvs.width = rect.width * dpr;
    cvs.height = rect.height * dpr;
    const ctx = cvs.getContext('2d');
    ctx.scale(dpr, dpr);

    const W = rect.width, H = rect.height;
    const padL = 38, padR = 12, padT = 14, padB = 24;
    const pW = W - padL - padR, pH = H - padT - padB;

    ctx.clearRect(0, 0, W, H);
    if (data.length < 2) {
      ctx.fillStyle = '#888'; ctx.font = '13px sans-serif';
      ctx.fillText('数据采集中（每分钟记录1个点）...', padL + 10, H / 2);
      return;
    }

    let minT = 1000, maxT = -1000;
    for (let p of data) {
      minT = Math.min(minT, p[1], p[2]);
      maxT = Math.max(maxT, p[1], p[2]);
    }
    minT = Math.floor(Math.max(0, minT - 5) / 10) * 10;
    maxT = Math.ceil((maxT + 5) / 10) * 10;
    if (maxT <= minT) maxT = minT + 20;

    ctx.strokeStyle = '#2d2d2d'; ctx.lineWidth = 1;
    ctx.fillStyle = '#888'; ctx.font = '11px sans-serif';
    for (let i = 0; i <= 4; i++) {
      let y = padT + pH * (i / 4);
      let val = maxT - (maxT - minT) * (i / 4);
      ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(W - padR, y); ctx.stroke();
      ctx.fillText(val.toFixed(0) + '°', 4, y + 4);
    }

    const idxs = [0, Math.floor((data.length - 1) / 2), data.length - 1];
    idxs.forEach((idx, k) => {
      let x = padL + (idx / (data.length - 1)) * pW;
      let txt = fmtTs(data[idx][0]);
      ctx.fillText(txt, k === 2 ? x - 30 : (k === 1 ? x - 14 : x), H - 6);
    });

    ctx.strokeStyle = '#2ecc71'; ctx.lineWidth = 1.5; ctx.setLineDash([4, 4]);
    ctx.beginPath();
    data.forEach((p, i) => {
      let x = padL + (i / (data.length - 1)) * pW;
      let y = padT + pH * (1 - (p[2] - minT) / (maxT - minT));
      if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    });
    ctx.stroke();

    ctx.setLineDash([]); ctx.strokeStyle = '#ff9f43'; ctx.lineWidth = 2;
    ctx.beginPath();
    data.forEach((p, i) => {
      let x = padL + (i / (data.length - 1)) * pW;
      let y = padT + pH * (1 - (p[1] - minT) / (maxT - minT));
      if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    });
    ctx.stroke();
  }).catch(()=>{});
}

window.addEventListener('resize', loadHistory);
setInterval(poll, 1000);
setInterval(loadHistory, 60000);
loadStages();
poll();
loadHistory();
</script>
</body>
</html>
)rawliteral";

void handleStatus() {
  const char* stateStr = "待机";
  if (sysState == STATE_SCHEDULED) stateStr = "预约等待中";
  else if (sysState == STATE_RUNNING) stateStr = "分段加热中";
  else if (sysState == STATE_AUTOTUNE) stateStr = "PID自整定中";

  char stageBuf[32] = "-";
  if (sysState == STATE_RUNNING) {
    snprintf(stageBuf, sizeof(stageBuf), "第%d/%d段(%s)", currentStageIdx + 1, activeStageCount, inHoldPhase ? "恒温" : "升温");
  } else if (sysState == STATE_AUTOTUNE) {
    snprintf(stageBuf, sizeof(stageBuf), "周期 %d/4", tuneCycleCount);
  }

  char timeBuf[16] = "--:--:--";
  struct tm ti;
  if (getLocalTime(&ti, 5)) {
    snprintf(timeBuf, sizeof(timeBuf), "%02d:%02d:%02d", ti.tm_hour, ti.tm_min, ti.tm_sec);
  }

  char schedBuf[24] = "未预约";
  if (sysState == STATE_SCHEDULED) {
    snprintf(schedBuf, sizeof(schedBuf), "已预约 %02d:%02d", schedHour, schedMin);
  }

  char json[384];
  snprintf(json, sizeof(json),
    "{\"time\":\"%s\",\"temp\":%.2f,\"setp\":%.2f,\"state\":\"%s\",\"stage\":\"%s\","
    "\"out\":%.1f,\"heat\":%s,\"fan\":%s,\"turn\":%s,\"kp\":%.3f,\"ki\":%.4f,\"kd\":%.3f,\"sched\":\"%s\"}",
    timeBuf, currentTemp, activeSetpoint, stateStr, stageBuf, pidOutput,
    heaterOn ? "true" : "false", fanOn ? "true" : "false", turntableOn ? "true" : "false",
    Kp, Ki, Kd, schedBuf);

  server.send(200, "application/json", json);
}

void handleGetStages() {
  char buf[512];
  int pos = 0;
  pos += snprintf(buf + pos, sizeof(buf) - pos, "[");
  for (int i = 0; i < activeStageCount; i++) {
    pos += snprintf(buf + pos, sizeof(buf) - pos, "%s[%.1f,%.1f,%.1f]",
                    (i == 0 ? "" : ","), stages[i].targetTemp, stages[i].rampMin, stages[i].holdMin);
  }
  snprintf(buf + pos, sizeof(buf) - pos, "]");
  server.send(200, "application/json", buf);
}

void handleHistory() {
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "application/json", "");
  server.sendContent("[");

  int startIdx = (histStore.count == HISTORY_SIZE) ? histStore.head : 0;
  char chunk[512];
  int pos = 0;

  for (int i = 0; i < histStore.count; i++) {
    int idx = (startIdx + i) % HISTORY_SIZE;
    TempRecord& rec = histStore.buf[idx];
    pos += snprintf(chunk + pos, sizeof(chunk) - pos, "%s[%u,%.1f,%.1f]",
                    (i == 0 ? "" : ","), rec.ts, rec.temp10 / 10.0f, rec.setp10 / 10.0f);
    if (pos > 440) {
      server.sendContent(chunk);
      pos = 0;
    }
  }
  if (pos > 0) server.sendContent(chunk);
  server.sendContent("]");
  server.sendContent("");
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_HEATER, OUTPUT);
  pinMode(PIN_FAN, OUTPUT);
  pinMode(PIN_TURNTABLE, OUTPUT);
  stopAll();

  initDisplay();
  initStorage();
  loadHistoryFromFlash();
  loadStagesFromNVS();

  prefs.begin("oven", true);
  Kp = prefs.getFloat("kp", 4.5f);
  Ki = prefs.getFloat("ki", 0.08f);
  Kd = prefs.getFloat("kd", 15.0f);
  prefs.end();

  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK);
  tft.setCursor(4, 114);
  tft.print("Connecting WiFi...");

  while (WiFi.status() != WL_CONNECTED) { delay(500); Serial.print("."); }
  Serial.printf("\n已连接！网页地址: http://%s\n", WiFi.localIP().toString().c_str());

  configTime(8 * 3600, 0, "ntp.aliyun.com", "pool.ntp.org");
  httpUpdater.setup(&server, "/update", otaUser, otaPass);

  server.on("/", []() { server.send_P(200, "text/html", INDEX_HTML); });
  server.on("/api/status", handleStatus);
  server.on("/api/get_stages", handleGetStages);
  server.on("/api/history", handleHistory);
  server.on("/api/clear_history", []() {
    histStore.head = 0;
    histStore.count = 0;
    saveHistoryToFlash();
    server.send(200, "text/plain", "OK");
  });
  server.on("/api/start", []() { startMultiStage(); server.send(200, "text/plain", "OK"); });
  server.on("/api/stop",  []() { stopAll(); server.send(200, "text/plain", "OK"); });

  server.on("/api/stages", []() {
    if (server.hasArg("cnt")) {
      int cnt = constrain(server.arg("cnt").toInt(), 1, MAX_STAGES);
      activeStageCount = cnt;
      for (int i = 0; i < cnt; i++) {
        stages[i].targetTemp = server.arg("t" + String(i)).toFloat();
        stages[i].rampMin    = server.arg("r" + String(i)).toFloat();
        stages[i].holdMin    = server.arg("h" + String(i)).toFloat();
      }
      saveStagesToNVS();
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/schedule", []() {
    if (server.hasArg("h") && server.hasArg("m")) {
      stopAll();
      schedHour = server.arg("h").toInt();
      schedMin  = server.arg("m").toInt();
      sysState = STATE_SCHEDULED;
      updateStatusLed();
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/autotune", []() {
    float t = server.hasArg("t") ? server.arg("t").toFloat() : 100.0f;
    startAutoTune(t);
    server.send(200, "text/plain", "OK");
  });

  server.begin();
  logTemperature(true, true);
}

void loop() {
  server.handleClient();
  controlLoop();
  updateDisplay();
}
