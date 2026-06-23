# ESP32 + Arduino Uno 雙板融合自走車 實作計畫

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 把現有單板 ESP32 自走車改成「ESP32 大腦（WiFi 熱點 + 網頁面板）+ Arduino Uno 驅動板（馬達/感測器/閉迴圈）」的雙板架構，並提供可實際操控車子的網頁介面。

**Architecture:** ESP32 開 WiFi AP 熱點、用內建 `WebServer` 服務一頁控制面板，把使用者操作透過 UART2 轉發給 Arduino Uno；Uno 保留現有避障/循跡閉迴圈與模式狀態機，指令來源由內建藍牙改為來自 ESP32 的 `SoftwareSerial`，並每 150ms 回傳遙測。

**Tech Stack:** Arduino C++（ESP32 core 的 `WiFi.h`/`WebServer.h`/`HardwareSerial`；Uno 的 `SoftwareSerial` + `analogWrite`）；前端原生 HTML/CSS/JS（內嵌於 ESP32 sketch 的 PROGMEM）。

**環境備註：**
- 本機**無 `arduino-cli`**：每個 sketch 的編譯驗證由使用者在 Arduino IDE 按 *Verify/Compile (Ctrl+R)* 完成；計畫提供逐步審查檢查表。
- 本專案**非 git repo**：以「檢查點（請使用者編譯/檢視）」取代 commit。

---

## 檔案結構

```
smart_logistics_lightning_maixiang/                       # 既有 standalone ESP32 單板版（本計畫不動，保留當備援）
esp32_brain_lightning_maixiang/
  └─ esp32_brain_lightning_maixiang.ino                   # 新：ESP32 大腦（WiFi AP + WebServer + UART2 + 內嵌網頁）
uno_driver_lightning_maixiang/
  └─ uno_driver_lightning_maixiang.ino                    # 新：Uno 驅動（馬達 + 感測器 + 避障/循跡 + SoftwareSerial）
CLAUDE.md                                                 # 更新為雙板架構與接線
```

職責邊界：
- **Uno sketch**：唯一碰實體馬達/感測器的程式；所有即時閉迴圈在此；對外只認 UART 文字協定。
- **ESP32 sketch**：唯一碰 WiFi/HTTP 的程式；不含任何馬達/感測器邏輯，只做「網頁 ⇄ UART」轉譯與遙測快取。
- **網頁**：純前端，只透過 4 個 HTTP 端點與 ESP32 互動。

---

## UART 文字協定（共享契約，9600 baud, 8N1，皆以 `\n` 結尾）

- **ESP32 → Uno**
  - 單字元命令：`M` `O` `T` `F` `B` `L` `R` `S`（語意沿用現有專案）
  - 比例驅動：`=<left>,<right>`，例如 `=180,-120`（left/right ∈ -255..255，僅手動模式生效）
- **Uno → ESP32**
  - 遙測：`#<mode>,<dist>,<lineL>,<lineR>`，例如 `#1,34,0,1`（mode 0/1/2；dist=cm，0 表逾時；lineL/lineR=0/1）
- 兩端皆以換行為框界、忽略未知/不完整行、緩衝區設上限防溢位。

---

## Task 1: Arduino Uno 驅動 sketch

**Files:**
- Create: `uno_driver_lightning_maixiang/uno_driver_lightning_maixiang.ino`

- [ ] **Step 1: 建立 Uno sketch 檔案，貼入完整程式碼**

```cpp
/*
  智能閃電麥香 - 智慧物流自走車 Arduino Uno 驅動韌體（雙板架構）

  角色：Uno 專心驅動馬達、讀感測器，並在本地跑避障/循跡閉迴圈。
        指令來源是「ESP32 大腦」透過 UART（SoftwareSerial）下達的文字命令。

  Uno 接線表：
    L9110 左馬達 A-IA / A-IB -> D5 / D6 (PWM)
    L9110 右馬達 B-IA / B-IB -> D9 / D3 (PWM)
    HC-SR04P    Trig / Echo  -> D7 / D8
    TCRT5000    左 / 右 OUT  -> D12 / D4
    ESP32 連線   RX <- / TX -> -> D10 / D11 (SoftwareSerial)

  ⚠️ 準位轉換：ESP32 是 3.3V 邏輯、Uno 是 5V。
     - ESP32 GPIO17(TX,3.3V) -> Uno D10(RX)：可直接接（Uno 把 3.3V 當 HIGH）。
     - Uno D11(TX,5V) -> ESP32 GPIO16(RX,3.3V)：必須降壓（1kΩ+2kΩ 分壓或邏輯準位轉換板），否則可能燒壞 ESP32！
     - 兩板 GND 必須共地。

  UART 文字協定（9600 baud，皆以 \n 結尾）：
    收：M/O/T/F/B/L/R/S（單字元）、=<left>,<right>（比例驅動）
    送：#<mode>,<dist>,<lineL>,<lineR>（每 150ms 遙測）
*/

#include <SoftwareSerial.h>

// ===== 腳位設定 =====
const byte LEFT_MOTOR_AIA_PIN  = 5;
const byte LEFT_MOTOR_AIB_PIN  = 6;
const byte RIGHT_MOTOR_BIA_PIN = 9;
const byte RIGHT_MOTOR_BIB_PIN = 3;

const byte ULTRASONIC_TRIG_PIN = 7;
const byte ULTRASONIC_ECHO_PIN = 8;

const byte TRACKING_LEFT_PIN  = 12;
const byte TRACKING_RIGHT_PIN = 4;

const byte ESP_LINK_RX_PIN = 10;  // 接 ESP32 TX
const byte ESP_LINK_TX_PIN = 11;  // 接 ESP32 RX（需降壓）

// ===== 行為參數 =====
const byte MANUAL_SPEED        = 180;
const byte AUTO_SPEED          = 155;
const byte TURN_SPEED          = 160;
const byte BACKWARD_SPEED      = 145;
const byte TRACKING_SPEED      = 135;
const byte TRACKING_TURN_SPEED = 130;

const int           OBSTACLE_DISTANCE_CM    = 20;
const unsigned long ULTRASONIC_TIMEOUT_US   = 25000UL;
const unsigned long AVOID_STOP_MS           = 60;
const unsigned long AVOID_BACKWARD_MS       = 180;
const unsigned long AVOID_TURN_MS           = 220;
const unsigned long COMMAND_SERVICE_STEP_MS = 10;
const unsigned long TELEMETRY_INTERVAL_MS   = 150;

// 多數 TCRT5000 比較器模組偵測到黑線時輸出 LOW；若你的模組相反，改成 HIGH。
const byte LINE_DETECTED_LEVEL = LOW;

enum DriveMode {
  MODE_MANUAL,
  MODE_OBSTACLE_AVOIDANCE,
  MODE_LINE_TRACKING
};

SoftwareSerial linkToEsp(ESP_LINK_RX_PIN, ESP_LINK_TX_PIN);
DriveMode activeMode = MODE_MANUAL;

// 命令行緩衝（夠裝 "=255,-255" 這種最長命令）
char lineBuf[16];
byte lineLen = 0;

unsigned long lastTelemetryMs = 0;

char normalizeCommand(char rawCommand) {
  if (rawCommand >= 'a' && rawCommand <= 'z') {
    return rawCommand - ('a' - 'A');
  }
  return rawCommand;
}

void setLeftMotor(int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    analogWrite(LEFT_MOTOR_AIA_PIN, speed);
    analogWrite(LEFT_MOTOR_AIB_PIN, 0);
  } else if (speed < 0) {
    analogWrite(LEFT_MOTOR_AIA_PIN, 0);
    analogWrite(LEFT_MOTOR_AIB_PIN, -speed);
  } else {
    analogWrite(LEFT_MOTOR_AIA_PIN, 0);
    analogWrite(LEFT_MOTOR_AIB_PIN, 0);
  }
}

void setRightMotor(int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    analogWrite(RIGHT_MOTOR_BIA_PIN, speed);
    analogWrite(RIGHT_MOTOR_BIB_PIN, 0);
  } else if (speed < 0) {
    analogWrite(RIGHT_MOTOR_BIA_PIN, 0);
    analogWrite(RIGHT_MOTOR_BIB_PIN, -speed);
  } else {
    analogWrite(RIGHT_MOTOR_BIA_PIN, 0);
    analogWrite(RIGHT_MOTOR_BIB_PIN, 0);
  }
}

void stopMotors() {
  setLeftMotor(0);
  setRightMotor(0);
}

void driveForward(byte speed)  { setLeftMotor(speed);  setRightMotor(speed); }
void driveBackward(byte speed) { setLeftMotor(-speed); setRightMotor(-speed); }
void turnLeft(byte speed)      { setLeftMotor(-speed); setRightMotor(speed); }
void turnRight(byte speed)     { setLeftMotor(speed);  setRightMotor(-speed); }

long readUltrasonicDistanceCm() {
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(ULTRASONIC_TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);

  unsigned long durationUs = pulseIn(ULTRASONIC_ECHO_PIN, HIGH, ULTRASONIC_TIMEOUT_US);
  if (durationUs == 0) {
    return 0;
  }
  return durationUs / 58L;
}

bool isLineDetected(byte trackingPin) {
  return digitalRead(trackingPin) == LINE_DETECTED_LEVEL;
}

// 每 150ms 送一行遙測給 ESP32：#mode,dist,lineL,lineR
void sendTelemetryIfDue() {
  unsigned long now = millis();
  if (now - lastTelemetryMs < TELEMETRY_INTERVAL_MS) return;
  lastTelemetryMs = now;

  long dist = readUltrasonicDistanceCm();
  int lineL = isLineDetected(TRACKING_LEFT_PIN) ? 1 : 0;
  int lineR = isLineDetected(TRACKING_RIGHT_PIN) ? 1 : 0;

  linkToEsp.print('#');
  linkToEsp.print((int)activeMode);
  linkToEsp.print(',');
  linkToEsp.print(dist);
  linkToEsp.print(',');
  linkToEsp.print(lineL);
  linkToEsp.print(',');
  linkToEsp.print(lineR);
  linkToEsp.print('\n');
}

// 處理單字元命令（沿用原專案語意；S 為最高優先權安全命令）
void processSingleCommand(char rawCommand) {
  char command = normalizeCommand(rawCommand);

  if (command == 'S') {
    activeMode = MODE_MANUAL;
    stopMotors();
    return;
  }

  switch (command) {
    case 'M': activeMode = MODE_MANUAL;            stopMotors(); break;
    case 'O': activeMode = MODE_OBSTACLE_AVOIDANCE; stopMotors(); break;
    case 'T': activeMode = MODE_LINE_TRACKING;      stopMotors(); break;
    case 'F': if (activeMode == MODE_MANUAL) driveForward(MANUAL_SPEED);  break;
    case 'B': if (activeMode == MODE_MANUAL) driveBackward(MANUAL_SPEED); break;
    case 'L': if (activeMode == MODE_MANUAL) turnLeft(TURN_SPEED);        break;
    case 'R': if (activeMode == MODE_MANUAL) turnRight(TURN_SPEED);       break;
    default: break;  // 未知命令忽略，避免雜訊造成不可預期動作
  }
}

// 解析 "=left,right" 比例驅動；僅手動模式生效
void processDriveCommand(char *body) {
  char *comma = strchr(body, ',');
  if (comma == NULL) return;
  *comma = '\0';
  int left  = constrain(atoi(body), -255, 255);
  int right = constrain(atoi(comma + 1), -255, 255);
  if (activeMode == MODE_MANUAL) {
    setLeftMotor(left);
    setRightMotor(right);
  }
}

void processCommandLine(char *line) {
  if (line[0] == '\0') return;
  if (line[0] == '=') {
    processDriveCommand(line + 1);
  } else {
    processSingleCommand(line[0]);
  }
}

// 從 ESP32 讀命令；以換行為框界，溢位則丟棄該行
void readEspCommands() {
  while (linkToEsp.available() > 0) {
    char c = linkToEsp.read();
    if (c == '\n' || c == '\r') {
      lineBuf[lineLen] = '\0';
      processCommandLine(lineBuf);
      lineLen = 0;
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    } else {
      lineLen = 0;  // 過長行：保護緩衝
    }
  }
}

// 自動行為等待期間仍持續讀命令與送遙測，確保可隨時被打斷
bool serviceCommandsFor(DriveMode expectedMode, unsigned long durationMs) {
  unsigned long startMs = millis();
  while (millis() - startMs < durationMs) {
    readEspCommands();
    sendTelemetryIfDue();
    if (activeMode != expectedMode) {
      return true;
    }
    delay(COMMAND_SERVICE_STEP_MS);
  }
  return false;
}

void runObstacleAvoidance() {
  long distanceCm = readUltrasonicDistanceCm();

  if (distanceCm == 0 || distanceCm > OBSTACLE_DISTANCE_CM) {
    driveForward(AUTO_SPEED);
    return;
  }

  stopMotors();
  if (serviceCommandsFor(MODE_OBSTACLE_AVOIDANCE, AVOID_STOP_MS)) return;

  driveBackward(BACKWARD_SPEED);
  if (serviceCommandsFor(MODE_OBSTACLE_AVOIDANCE, AVOID_BACKWARD_MS)) return;

  turnRight(TURN_SPEED);
  if (serviceCommandsFor(MODE_OBSTACLE_AVOIDANCE, AVOID_TURN_MS)) return;

  stopMotors();
}

void runLineTracking() {
  bool leftOnLine  = isLineDetected(TRACKING_LEFT_PIN);
  bool rightOnLine = isLineDetected(TRACKING_RIGHT_PIN);

  if (leftOnLine && rightOnLine) {
    driveForward(TRACKING_SPEED);
  } else if (leftOnLine) {
    turnLeft(TRACKING_TURN_SPEED);
  } else if (rightOnLine) {
    turnRight(TRACKING_TURN_SPEED);
  } else {
    stopMotors();  // 找不到線先停車，避免離開展示區
  }
}

void setup() {
  pinMode(LEFT_MOTOR_AIA_PIN, OUTPUT);
  pinMode(LEFT_MOTOR_AIB_PIN, OUTPUT);
  pinMode(RIGHT_MOTOR_BIA_PIN, OUTPUT);
  pinMode(RIGHT_MOTOR_BIB_PIN, OUTPUT);

  pinMode(ULTRASONIC_TRIG_PIN, OUTPUT);
  pinMode(ULTRASONIC_ECHO_PIN, INPUT);

  pinMode(TRACKING_LEFT_PIN,  INPUT);
  pinMode(TRACKING_RIGHT_PIN, INPUT);

  stopMotors();

  linkToEsp.begin(9600);  // 與 ESP32 的 UART
  Serial.begin(9600);     // USB 偵錯（可選）
}

void loop() {
  readEspCommands();
  sendTelemetryIfDue();

  switch (activeMode) {
    case MODE_MANUAL:
      // 手動模式下馬達狀態由 F/B/L/R/S 與 =l,r 命令決定，這裡不主動改變
      break;
    case MODE_OBSTACLE_AVOIDANCE:
      runObstacleAvoidance();
      break;
    case MODE_LINE_TRACKING:
      runLineTracking();
      break;
  }

  delay(10);
}
```

- [ ] **Step 2: 編譯驗證（使用者）**

在 Arduino IDE 開啟 `uno_driver_lightning_maixiang.ino`，選 *Board: Arduino Uno*，按 *Verify/Compile (Ctrl+R)*。
Expected: 編譯成功、0 error（`SoftwareSerial` 為 IDE 內建，無需安裝）。

- [ ] **Step 3: 審查檢查表（自我審查）**
  - 馬達/感測器腳位與 CLAUDE.md Uno 腳位表一致。
  - `processDriveCommand` 對逗號缺失、超界值有處理（`strchr` 回 NULL 即略過；`constrain` 夾限）。
  - `readEspCommands` 緩衝溢位有保護（`lineLen < sizeof(lineBuf)-1`）。
  - `S` 為最高優先權；`=l,r` 僅手動模式生效。
  - `serviceCommandsFor` 內有 `sendTelemetryIfDue()`，維修長動作時遙測不中斷。

- [ ] **Step 4: 檢查點** — 請使用者確認編譯通過再進下一個 Task。

---

## Task 2: ESP32 大腦 sketch（WiFi AP + UART + HTTP 端點）

**Files:**
- Create: `esp32_brain_lightning_maixiang/esp32_brain_lightning_maixiang.ino`

> 本 Task 先建立檔案與「韌體骨架」（不含網頁字串），Task 3 再把網頁 HTML 填入 `INDEX_HTML`。為讓 Task 2 可獨立編譯，先放一個最小 `INDEX_HTML` 佔位字串，Task 3 取代之。

- [ ] **Step 1: 建立 ESP32 sketch 檔案，貼入完整韌體骨架**

```cpp
/*
  智能閃電麥香 - 智慧物流自走車 ESP32 大腦韌體（雙板架構）

  角色：ESP32 開 WiFi AP 熱點、用內建 WebServer 服務網頁控制面板，
        把使用者操作透過 UART2 轉發給 Arduino Uno，並接收 Uno 回傳的遙測。

  ESP32（DevKit v1 / ESP-WROOM-32）接線：
    UART2 TX  -> GPIO17 -> Uno D10 (RX)          可直接接
    UART2 RX  <- GPIO16 <- Uno D11 (TX) 需降壓！  1kΩ+2kΩ 分壓或邏輯準位板
    GND       <-> Uno GND                        必須共地
    避開 GPIO 6–11（內部 SPI Flash）

  使用方式：
    1. 手機/筆電 WiFi 連到熱點（SSID 見下方常數，密碼同），
    2. 瀏覽器開 http://192.168.4.1/ 即可操控。

  UART 文字協定（9600 baud，皆以 \n 結尾）：
    送 Uno：M/O/T/F/B/L/R/S、=<left>,<right>
    收 Uno：#<mode>,<dist>,<lineL>,<lineR>
*/

#include <WiFi.h>
#include <WebServer.h>

// ===== WiFi AP 設定（可改）=====
const char *AP_SSID = "Lightning-Maixiang";
const char *AP_PASS = "12345678";  // 至少 8 碼，否則 softAP 會開放或失敗

// ===== UART2 與 Uno 通訊腳位 =====
const int UNO_LINK_RX_PIN = 16;  // 接 Uno D11（需降壓）
const int UNO_LINK_TX_PIN = 17;  // 接 Uno D10
const unsigned long UNO_LINK_BAUD = 9600;

const unsigned long TELEMETRY_STALE_MS = 1000;  // 超過此時間沒收到遙測視為斷線

WebServer server(80);
HardwareSerial UnoLink(2);  // 使用 ESP32 的 UART2

// ===== 遙測快取（由 Uno 回傳更新）=====
int  gMode  = 0;
long gDist  = 0;
int  gLineL = 0;
int  gLineR = 0;
unsigned long gLastTelemetryMs = 0;

// 遙測接收緩衝
char telBuf[24];
byte telLen = 0;

// 網頁內容（Task 3 取代為完整面板）
const char INDEX_HTML[] PROGMEM = R"rawhtml(<!DOCTYPE html><html><body>placeholder</body></html>)rawhtml";

void sendToUno(const String &msg) {
  UnoLink.print(msg);
  UnoLink.print('\n');
}

// ---- HTTP 端點 ----
void handleRoot() {
  server.send_P(200, "text/html", INDEX_HTML);
}

void handleCmd() {
  if (!server.hasArg("c")) { server.send(400, "text/plain", "missing c"); return; }
  String c = server.arg("c");
  if (c.length() != 1 || strchr("MOTFBLRS", c[0]) == NULL) {
    server.send(400, "text/plain", "bad c");
    return;
  }
  sendToUno(String(c[0]));
  server.send(200, "text/plain", "ok");
}

void handleDrive() {
  int left  = constrain(server.arg("l").toInt(), -255, 255);
  int right = constrain(server.arg("r").toInt(), -255, 255);
  sendToUno("=" + String(left) + "," + String(right));
  server.send(200, "text/plain", "ok");
}

void handleStatus() {
  bool stale = (millis() - gLastTelemetryMs) > TELEMETRY_STALE_MS;
  String json = "{";
  json += "\"mode\":"  + String(gMode)  + ",";
  json += "\"dist\":"  + String(stale ? -1 : gDist) + ",";
  json += "\"lineL\":" + String(gLineL) + ",";
  json += "\"lineR\":" + String(gLineR) + ",";
  json += "\"link\":"  + String(stale ? 0 : 1);
  json += "}";
  server.send(200, "application/json", json);
}

// ---- 解析 Uno 遙測：#mode,dist,lineL,lineR ----
void parseTelemetry(char *line) {
  if (line[0] != '#') return;
  int mode, dist, lL, lR;
  if (sscanf(line + 1, "%d,%d,%d,%d", &mode, &dist, &lL, &lR) == 4) {
    gMode = mode; gDist = dist; gLineL = lL; gLineR = lR;
    gLastTelemetryMs = millis();
  }
}

void readUnoTelemetry() {
  while (UnoLink.available() > 0) {
    char c = UnoLink.read();
    if (c == '\n' || c == '\r') {
      telBuf[telLen] = '\0';
      parseTelemetry(telBuf);
      telLen = 0;
    } else if (telLen < sizeof(telBuf) - 1) {
      telBuf[telLen++] = c;
    } else {
      telLen = 0;
    }
  }
}

void setup() {
  Serial.begin(115200);
  UnoLink.begin(UNO_LINK_BAUD, SERIAL_8N1, UNO_LINK_RX_PIN, UNO_LINK_TX_PIN);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("AP IP: ");
  Serial.println(WiFi.softAPIP());  // 預設 192.168.4.1

  server.on("/", handleRoot);
  server.on("/cmd", handleCmd);
  server.on("/drive", handleDrive);
  server.on("/status", handleStatus);
  server.onNotFound([]() { server.send(404, "text/plain", "not found"); });
  server.begin();
}

void loop() {
  server.handleClient();
  readUnoTelemetry();
}
```

- [ ] **Step 2: 編譯驗證（使用者）**

在 Arduino IDE 安裝 ESP32 core（Boards Manager 搜尋 "esp32" by Espressif），選 *Board: ESP32 Dev Module*，開啟 `esp32_brain_lightning_maixiang.ino`，按 *Verify/Compile*。
Expected: 編譯成功、0 error（`WiFi.h`/`WebServer.h` 為 ESP32 core 內建）。

- [ ] **Step 3: 審查檢查表（自我審查）**
  - `UnoLink.begin` 參數順序為 `(baud, config, RX, TX)`，RX=16/TX=17。
  - `handleCmd` 對缺參數、長度、白名單字元皆驗證。
  - `handleDrive` 對 l/r 以 `constrain` 夾限 -255..255。
  - `handleStatus` 斷線時回傳 `dist:-1`、`link:0`。
  - `parseTelemetry` 用 `sscanf` 回傳值 == 4 才採用，避免半行污染。
  - `INDEX_HTML` 目前為佔位字串（Task 3 取代）。

- [ ] **Step 4: 檢查點** — 確認編譯通過再進 Task 3。

---

## Task 3: Web 控制面板（取代 INDEX_HTML）

**Files:**
- Modify: `esp32_brain_lightning_maixiang/esp32_brain_lightning_maixiang.ino`（取代 `INDEX_HTML` 那一行）

- [ ] **Step 1: 將 Task 2 的 `INDEX_HTML` 佔位行整段取代為下列完整面板**

把這一行：
```cpp
const char INDEX_HTML[] PROGMEM = R"rawhtml(<!DOCTYPE html><html><body>placeholder</body></html>)rawhtml";
```
取代為：
```cpp
const char INDEX_HTML[] PROGMEM = R"rawhtml(
<!DOCTYPE html>
<html lang="zh-Hant">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no">
<title>智能閃電麥香</title>
<style>
  :root { --bg:#0f1117; --card:#1a1d27; --accent:#3ba776; --danger:#d9534f; --text:#e8eaf0; --muted:#8a90a2; }
  * { box-sizing:border-box; -webkit-tap-highlight-color:transparent; }
  body { margin:0; background:var(--bg); color:var(--text); font-family:-apple-system,system-ui,"Noto Sans TC",sans-serif; user-select:none; }
  header { text-align:center; padding:14px; font-size:20px; font-weight:700; letter-spacing:1px; }
  .wrap { max-width:480px; margin:0 auto; padding:0 16px 32px; }
  .card { background:var(--card); border-radius:14px; padding:14px; margin-bottom:14px; }
  .modes { display:grid; grid-template-columns:1fr 1fr; gap:10px; }
  .modes button { padding:14px; font-size:16px; border:none; border-radius:10px; background:#262a36; color:var(--text); font-weight:600; }
  .modes button.active { background:var(--accent); }
  .modes button.stop { grid-column:1 / -1; background:var(--danger); font-size:18px; }
  .telemetry { display:grid; grid-template-columns:repeat(2,1fr); gap:10px; font-size:14px; }
  .telemetry div { background:#262a36; border-radius:8px; padding:10px; }
  .telemetry .val { font-size:20px; font-weight:700; }
  .muted { color:var(--muted); font-size:12px; }
  #pad { position:relative; width:220px; height:220px; margin:8px auto; background:#262a36; border-radius:50%; touch-action:none; }
  #knob { position:absolute; width:80px; height:80px; left:70px; top:70px; background:var(--accent); border-radius:50%; transition:left .05s,top .05s; }
  .dirs { display:grid; grid-template-columns:repeat(3,1fr); gap:8px; max-width:240px; margin:8px auto 0; }
  .dirs button { padding:16px 0; font-size:18px; border:none; border-radius:10px; background:#262a36; color:var(--text); }
  .dirs .blank { background:transparent; }
  .badge { display:inline-block; padding:2px 8px; border-radius:6px; font-size:12px; }
  .on { background:var(--accent); } .off { background:#3a3f4d; }
</style>
</head>
<body>
<header>智能閃電麥香 <span id="link" class="badge off">連線中…</span></header>
<div class="wrap">

  <div class="card modes">
    <button data-cmd="M" id="mM">手動</button>
    <button data-cmd="O" id="mO">避障</button>
    <button data-cmd="T" id="mT">循跡</button>
    <button data-cmd="S" class="stop">🛑 緊急停止</button>
  </div>

  <div class="card">
    <div class="muted">虛擬搖桿（手動模式比例控速）</div>
    <div id="pad"><div id="knob"></div></div>
    <div class="dirs">
      <button class="blank"></button>
      <button data-press="F">▲</button>
      <button class="blank"></button>
      <button data-press="L">◀</button>
      <button data-cmd="S">■</button>
      <button data-press="R">▶</button>
      <button class="blank"></button>
      <button data-press="B">▼</button>
      <button class="blank"></button>
    </div>
  </div>

  <div class="card telemetry">
    <div><div class="muted">目前模式</div><div class="val" id="tMode">—</div></div>
    <div><div class="muted">超音波距離</div><div class="val" id="tDist">—</div></div>
    <div><div class="muted">左循跡</div><div class="val"><span id="tL" class="badge off">—</span></div></div>
    <div><div class="muted">右循跡</div><div class="val"><span id="tR" class="badge off">—</span></div></div>
  </div>

</div>
<script>
const MAX = 230;
let lastSend = 0;

function cmd(c) { fetch('/cmd?c=' + c).catch(()=>{}); }
function drive(l, r) { fetch('/drive?l=' + l + '&r=' + r).catch(()=>{}); }

// 模式 / 停止按鈕
document.querySelectorAll('[data-cmd]').forEach(b => {
  b.addEventListener('click', () => cmd(b.dataset.cmd));
});

// 方向按鈕：按下動、放開停
document.querySelectorAll('[data-press]').forEach(b => {
  const start = e => { e.preventDefault(); cmd(b.dataset.press); };
  const end   = e => { e.preventDefault(); cmd('S'); };
  b.addEventListener('pointerdown', start);
  b.addEventListener('pointerup', end);
  b.addEventListener('pointerleave', end);
});

// 虛擬搖桿
const pad = document.getElementById('pad');
const knob = document.getElementById('knob');
let dragging = false;

function moveKnob(dx, dy) {
  // dx,dy 為 -1..1（已正規化）。畫面位置：中心 110,半徑 70
  knob.style.left = (110 + dx * 70 - 40) + 'px';
  knob.style.top  = (110 + dy * 70 - 40) + 'px';
}
function resetKnob() { moveKnob(0, 0); }

function handle(e) {
  const rect = pad.getBoundingClientRect();
  let dx = (e.clientX - rect.left - rect.width / 2) / (rect.width / 2);
  let dy = (e.clientY - rect.top - rect.height / 2) / (rect.height / 2);
  const m = Math.hypot(dx, dy);
  if (m > 1) { dx /= m; dy /= m; }       // 夾到圓內
  moveKnob(dx, dy);
  // 差速混合：上(dy<0)=前進；右(dx>0)=右轉
  const f = -dy, t = dx;
  let left  = Math.round((f + t) * MAX);
  let right = Math.round((f - t) * MAX);
  left  = Math.max(-255, Math.min(255, left));
  right = Math.max(-255, Math.min(255, right));
  const now = Date.now();
  if (now - lastSend > 100) { lastSend = now; drive(left, right); }  // 節流 ~10Hz
}

pad.addEventListener('pointerdown', e => { dragging = true; pad.setPointerCapture(e.pointerId); handle(e); });
pad.addEventListener('pointermove', e => { if (dragging) handle(e); });
function release() { if (!dragging) return; dragging = false; resetKnob(); drive(0, 0); }
pad.addEventListener('pointerup', release);
pad.addEventListener('pointercancel', release);

// 遙測輪詢
const modeNames = ['手動', '避障', '循跡'];
function setBadge(el, on, text) { el.className = 'badge ' + (on ? 'on' : 'off'); el.textContent = text; }
async function poll() {
  try {
    const r = await fetch('/status');
    const s = await r.json();
    setBadge(document.getElementById('link'), s.link === 1, s.link === 1 ? '已連線' : '車子斷線');
    document.getElementById('tMode').textContent = modeNames[s.mode] || '—';
    document.getElementById('tDist').textContent = (s.dist < 0) ? '—' : (s.dist + ' cm');
    setBadge(document.getElementById('tL'), s.lineL === 1, s.lineL === 1 ? '有線' : '無');
    setBadge(document.getElementById('tR'), s.lineR === 1, s.lineR === 1 ? '有線' : '無');
    ['M','O','T'].forEach((c,i) => {
      document.getElementById('m'+c).classList.toggle('active', s.mode === i);
    });
  } catch (e) {}
}
setInterval(poll, 200);
poll();
</script>
</body>
</html>
)rawhtml";
```

- [ ] **Step 2: 編譯驗證（使用者）**

在 Arduino IDE 按 *Verify/Compile*。
Expected: 編譯成功。注意 raw string 內若含 `)rawhtml"` 會提前結束字串——確認面板內容沒有該序列（目前無）。

- [ ] **Step 3: 審查檢查表（自我審查）**
  - raw string 分隔符 `rawhtml` 與內容無衝突。
  - 搖桿差速：上=前進、右=右轉；放開送 `drive(0,0)`。
  - `/drive` 節流 ~10Hz（`now - lastSend > 100`）。
  - `/status` 輪詢 200ms；斷線顯示「車子斷線」、距離顯示「—」。
  - 模式高亮（active）依 `s.mode` 切換。

- [ ] **Step 4: 檢查點** — 確認編譯通過。

---

## Task 4: 更新 CLAUDE.md 為雙板架構

**Files:**
- Modify: `CLAUDE.md`

- [ ] **Step 1: 改寫 Project Overview / Development Workflow / Hardware Pin Map / Architecture 區段**

需反映：
- 專案現由**兩個 sketch** 構成：`esp32_brain_lightning_maixiang/`（ESP32 大腦）與 `uno_driver_lightning_maixiang/`（Uno 驅動）；`smart_logistics_lightning_maixiang/` 為保留的 standalone ESP32 單板備援版。
- 開發流程：兩塊板各自在 Arduino IDE 選對應板型分別編譯/燒錄（Uno 選 Arduino Uno、ESP32 選 ESP32 Dev Module，需先裝 ESP32 core）。
- 新增雙板接線表（含 GPIO16/17 ⇄ D10/D11、Uno TX→ESP32 RX 需降壓、共地）。
- 新增 UART 文字協定章節（M/O/T/F/B/L/R/S、`=l,r`、`#mode,dist,lineL,lineR`）。
- 操控方式：連 WiFi 熱點 `Lightning-Maixiang`，瀏覽器開 `http://192.168.4.1/`。
- 保留原有 Bluetooth 命令語意說明（現由網頁/UART 觸發）。

- [ ] **Step 2: 審查檢查表** — 接線表與兩個 sketch 內檔頭註解一致；協定字元集一致。

- [ ] **Step 3: 檢查點** — 請使用者檢視 CLAUDE.md。

---

## Task 5: 上電整合測試程序（交付給使用者，無實體硬體不在本機執行）

**Files:** 無（文件化於本計畫與 CLAUDE.md）

- [ ] **Step 1: 分別燒錄**
  - Uno：Arduino IDE 選 Arduino Uno → Upload。
  - ESP32：選 ESP32 Dev Module → Upload。

- [ ] **Step 2: UART 連線驗證（先不接馬達電源）**
  - 接好 GPIO17→D10、D11→(降壓)→GPIO16、共地。
  - ESP32 開序列埠監看（115200）；連上 WiFi 熱點開 `http://192.168.4.1/`。
  - 面板右上角應由「連線中…」變「已連線」，距離/循跡有數值跳動 → 代表 Uno→ESP32 遙測通。

- [ ] **Step 3: 指令驗證**
  - 按「避障」「循跡」「手動」，面板模式高亮應切換、Uno 行為對應改變 → 代表 ESP32→Uno 命令通。
  - 手動模式拖搖桿，左右輪應比例反應；放開應停。

- [ ] **Step 4: 接馬達電源做實車測試**，逐一驗證手動/避障/循跡與緊急停止。

- [ ] **Step 5: 校正提示**
  - 若車子前後相反：交換該馬達兩條控制線。
  - 若循跡邏輯相反：改 Uno 的 `LINE_DETECTED_LEVEL` 為 `HIGH`。
  - 若遙測無數值：檢查降壓分壓、共地、TX/RX 是否交叉接對。

---

## Self-Review（對照 spec）

**Spec 覆蓋：**
- ESP32 AP + WebServer + 網頁面板 → Task 2/3 ✓
- Uno 保留閉迴圈、改 UART 來源、新增 `=l,r` 與遙測 → Task 1 ✓
- UART 協定（雙向）→ 共享契約章節 + Task 1/2 實作 ✓
- 接線表含準位轉換/共地 → Task 1/2 檔頭 + Task 4 CLAUDE.md ✓
- 比例搖桿 + 離散按鈕並存 → Task 3 ✓
- 保留 standalone 備援、SSID ASCII → 檔案結構 + Task 2 ✓
- 驗證方式（無 arduino-cli → IDE 編譯 + 上電程序）→ Task 5 ✓

**型別/介面一致性：**
- `=l,r` 由 ESP32 `handleDrive` 產生、Uno `processDriveCommand` 解析 ✓
- `#mode,dist,lineL,lineR` 由 Uno `sendTelemetryIfDue` 產生、ESP32 `parseTelemetry` 以 `sscanf` 解析（4 欄）✓
- 命令字元集 `MOTFBLRS` 在 ESP32 白名單與 Uno `processSingleCommand` 一致 ✓
- 腳位：ESP32 RX16/TX17 ↔ Uno RX10/TX11（交叉）✓

**佔位符掃描：** Task 2 的 `INDEX_HTML` 為「刻意的暫時佔位」，Task 3 明確取代；其餘無 TODO/TBD。

---

## 審查後強化（兩輪對抗式程式碼審查的結果）

實作後跑了兩輪多視角對抗式審查（無法編譯，以此代替），確認並修正以下問題：

**第一輪（8 項確認）→ 修正：**
- **失效保護看門狗（Uno）**：與 ESP32 失聯逾 `LINK_TIMEOUT_MS`(700ms) 即停車並回手動，避免手機斷線後吃住最後指令暴衝（手動/自動皆適用）。
- **操控端離線偵測 + 心跳（ESP32）**：`/status` 每 200ms 輪詢即心跳；在線時每 `HEARTBEAT_TO_UNO_MS`(200ms) 送 `H` 餵 Uno 看門狗；離線當下送一次 `S`。
- **連續串流控制（網頁）**：搖桿/方向鈕改為 ~10Hz 連續送出目前指令（掉包下一拍補正），放開續送 0,0 的停車尾段。
- **急停加固**：`S` 多送 3 次抵抗半雙工掉位元組。
- **超音波故障保護**：連續 `ULTRASONIC_FAULT_LIMIT`(8) 次無回波視為感測器異常 → 停車。
- **遙測顯示**：`dist==0`(無回波) 在 `/status` 回 -1，前端顯示「—」而非誤導的「0 cm」。

**第二輪（驗證修正，1 項回歸確認）→ 修正：**
- **急停被搖桿拖曳蓋回（high 回歸）**：第二根手指按急停時，`endDrive()` 未清 `dragging`/未釋放 pointer capture，使仍按著的手指持續用 `pointermove` 把指令寫回非零值蓋掉急停。修正：`endDrive()` 一併 `dragging=false`+釋放 capture；`pointermove` 改 `dragging && engaged` 才作用。

詳見 [README 安全與失效保護章節](../../../README.md) 與各 sketch 檔頭「安全機制」註解。
