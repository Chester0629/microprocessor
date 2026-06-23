/*
  智能閃電麥香 - 智慧物流自走車 ESP32 控制程式

  實際接線表（ESP32 DevKit v1，ESP-WROOM-32）：

  1. L9110 雙通道馬達驅動板
     - 左馬達 A-IA -> GPIO 25 (PWM)
     - 左馬達 A-IB -> GPIO 26 (PWM)
     - 右馬達 B-IA -> GPIO 27 (PWM)
     - 右馬達 B-IB -> GPIO 14 (PWM)
     - VCC -> 馬達外部電源正極，GND -> 外部電源負極與 ESP32 GND 共地

  2. HC-SR04P 超音波測距模組
     - Trig -> GPIO 22
     - Echo -> GPIO 23
     - VCC -> 5V，GND -> GND

  3. TCRT5000 紅外線循跡模組
     - 左循跡 OUT -> GPIO 32
     - 右循跡 OUT -> GPIO 33
     - VCC -> 5V，GND -> GND
     - 注意：ESP32 為 3.3V 邏輯，請確認模組輸出不超過 3.3V，或加分壓電阻保護

  4. 藍牙（ESP32 內建，不需外接模組）
     - 裝置名稱：智能閃電麥香
     - 手機用 Serial Bluetooth Terminal 搜尋配對後即可送命令

  注意：GPIO 6–11 保留給內部 SPI Flash，絕對不可使用。

  藍牙命令：
     M：手動模式，等待 F/B/L/R/S 移動命令
     O：超音波自動避障模式
     T：紅外線自動循跡模式
     F：手動前進
     B：手動後退
     L：手動左轉
     R：手動右轉
     S：立即停止，無論目前在哪一種模式都會停止馬達並回到手動模式
*/

#include "BluetoothSerial.h"
#include "esp_system.h"   // 提供 esp_reset_reason()，用於診斷是否為電源 brownout 重啟

// ===== 腳位設定（ESP32 DevKit v1，所有腳位均避開 GPIO 6–11）=====
const byte LEFT_MOTOR_AIA_PIN  = 25;
const byte LEFT_MOTOR_AIB_PIN  = 26;
const byte RIGHT_MOTOR_BIA_PIN = 27;
const byte RIGHT_MOTOR_BIB_PIN = 14;

const byte ULTRASONIC_TRIG_PIN = 22;
const byte ULTRASONIC_ECHO_PIN = 23;

const byte TRACKING_LEFT_PIN  = 32;
const byte TRACKING_RIGHT_PIN = 33;

// ===== ESP32 LEDC PWM 設定（8-bit 解析度，duty 0–255 同 Arduino analogWrite）=====
// 註：ESP32 Arduino core 3.x 的 LEDC API 改為「以腳位為單位」——
//     ledcAttach(pin, freq, res) 直接綁定腳位並自動配置通道，ledcWrite(pin, duty) 也對腳位寫入；
//     不再需要 2.x 的 ledcSetup(channel,...) + ledcAttachPin(pin, channel) 與手動通道編號。
const int  LEDC_FREQ_HZ    = 1000;
const byte LEDC_RESOLUTION = 8;

// ===== 行為參數 =====
const byte MANUAL_SPEED        = 180;
const byte AUTO_SPEED          = 155;
const byte TURN_SPEED          = 160;
const byte BACKWARD_SPEED      = 145;
const byte TRACKING_SPEED      = 135;
const byte TRACKING_TURN_SPEED = 130;

const int          OBSTACLE_DISTANCE_CM     = 20;
// pulseIn 是阻塞呼叫：timeout 設小一點，逾時最多只卡這麼久。
// 20cm 來回約 1.2ms，5ms 已綽綽有餘；原本 25000us 會在無回波時每次卡滿 25ms 塞住主迴圈。
const unsigned long ULTRASONIC_TIMEOUT_US   = 5000UL;
const unsigned long ULTRASONIC_INTERVAL_MS  = 50;    // 兩次測距的最短間隔，其餘時間全力服務藍牙
const unsigned long TELEMETRY_INTERVAL_MS   = 500;   // 主動回報狀態給手機的間隔
const unsigned long AVOID_STOP_MS           = 60;
const unsigned long AVOID_BACKWARD_MS       = 180;
const unsigned long AVOID_TURN_MS           = 220;
const unsigned long COMMAND_SERVICE_STEP_MS = 10;

// 多數 TCRT5000 比較器模組在偵測到黑線時輸出 LOW；若你的模組相反，改成 HIGH。
const byte LINE_DETECTED_LEVEL = LOW;

enum DriveMode {
  MODE_MANUAL,
  MODE_OBSTACLE_AVOIDANCE,
  MODE_LINE_TRACKING
};

BluetoothSerial SerialBT;
DriveMode activeMode = MODE_MANUAL;
long lastDistanceCm = 0;   // 最近一次超音波量測結果（cm），避障判斷與狀態回報共用

// ESP32 core 3.x 以 ledcWrite(pin, duty) 輸出 PWM；Arduino Uno 版用 analogWrite，兩者介面不同。
static void motorWrite(byte pin, int duty) {
  ledcWrite(pin, (uint32_t)constrain(duty, 0, 255));
}

char normalizeCommand(char rawCommand) {
  if (rawCommand >= 'a' && rawCommand <= 'z') {
    return rawCommand - ('a' - 'A');
  }
  return rawCommand;
}

void setLeftMotor(int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    motorWrite(LEFT_MOTOR_AIA_PIN, speed);
    motorWrite(LEFT_MOTOR_AIB_PIN, 0);
  } else if (speed < 0) {
    motorWrite(LEFT_MOTOR_AIA_PIN, 0);
    motorWrite(LEFT_MOTOR_AIB_PIN, -speed);
  } else {
    motorWrite(LEFT_MOTOR_AIA_PIN, 0);
    motorWrite(LEFT_MOTOR_AIB_PIN, 0);
  }
}

void setRightMotor(int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    motorWrite(RIGHT_MOTOR_BIA_PIN, speed);
    motorWrite(RIGHT_MOTOR_BIB_PIN, 0);
  } else if (speed < 0) {
    motorWrite(RIGHT_MOTOR_BIA_PIN, 0);
    motorWrite(RIGHT_MOTOR_BIB_PIN, -speed);
  } else {
    motorWrite(RIGHT_MOTOR_BIA_PIN, 0);
    motorWrite(RIGHT_MOTOR_BIB_PIN, 0);
  }
}

// 停止兩顆馬達；所有模式都共用這個安全出口。
void stopMotors() {
  setLeftMotor(0);
  setRightMotor(0);
}

// 前進與後退假設目前接線方向正確；若實車方向相反，可交換該馬達兩條控制線。
void driveForward(byte speed) {
  setLeftMotor(speed);
  setRightMotor(speed);
}

void driveBackward(byte speed) {
  setLeftMotor(-speed);
  setRightMotor(-speed);
}

void turnLeft(byte speed) {
  setLeftMotor(-speed);
  setRightMotor(speed);
}

void turnRight(byte speed) {
  setLeftMotor(speed);
  setRightMotor(-speed);
}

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

void processBluetoothCommand(char rawCommand) {
  char command = normalizeCommand(rawCommand);

  if (command == '\r' || command == '\n' || command == ' ') {
    return;
  }

  // [診斷] 回傳實際收到的命令，方便在手機端確認車子是否收到非預期的 S（停止）命令。
  SerialBT.print("CMD=");
  SerialBT.println(command);

  // S 是最高優先權的安全命令：不管自動或手動模式，都立刻停車並回到手動模式。
  if (command == 'S') {
    activeMode = MODE_MANUAL;
    stopMotors();
    return;
  }

  switch (command) {
    case 'M':
      activeMode = MODE_MANUAL;
      stopMotors();
      break;
    case 'O':
      activeMode = MODE_OBSTACLE_AVOIDANCE;
      stopMotors();
      break;
    case 'T':
      activeMode = MODE_LINE_TRACKING;
      stopMotors();
      break;
    case 'F':
      if (activeMode == MODE_MANUAL) driveForward(MANUAL_SPEED);
      break;
    case 'B':
      if (activeMode == MODE_MANUAL) driveBackward(MANUAL_SPEED);
      break;
    case 'L':
      if (activeMode == MODE_MANUAL) turnLeft(TURN_SPEED);
      break;
    case 'R':
      if (activeMode == MODE_MANUAL) turnRight(TURN_SPEED);
      break;
    default:
      // 未定義命令會被忽略，避免藍牙雜訊造成不可預期動作。
      break;
  }
}

void readBluetoothCommands() {
  while (SerialBT.available() > 0) {
    processBluetoothCommand(SerialBT.read());
  }
}

// 把 DriveMode 轉成單一字母，方便在手機端的 Serial Bluetooth Terminal 直接判讀。
char modeToChar(DriveMode mode) {
  switch (mode) {
    case MODE_MANUAL:             return 'M';
    case MODE_OBSTACLE_AVOIDANCE: return 'O';
    case MODE_LINE_TRACKING:      return 'T';
  }
  return '?';
}

// 定期把目前狀態回傳給手機。內部用 millis() 節流，傳的是短字串不會阻塞主迴圈。
void sendTelemetry() {
  static unsigned long lastReportMs = 0;
  if (millis() - lastReportMs < TELEMETRY_INTERVAL_MS) {
    return;
  }
  lastReportMs = millis();

  SerialBT.print("MODE=");
  SerialBT.print(modeToChar(activeMode));
  SerialBT.print(" DIST=");
  SerialBT.print(lastDistanceCm);
  SerialBT.print("cm L=");
  SerialBT.print(isLineDetected(TRACKING_LEFT_PIN) ? 1 : 0);
  SerialBT.print(" R=");
  SerialBT.println(isLineDetected(TRACKING_RIGHT_PIN) ? 1 : 0);
}

bool serviceCommandsFor(DriveMode expectedMode, unsigned long durationMs) {
  unsigned long startMs = millis();
  while (millis() - startMs < durationMs) {
    readBluetoothCommands();
    if (activeMode != expectedMode) {
      return true;
    }
    delay(COMMAND_SERVICE_STEP_MS);
  }
  return false;
}

// 超音波自動避障：只負責測距與避障動作，不處理命令解析或循跡邏輯。
void runObstacleAvoidance() {
  // 節流測距：每 ULTRASONIC_INTERVAL_MS 才呼叫一次阻塞的 pulseIn，
  // 其餘迴圈沿用上次結果，讓主迴圈保有空檔即時服務藍牙命令。
  static unsigned long lastPingMs = 0;
  if (millis() - lastPingMs >= ULTRASONIC_INTERVAL_MS) {
    lastPingMs = millis();
    lastDistanceCm = readUltrasonicDistanceCm();
  }

  long distanceCm = lastDistanceCm;

  // distanceCm == 0 代表本次量測逾時或無可靠回波，先視為沒有確認障礙物。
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

// 紅外線循跡：只根據左右 TCRT5000 的狀態修正方向，沒有偵測到線時保守停車。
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
    // 找不到線時先停車，避免車子離開展示區；需要搜尋線路時可改成低速原地掃描。
    stopMotors();
  }
}

void setup() {
  // LEDC PWM 初始化（ESP32 core 3.x：ledcAttach(pin, freq, res) 直接綁定腳位並自動配置通道）
  ledcAttach(LEFT_MOTOR_AIA_PIN,  LEDC_FREQ_HZ, LEDC_RESOLUTION);
  ledcAttach(LEFT_MOTOR_AIB_PIN,  LEDC_FREQ_HZ, LEDC_RESOLUTION);
  ledcAttach(RIGHT_MOTOR_BIA_PIN, LEDC_FREQ_HZ, LEDC_RESOLUTION);
  ledcAttach(RIGHT_MOTOR_BIB_PIN, LEDC_FREQ_HZ, LEDC_RESOLUTION);

  pinMode(ULTRASONIC_TRIG_PIN, OUTPUT);
  pinMode(ULTRASONIC_ECHO_PIN, INPUT);

  pinMode(TRACKING_LEFT_PIN,  INPUT);
  pinMode(TRACKING_RIGHT_PIN, INPUT);

  stopMotors();

  // [診斷] 印出本次開機原因。若馬達一動車就停、且這行反覆印出 9 (ESP_RST_BROWNOUT)，
  //        就確定是電源不足造成 ESP32 重啟（請接 USB 開 Serial Monitor，鮑率 115200 觀察）。
  Serial.begin(115200);
  Serial.print("[BOOT] reset reason = ");
  Serial.println((int)esp_reset_reason());

  SerialBT.begin("智能閃電麥香");
}

void loop() {
  // 主迴圈先讀藍牙命令，再依目前模式分派行為，可從這裡追蹤整體控制流程。
  readBluetoothCommands();

  switch (activeMode) {
    case MODE_MANUAL:
      // 手動模式不自動改變馬達狀態，移動完全由 F/B/L/R/S 命令決定。
      break;
    case MODE_OBSTACLE_AVOIDANCE:
      runObstacleAvoidance();
      break;
    case MODE_LINE_TRACKING:
      runLineTracking();
      break;
  }

  sendTelemetry();   // 定期回報模式 / 距離 / 循跡狀態給手機（內部節流）
  delay(10);
}
