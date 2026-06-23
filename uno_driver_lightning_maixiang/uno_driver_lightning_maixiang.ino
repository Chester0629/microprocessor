/*
  智能閃電麥香 - 智慧物流自走車 Arduino Uno 驅動韌體（雙板架構）

  角色：Uno 專心驅動馬達、讀感測器，並在本地跑避障/循跡閉迴圈。
        指令來源是「ESP32 大腦」透過 UART（SoftwareSerial）下達的文字命令。

  Uno 接線表（依實際接線）：
    L9110 馬達通道（已依實車對調左右並校正方向）：「左」-> D9/D10 (PWM)、「右」-> D5/D6 (PWM)
    HC-SR04P    Trig / Echo  -> D7 / D8（尚未接，程式已預留）
    TCRT5000    左 / 右 OUT  -> A0 / A1（類比腳當數位輸入用）
    ESP32 連線   RX <- / TX -> -> D11 / D12 (SoftwareSerial)

  ⚠️ 準位轉換：ESP32 是 3.3V 邏輯、Uno 是 5V。
     - ESP32 GPIO17(TX,3.3V) -> Uno D11(RX)：可直接接（Uno 把 3.3V 當 HIGH）。
     - Uno D12(TX,5V) -> ESP32 GPIO16(RX,3.3V)：必須降壓（1kΩ+2kΩ 分壓或邏輯準位轉換板），否則可能燒壞 ESP32！
     - 兩板 GND 必須共地。

  UART 文字協定（9600 baud，皆以 \n 結尾）：
    收：M/O/T/F/B/L/R/S、=<left>,<right>、H（心跳）；每行附 "*HH" XOR 校驗碼，校驗失敗即丟棄（擋雜訊損毀）
    送：#<mode>,<dist>,<lineL>,<lineR>（每 150ms 遙測）

  安全機制：
    - 失效保護看門狗：與 ESP32 失聯超過 LINK_TIMEOUT_MS 即停車並回手動，避免手機斷線後吃住最後指令暴衝。
    - 超音波異常保護：連續多次無回波視為感測器故障 -> 停車（見 runObstacleAvoidance）。
    - 註：SoftwareSerial 為半雙工，送遙測時可能漏接命令；故 ESP32 端對 'S' 會多送幾次，並有上述看門狗兜底。
*/

#include <SoftwareSerial.h>

// 偵錯開關：1 = 透過 USB Serial(9600) 印出收到的命令與實際套用的馬達值；排除問題後改回 0。
// 註：DEBUG=1 時的 Serial.print 會干擾 SoftwareSerial 接收時序，正常使用務必保持 0。
#define DEBUG 0

// 遙測開關：0 = Uno 不主動回傳遙測。
// 沒接「D12->ESP32 的遙測線（需降壓）」時請設 0：這樣 SoftwareSerial 只收不發、
// 不會半雙工自我干擾、命令更不易掉、操控更順（代價：網頁看不到距離/循跡，顯示「斷線」屬正常）。
// 日後若接了遙測線(含降壓)想看數據，再改成 1。
#define ENABLE_TELEMETRY 1

// ===== 腳位設定 =====
// 左右通道已依實車校正對調：實測發現原本左右顛倒，故「左」走 D9/D10、「右」走 D5/D6。
const byte LEFT_MOTOR_AIA_PIN  = 9;
const byte LEFT_MOTOR_AIB_PIN  = 10;
const byte RIGHT_MOTOR_BIA_PIN = 5;
const byte RIGHT_MOTOR_BIB_PIN = 6;

const byte ULTRASONIC_TRIG_PIN = 7;
const byte ULTRASONIC_ECHO_PIN = 8;

const byte TRACKING_LEFT_PIN  = A0;  // 類比腳當數位輸入；digitalRead(A0) 可用
const byte TRACKING_RIGHT_PIN = A1;

const byte ESP_LINK_RX_PIN = 11;  // 接 ESP32 TX(GPIO17)，可直接接
const byte ESP_LINK_TX_PIN = 12;  // 接 ESP32 RX(GPIO16)，需降壓

// ===== 行為參數 =====
const byte MANUAL_SPEED        = 180;
const byte AUTO_SPEED          = 155;
const byte TURN_SPEED          = 160;
const byte BACKWARD_SPEED      = 145;
const byte TRACKING_SPEED      = 135;
const byte TRACKING_TURN_SPEED = 130;

const int           OBSTACLE_DISTANCE_CM    = 10;
const unsigned long ULTRASONIC_TIMEOUT_US   = 25000UL;
const unsigned long AVOID_STOP_MS           = 60;
const unsigned long AVOID_BACKWARD_MS       = 180;
const unsigned long AVOID_TURN_MS           = 220;
const unsigned long COMMAND_SERVICE_STEP_MS = 10;
const unsigned long TELEMETRY_INTERVAL_MS   = 150;
const unsigned long LINK_TIMEOUT_MS         = 700;  // 與 ESP32 失聯逾此時間 -> 失效保護：停車並回手動
const byte          ULTRASONIC_FAULT_LIMIT  = 8;    // 連續 N 次無回波視為感測器異常 -> 停車（見 runObstacleAvoidance）
const int           ULTRASONIC_MIN_VALID_CM = 3;    // 小於此值幾乎都是探頭間串擾的假回波（如 1cm）-> 視為雜訊忽略
const byte          OBSTACLE_CONFIRM_COUNT  = 2;    // 需連續 N 次測到障礙才真的避障，濾除偶發跳值

// ===== 循跡感測器（類比 AO）與比例控制參數，依實測校準 =====
// 感測器接類比輸出 AO（analogRead 0–1023）。壓到黑線反光弱，多數模組讀值較大。
const int  LINE_ANALOG_THRESHOLD = 600;   // 遙測判定「有線」的門檻；超過視為壓到黑線（僅影響網頁有/無線顯示）
const bool LINE_DARK_IS_HIGH     = true;  // 壓黑線時 analogRead 是否較大；實測相反就改 false（只影響遙測顯示）
const int  TRACKING_CENTER_DIFF  = 0;     // 置中時 (左-右) 的基準差；車置中卻持續偏一邊時，填入實測的 aL-aR
const int  TRACKING_KP_NUM       = 1;     // 比例增益分子：修正量 = error × NUM / DEN
const int  TRACKING_KP_DEN       = 2;     // 比例增益分母：S 形震盪→調大（增益變小）；過彎太鈍/衝出→調小
const int  TRACKING_MAX_CORR     = 120;   // 單輪修正量上限（避免速度超界）

// 馬達方向校正：若某顆輪子轉向相反就把對應項改成 true。
// （依實車校正：左通道不反、右通道反相，搭配上面左右對調後四個方向皆正確。）
const bool INVERT_LEFT  = false;
const bool INVERT_RIGHT = true;

// 左右輪出力平衡校正：兩顆馬達實際轉速不一致時，調輸出百分比讓相同指令下直行不偏。
// 右輪偏弱 → 把 RIGHT 調高（或把 LEFT 調低）；仍偏右就再加，變偏左就回調。
const int MOTOR_LEFT_TRIM  = 70;   // 左輪輸出百分比（降左輪平衡右輪偏弱 -30%；全速也不撞 255 上限）
const int MOTOR_RIGHT_TRIM = 100;  // 右輪輸出百分比

enum DriveMode {
  MODE_MANUAL,
  MODE_OBSTACLE_AVOIDANCE,
  MODE_LINE_TRACKING
};

SoftwareSerial linkToEsp(ESP_LINK_RX_PIN, ESP_LINK_TX_PIN);
DriveMode activeMode = MODE_MANUAL;

// 命令行緩衝（夠裝 "=-255,-255*HH" 這種最長命令＋校驗碼）
char lineBuf[24];
byte lineLen = 0;

unsigned long lastTelemetryMs = 0;
unsigned long lastCommandMs   = 0;   // 最近一次收到 ESP32 任何位元組的時間（失聯保護用；0 = 尚未連線）
byte ultrasonicFaultCount     = 0;   // 連續無回波次數
long lastDistanceCm           = 0;   // 最近一次超音波量測；避障測得後快取，遙測直接讀，避免重複觸發超音波造成回波串擾
byte obstacleHitCount         = 0;   // 連續測到有效障礙的次數（去抖動：達 OBSTACLE_CONFIRM_COUNT 才避障）

char normalizeCommand(char rawCommand) {
  if (rawCommand >= 'a' && rawCommand <= 'z') {
    return rawCommand - ('a' - 'A');
  }
  return rawCommand;
}

// 把有號速度寫到一對 L9110 輸入腳（正=A腳PWM、負=B腳PWM、0=都停）
void writeMotorPins(byte pinA, byte pinB, int speed) {
  if (speed > 0) {
    analogWrite(pinA, speed);
    analogWrite(pinB, 0);
  } else if (speed < 0) {
    analogWrite(pinA, 0);
    analogWrite(pinB, -speed);
  } else {
    analogWrite(pinA, 0);
    analogWrite(pinB, 0);
  }
}

void setLeftMotor(int speed) {
  if (INVERT_LEFT) speed = -speed;
  speed = (int)((long)speed * MOTOR_LEFT_TRIM / 100);   // 出力平衡校正
  writeMotorPins(LEFT_MOTOR_AIA_PIN, LEFT_MOTOR_AIB_PIN, constrain(speed, -255, 255));
}

void setRightMotor(int speed) {
  if (INVERT_RIGHT) speed = -speed;
  speed = (int)((long)speed * MOTOR_RIGHT_TRIM / 100);   // 出力平衡校正
  writeMotorPins(RIGHT_MOTOR_BIA_PIN, RIGHT_MOTOR_BIB_PIN, constrain(speed, -255, 255));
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

// 用類比值判定是否壓到黑線（僅供遙測「有/無線」顯示；循跡控制本身用下面的比例差速）
bool isLineDetected(byte trackingPin) {
  int v = analogRead(trackingPin);
  return LINE_DARK_IS_HIGH ? (v >= LINE_ANALOG_THRESHOLD) : (v <= LINE_ANALOG_THRESHOLD);
}

// 送一行遙測給 ESP32：#mode,dist,lineL,lineR（僅在 ENABLE_TELEMETRY=1 時才送，
// 關閉時 Uno 完全不發送，SoftwareSerial 只收不發、避免半雙工漏接命令）。
void sendTelemetryIfDue() {
#if ENABLE_TELEMETRY
  unsigned long now = millis();
  if (now - lastTelemetryMs < TELEMETRY_INTERVAL_MS) return;
  lastTelemetryMs = now;

  long dist = lastDistanceCm;  // 用避障已量到的值，不在這裡重新測（否則和避障爭用超音波，回波串擾→讀數錯亂→誤觸發）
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
#endif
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
    case 'M': activeMode = MODE_MANUAL;             stopMotors(); break;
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
#if DEBUG
  static int dbgL = 9999, dbgR = 9999;
  if (left != dbgL || right != dbgR) {
    dbgL = left; dbgR = right;
    Serial.print("drive L="); Serial.print(left); Serial.print(" R="); Serial.print(right);
    Serial.println(activeMode == MODE_MANUAL ? " [applied]" : " [ignored:not manual]");
  }
#endif
}

void processCommandLine(char *line) {
  if (line[0] == '\0') return;
  if (line[0] == '=') {
    processDriveCommand(line + 1);
  } else {
#if DEBUG
    if (!(line[0] == 'H' && line[1] == '\0')) { Serial.print("cmd:"); Serial.println(line); }
#endif
    processSingleCommand(line[0]);
  }
}

// 驗證並剝除行尾的 "*HH" XOR 校驗碼：通過回 true 且 line 變成純 payload，否則回 false（丟棄）。
// 這能擋掉被雜訊損毀的命令，避免亂值、或被誤判成模式命令(例如 'O')而暴衝。
bool verifyChecksum(char *line) {
  char *star = strrchr(line, '*');
  if (star == NULL || star[1] == '\0' || star[2] == '\0' || star[3] != '\0') return false;
  char *endp;
  long given = strtol(star + 1, &endp, 16);
  if (endp != star + 3) return false;          // 後面必須剛好是兩個十六進位字元
  *star = '\0';                                // 截斷成 payload
  byte calc = 0;
  for (char *p = line; *p; p++) calc ^= (byte)*p;
  return calc == (byte)given;
}

// 從 ESP32 讀命令；以換行為框界，溢位則丟棄。每行需通過 "*HH" 校驗才會被執行。
void readEspCommands() {
  while (linkToEsp.available() > 0) {
    char c = linkToEsp.read();
    lastCommandMs = millis();  // 收到任何位元組都代表與 ESP32 連線仍在（含心跳 'H'）
    if (c == '\n' || c == '\r') {
      lineBuf[lineLen] = '\0';
      if (verifyChecksum(lineBuf)) {           // 校驗失敗的損毀行直接丟棄
        processCommandLine(lineBuf);
      }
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
  lastDistanceCm = distanceCm;   // 快取給遙測用（遙測不再自己測，避免與這裡爭用超音波）

  // distanceCm == 0 代表本次無回波：可能是路徑很遠（> ~4m，超出量測範圍），
  // 也可能是感測器脫線/故障。偶發單次視為遠方淨空仍前進；但連續多次（ULTRASONIC_FAULT_LIMIT）
  // 視為感測器異常，保守停車，避免「感測器壞掉 -> 盲目前進」的暴衝。
  if (distanceCm == 0) {
    if (ultrasonicFaultCount < 255) ultrasonicFaultCount++;
    if (ultrasonicFaultCount >= ULTRASONIC_FAULT_LIMIT) {
      stopMotors();
      return;
    }
    driveForward(AUTO_SPEED);
    return;
  }
  ultrasonicFaultCount = 0;  // 收到有效回波，清除異常計數

  // 過小的讀數（如 1cm）幾乎都是超音波探頭間的串擾假回波，視為雜訊、不算障礙。
  if (distanceCm < ULTRASONIC_MIN_VALID_CM || distanceCm > OBSTACLE_DISTANCE_CM) {
    obstacleHitCount = 0;
    driveForward(AUTO_SPEED);
    return;
  }

  // 落在有效避障範圍：要連續確認 OBSTACLE_CONFIRM_COUNT 次才真的避障，濾除偶發跳值。
  obstacleHitCount++;
  if (obstacleHitCount < OBSTACLE_CONFIRM_COUNT) {
    return;  // 尚未連續確認足夠次數，本次先不動作，下個迴圈再驗
  }
  obstacleHitCount = 0;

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

  // 夾線固定差速：偵測到偏一邊，就用「外輪 100% / 內輪 50%」差速轉彎拉回中線。
  // 「100%」= TRACKING_SPEED、「50%」= 其一半。
  if (leftOnLine == rightOnLine) {
    // 兩邊相同：都沒壓線（線在中間）或都壓線（粗線/交叉）→ 直行
    setLeftMotor(TRACKING_SPEED);
    setRightMotor(TRACKING_SPEED);
  } else if (leftOnLine) {
    // 只有左壓到線 → 偏右了 → 向左拉：左輪(內)50%、右輪(外)100%
    setLeftMotor(TRACKING_SPEED / 2);
    setRightMotor(TRACKING_SPEED);
  } else {
    // 只有右壓到線 → 偏左了 → 向右拉：左輪(外)100%、右輪(內)50%
    setLeftMotor(TRACKING_SPEED);
    setRightMotor(TRACKING_SPEED / 2);
  }
  // 若實跑發現修正方向相反（壓到線反而往線外衝），把上面兩個 else-if 區塊的左右對調即可。
}

// 與 ESP32 失聯（含手機離線使 ESP32 停止心跳）時，立刻停車並回手動，避免吃住最後指令暴衝。
void applyLinkFailsafe() {
  if (lastCommandMs == 0) return;  // 尚未與 ESP32 建立連線，車子本就停著，不處理
  if (millis() - lastCommandMs > LINK_TIMEOUT_MS) {
    if (activeMode != MODE_MANUAL) activeMode = MODE_MANUAL;
    stopMotors();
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
  applyLinkFailsafe();  // 失聯保護：與 ESP32 斷線逾時即停車並回手動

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
