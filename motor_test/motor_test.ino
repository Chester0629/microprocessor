/*
  馬達隔離測試 — 完全不碰 WiFi / SoftwareSerial / 命令解析。
  目的：直接輪流驅動左右馬達的兩個方向，判斷「右馬達/接線」到底是好是壞，
        把「馬達硬體問題」和「通訊問題」徹底分開。

  接線（與正式韌體一致）：
    左馬達通道 -> D9 / D10
    右馬達通道 -> D5 / D6

  測試循環（每階段 1.5 秒，中間停 1 秒，整輪結束停 3 秒後重複）：
    1) 左馬達 正轉（D9 PWM）
    2) 左馬達 反轉（D10 PWM）
    3) 右馬達 正轉（D6 PWM）
    4) 右馬達 反轉（D5 PWM）

  觀察：哪一步哪顆輪子有轉。若第 3、4 步右輪都不動，就是右馬達或 D5/D6 接線的問題。
  （把車架高、輪子離地。USB 供電即可，不需手機、不需 ESP32。）
*/

const byte LEFT_A  = 9;   // 左馬達 D9
const byte LEFT_B  = 10;  // 左馬達 D10
const byte RIGHT_A = 5;   // 右馬達 D5
const byte RIGHT_B = 6;   // 右馬達 D6

const byte SPEED = 200;       // 測試 PWM（4.8V 偏低，故開大一點）
const unsigned long RUN_MS = 1500;
const unsigned long GAP_MS = 1000;

void allStop() {
  analogWrite(LEFT_A, 0);  analogWrite(LEFT_B, 0);
  analogWrite(RIGHT_A, 0); analogWrite(RIGHT_B, 0);
}

void phase(const char *name, byte pinHigh, byte pinLow) {
  Serial.println(name);
  allStop();
  analogWrite(pinLow, 0);
  analogWrite(pinHigh, SPEED);
  delay(RUN_MS);
  allStop();
  delay(GAP_MS);
}

void setup() {
  pinMode(LEFT_A, OUTPUT);  pinMode(LEFT_B, OUTPUT);
  pinMode(RIGHT_A, OUTPUT); pinMode(RIGHT_B, OUTPUT);
  allStop();
  Serial.begin(9600);
  Serial.println("=== Motor isolation test ===");
}

void loop() {
  phase("1) LEFT  forward (D9)",  LEFT_A,  LEFT_B);
  phase("2) LEFT  reverse (D10)", LEFT_B,  LEFT_A);
  phase("3) RIGHT forward (D6)",  RIGHT_B, RIGHT_A);
  phase("4) RIGHT reverse (D5)",  RIGHT_A, RIGHT_B);
  Serial.println("--- cycle end, pause 3s ---");
  delay(3000);
}
