/*
  循跡感測器校準 — 只讀 A0/A1 的類比值印到 USB Serial，幫忙決定循跡的門檻與極性。
  完全不碰馬達 / 藍牙 / SoftwareSerial，與正式韌體隔離。

  用法：
    1. 燒進 Uno，開 Serial Monitor（鮑率 9600）。
    2. 把左右感測器分別放在三種狀況，各記下 L= / R= 的值：
         (a) 白底（不壓線）
         (b) 壓在黑線正上方
         (c) 拿到空中（無反射）
    3. 把這三組數字回報，就能把門檻設在「白」與「黑」之間、極性也設對。

  接線（與正式韌體相同）：左感測器 AO -> A0、右感測器 AO -> A1。
*/

const byte TRACKING_LEFT_PIN  = A0;   // 左感測器類比輸出 AO
const byte TRACKING_RIGHT_PIN = A1;   // 右感測器類比輸出 AO

void setup() {
  Serial.begin(9600);
  Serial.println("=== 循跡感測器校準 (L=A0, R=A1) ===");
  Serial.println("放白底 / 壓黑線 / 拿空中，各記下數值：");
}

void loop() {
  int aL = analogRead(TRACKING_LEFT_PIN);
  int aR = analogRead(TRACKING_RIGHT_PIN);
  Serial.print("L = ");
  Serial.print(aL);
  Serial.print("    R = ");
  Serial.println(aR);
  delay(200);
}
