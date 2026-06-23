# ESP32 + Arduino Uno 雙板融合自走車 — 設計規格

- 日期：2026-06-06
- 專案：智能閃電麥香（智慧物流自走車）
- 狀態：已通過 brainstorming 設計確認，待寫實作計畫

## 背景與現況

原始專案（`CLAUDE.md` 與 `openspec/`）描述的是**純 Arduino Uno** 版本（D5/D6 馬達、HC-05/06 藍牙）。但目前 `smart_logistics_lightning_maixiang/smart_logistics_lightning_maixiang.ino` 已被改寫成**純 ESP32 單板版**（內建 `BluetoothSerial`、LEDC PWM、GPIO 25/26/27/14）。

使用者要求：完成 **ESP32 + Arduino Uno 融合開發**，並寫**操控程式**讓使用者可實際操控車子。

## 已確認的核心決策（來自 brainstorming）

1. **板子分工**：ESP32 當大腦 + 無線通訊；Arduino Uno 管馬達驅動與感測器讀取。兩者以 UART 序列線連接。
2. **控制迴圈位置**：避障與循跡的即時閉迴圈跑在 **Uno 本地**（低延遲、最穩）；ESP32 只下達高階指令並接收遙測。
3. **操控介面**：ESP32 自開 **WiFi AP 熱點 + 網頁控制面板**（虛擬搖桿、模式鈕、即時遙測）。

## 目標 / 非目標

**目標：**
- 兩個獨立可燒錄的 Arduino sketch：ESP32 大腦、Uno 驅動。
- ESP32 開 WiFi AP，內建 `WebServer`（零外掛函式庫）服務一頁手機友善控制面板。
- 控制面板：模式切換（手動/避障/循跡/緊急停止）、比例虛擬搖桿、離散方向鈕、即時遙測顯示（模式/距離/循跡狀態）。
- Uno 保留現有低階邏輯（馬達 helper、感測器、避障/循跡閉迴圈、模式狀態機），指令來源由「ESP32 內建藍牙」改為「來自 ESP32 的 UART」。
- 明確的雙板接線表，含 3.3V/5V 準位轉換與共地等安全注意事項。
- 更新 `CLAUDE.md` 反映雙板架構。

**非目標：**
- 不做 WebSocket（先用 HTTP 輪詢/節流；列為未來升級）。
- 不做 PID 循跡、伺服掃描超音波、EEPROM 設定持久化。
- 不做原生手機 App。
- 不支援 L9110 以外的馬達驅動板。
- 不刪除現有 standalone ESP32 單板版（保留當備援）。

## 系統拓樸

```
[手機/筆電 瀏覽器]
      │  WiFi (連上 ESP32 自己開的 AP 熱點)
      ▼
[ESP32 大腦]  ──── UART 序列線 (指令) ───►  [Arduino Uno 驅動板]
  ‧WiFi AP 熱點                              ‧L9110 馬達 ×2
  ‧網頁控制面板 (WebServer)                  ‧HC-SR04P 超音波
  ‧指令轉發 + 遙測接收 (UART2)               ‧TCRT5000 循跡 ×2
      ▲                                       ‧避障/循跡閉迴圈 (本地)
      └──────── UART 序列線 (遙測回傳) ─────────┘
```

## 元件規格

### A. Arduino Uno 驅動韌體（`uno_driver_lightning_maixiang/uno_driver_lightning_maixiang.ino`）

由現有 ESP32 sketch 的邏輯移植回 Uno（`analogWrite` 取代 LEDC）。

- **馬達/感測器腳位**（沿用 CLAUDE.md Uno 腳位表）：
  | 模組 | 訊號 | Uno 腳位 |
  |------|------|----------|
  | L9110 左馬達 | A-IA / A-IB | D5 / D6 (PWM) |
  | L9110 右馬達 | B-IA / B-IB | D9 / D3 (PWM) |
  | HC-SR04P | Trig / Echo | D7 / D8 |
  | TCRT5000 | 左 OUT / 右 OUT | D12 / D4 |
  | ESP32 UART | RX ← / TX → | D10 / D11 (SoftwareSerial) |
- **保留**：`setLeftMotor/setRightMotor`、`driveForward/Backward/turnLeft/turnRight/stopMotors`、`readUltrasonicDistanceCm`、`isLineDetected`、`DriveMode` 列舉、`runObstacleAvoidance`、`runLineTracking`、`serviceCommandsFor`、命令語意（含 `S` 最高優先權、小寫正規化）。
- **改動**：
  - 指令來源 `SoftwareSerial linkToEsp(10, 11)` @9600 取代 `BluetoothSerial`。
  - 新增比例驅動命令 `=l,r`：在手動模式下直接設定左右輪有號 PWM（-255..255）。
  - 新增遙測：每 ~150ms 透過 UART 送 `#mode,dist,lineL,lineR`。
  - PWM 用 `analogWrite`（Uno），移除 LEDC 相關程式碼。

### B. ESP32 大腦韌體（`esp32_brain_lightning_maixiang/esp32_brain_lightning_maixiang.ino`）

- **函式庫**：僅用 ESP32 core 內建的 `WiFi.h` + `WebServer.h`（零外掛）。
- **WiFi**：AP 模式。SSID `Lightning-Maixiang`、密碼 `12345678`（檔頭常數可改）。固定 AP IP（預設 `192.168.4.1`）。
- **UART**：`HardwareSerial UnoLink(2)`，`UnoLink.begin(9600, SERIAL_8N1, 16, 17)`（RX=GPIO16, TX=GPIO17）。
- **HTTP 端點**（`WebServer` on port 80）：
  | 端點 | 行為 |
  |------|------|
  | `GET /` | 回傳控制面板 HTML（PROGMEM） |
  | `GET /cmd?c=<char>` | 驗證 c ∈ {M,O,T,F,B,L,R,S} 後轉發單字元給 Uno |
  | `GET /drive?l=<int>&r=<int>` | clamp 至 -255..255 後送 `=l,r` 給 Uno |
  | `GET /status` | 回傳最新遙測 JSON `{"mode":..,"dist":..,"lineL":..,"lineR":..}` |
- **遙測解析**：`loop()` 持續讀 `UnoLink`，遇 `#` 起始整行則解析並更新快取變數供 `/status` 用。遙測逾時（>1s 沒收到）時 `/status` 回傳 `dist:-1` 等標記，前端顯示「連線中…」。

### C. Web 控制面板（內嵌於 B 的 PROGMEM 字串）

- 響應式深色介面（`<meta viewport>`、大觸控目標）。
- **模式列**：手動 / 避障 / 循跡 / 🛑緊急停止（呼叫 `/cmd`）。
- **虛擬搖桿**：touch/pointer 拖曳取得 (x,y)；混合成左右輪（差速：`left=y+x`、`right=y-x`，clamp 後乘上速度上限），放手歸零；以 ~10Hz 節流呼叫 `/drive`。手動模式才作用。
- **方向鈕**：前/後/左/右/停（呼叫 `/cmd`，搖桿備援）。
- **遙測區**：每 ~200ms 輪詢 `/status`，顯示目前模式、超音波距離、左右循跡狀態。

## UART 通訊協定（9600 baud, 8N1）

- **ESP32 → Uno**
  - `M` / `O` / `T` / `F` / `B` / `L` / `R` / `S`（單字元，沿用現有語意，以 `\n` 結尾）
  - `=<left>,<right>`（比例驅動；left,right ∈ -255..255；以 `\n` 結尾）
- **Uno → ESP32**
  - `#<mode>,<dist>,<lineL>,<lineR>`（mode=0/1/2；dist=cm，0 代表逾時/無回波；lineL/lineR=0/1；以 `\n` 結尾；每 ~150ms）
- **防呆**：兩端都忽略未知/不完整命令；以換行為框界；緩衝區設上限避免溢位。

## 接線表（雙板）

沿用 Uno 端 CLAUDE.md 腳位（見元件 A）。新增板間連線：

| 連線 | 從 | 到 | 注意 |
|------|----|----|------|
| 指令 | ESP32 GPIO17 (TX, 3.3V) | Uno D10 (RX) | 可直接接（Uno 把 3.3V 當 HIGH） |
| 遙測 | Uno D11 (TX, 5V) | ESP32 GPIO16 (RX, 3.3V) | **必須降壓**：1kΩ+2kΩ 分壓或邏輯準位轉換板 |
| 共地 | Uno GND | ESP32 GND | **必接**，否則 UART 不通 |

- 馬達用獨立電源；ESP32 與 Uno 各自供電（USB 或 VIN），共地。
- 避開 ESP32 GPIO 6–11（內部 SPI Flash）。

## 取捨決策

- **D1 傳輸**：HTTP `WebServer` + JS 輪詢/節流（非 WebSocket）。理由：零外掛函式庫、易編譯、學生專案易維護；本地 AP 下搖桿延遲足夠。升級路徑：ESPAsyncWebServer + WebSocket。
- **D2 控制**：比例搖桿（`=l,r`）+ 離散按鈕（單字元）並存。
- **D3 備援**：保留現有 standalone ESP32 單板版 sketch 不動。
- **D4 SSID**：用 ASCII 避免相容性問題；中文名稱僅用於面板標題顯示。

## 檔案結構

```
smart_logistics_lightning_maixiang/   # 既有 standalone ESP32 單板版（保留當備援）
esp32_brain_lightning_maixiang/       # 新：ESP32 大腦
uno_driver_lightning_maixiang/        # 新：Uno 驅動
docs/superpowers/specs/2026-06-06-esp32-uno-fusion-self-driving-car-design.md  # 本文件
CLAUDE.md                             # 更新為雙板架構
```

## 驗證計畫

本環境無實體硬體，無法實跑。驗證手段：
1. 若 `arduino-cli` 可用：`arduino:avr:uno` 編譯 Uno sketch、`esp32:esp32:esp32` 編譯 ESP32 sketch；否則嚴格人工審查語法與邏輯。
2. UART 協定防呆（壞命令忽略、遙測逾時處理）以審查方式確認。
3. 交付逐步上電測試步驟：分別燒錄 → 序列埠監看驗 UART → 連 WiFi 開網頁實測搖桿與遙測。

## 風險 / 注意

- **準位轉換**：Uno TX(5V) 直接接 ESP32 RX(3.3V) 會傷 ESP32 → 接線表強制標示降壓。
- **SoftwareSerial 限制**：Uno 用 SoftwareSerial 收 ESP32 時，避障/循跡的 `delay` 期間可能漏字 → 沿用既有 `serviceCommandsFor` 在等待中輪詢 UART。
- **WebServer 同步阻塞**：搖桿前端需節流（~10Hz）避免請求塞爆；`loop()` 需頻繁呼叫 `server.handleClient()` 與讀 UART。
- **馬達極性**：方向相反時交換該馬達兩條控制線或調整 helper（沿用既有註解慣例）。
