# 智能閃電麥香 — ESP32 + Arduino Uno 雙板融合自走車

智慧物流展示用的兩輪自走車。採**雙板架構**：

- **ESP32 = 大腦 + 無線** — 開 WiFi 熱點、用內建 `WebServer` 服務網頁控制面板，把操作透過 UART 轉發給 Uno。
  原始碼：[`esp32_brain_lightning_maixiang/esp32_brain_lightning_maixiang.ino`](esp32_brain_lightning_maixiang/esp32_brain_lightning_maixiang.ino)
- **Arduino Uno = 驅動板** — 驅動 L9110 馬達、讀超音波與循跡感測器，並在本地跑避障/循跡閉迴圈。
  原始碼：[`uno_driver_lightning_maixiang/uno_driver_lightning_maixiang.ino`](uno_driver_lightning_maixiang/uno_driver_lightning_maixiang.ino)

> `smart_logistics_lightning_maixiang/` 是保留的 **standalone ESP32 單板備援版**（所有周邊接 ESP32、用內建藍牙控制）。不屬於雙板組裝，請勿同時接線。

設計與計畫文件：
- [設計規格](docs/superpowers/specs/2026-06-06-esp32-uno-fusion-self-driving-car-design.md)
- [實作計畫](docs/superpowers/plans/2026-06-06-esp32-uno-fusion-self-driving-car.md)

---

## 操控方式

1. 兩塊板都通電後，手機/筆電的 WiFi 連到熱點 **`Lightning-Maixiang`**（密碼 `12345678`，見 `AP_SSID`/`AP_PASS`）。
2. 瀏覽器開 **`http://192.168.4.1/`**。
3. 用模式鈕（手動 / 避障 / 循跡 / 🛑緊急停止）、虛擬搖桿（手動模式比例控速）、方向鈕操控；下方即時顯示模式 / 距離 / 循跡狀態。

---

## 編譯與燒錄（Arduino IDE，兩塊板分開做）

- **Uno**：選 *Board: Arduino Uno* → 開 `uno_driver_lightning_maixiang.ino` → *Sketch → Upload*。`SoftwareSerial` 為內建，免裝函式庫。
- **ESP32**：先在 Boards Manager 安裝 **ESP32 core**（搜尋 "esp32" by Espressif）→ 選 *Board: ESP32 Dev Module* → 開 `esp32_brain_lightning_maixiang.ino` → *Sketch → Upload*。`WiFi.h`/`WebServer.h` 屬 ESP32 core，免裝額外函式庫。

僅驗證不燒錄：*Sketch → Verify/Compile*（Ctrl+R）。

若有 `arduino-cli`：
```
arduino-cli compile --fqbn arduino:avr:uno   uno_driver_lightning_maixiang/
arduino-cli compile --fqbn esp32:esp32:esp32 esp32_brain_lightning_maixiang/
```

---

## 接線表

### Arduino Uno（馬達 + 感測器）
| 模組 | 訊號 | Uno 腳位 |
|------|------|----------|
| L9110 左馬達 | A-IA / A-IB | D5 (PWM) / D6 (PWM) |
| L9110 右馬達 | B-IA / B-IB | D9 (PWM) / D3 (PWM) |
| HC-SR04P 超音波 | Trig / Echo | D7 / D8 |
| TCRT5000 循跡 | 左 OUT / 右 OUT | D12 / D4 |
| ESP32 連線 (SoftwareSerial) | RX← / TX→ | D10 / D11 |

### ESP32 DevKit v1（大腦 + 無線）
| 訊號 | ESP32 腳位 |
|------|------------|
| UART2 TX → Uno D10 (RX) | GPIO17 |
| UART2 RX ← Uno D11 (TX) | GPIO16 |

避開 GPIO 6–11（內部 SPI Flash）。

### ⚠️ 板間連線（關鍵安全）
| 連線 | 從 | 到 | 注意 |
|------|----|----|------|
| 指令 | ESP32 GPIO17 (TX, 3.3V) | Uno D10 (RX) | 可直接接（Uno 把 3.3V 當 HIGH） |
| 遙測 | Uno D11 (TX, 5V) | ESP32 GPIO16 (RX, 3.3V) | **必須降壓**：1kΩ+2kΩ 分壓或邏輯準位轉換板，否則可能燒壞 ESP32！ |
| 共地 | Uno GND | ESP32 GND | **必接**，否則 UART 不通 |

馬達用獨立電源；兩板各自供電但共地。

---

## UART 文字協定（9600 baud, 8N1，皆以 `\n` 結尾）

- **ESP32 → Uno**
  - 單字元命令：`M` `O` `T` `F` `B` `L` `R` `S`
  - 比例驅動：`=<left>,<right>`（如 `=180,-120`；各 −255..255；僅手動模式生效）
  - 心跳：`H`（操控端在線時每 200ms 送；Uno 忽略其內容，但用它餵失效保護看門狗）
- **Uno → ESP32**
  - 遙測（每 ~150ms）：`#<mode>,<dist>,<lineL>,<lineR>`（如 `#1,34,0,1`；mode 0/1/2、dist=cm（0 表逾時/無回波）、lineL/lineR=0/1）

兩端皆以換行為框界、忽略未知/不完整行、緩衝區設上限防溢位。**此協定是兩個 sketch 之間的契約，修改時兩邊要同步。**

## 安全與失效保護（重要）

這台是會移動的車，韌體內建多層保護避免「斷線後暴衝」：

1. **操控端離線偵測（ESP32）**：網頁每 200ms 輪詢 `/status` 即為心跳。手機走出 WiFi 範圍、關閉分頁或鎖屏，ESP32 在 `CLIENT_TIMEOUT_MS`(1s) 內偵測到離線，立即對 Uno 送一次 `S` 並停止心跳。
2. **失效保護看門狗（Uno）**：與 ESP32 失聯超過 `LINK_TIMEOUT_MS`(700ms) 沒收到任何位元組，Uno 立即停車並回手動——即使上面那次 `S` 也掉了仍會停。手動與自動模式皆適用。
3. **連續串流控制（網頁）**：搖桿與方向鈕都以 ~10Hz 連續送出目前指令，單一封包掉了下一拍就補正；放開後續送多次 `0,0` 確保停車送達。
4. **緊急停止加固**：`S` 會多送幾次，抵抗 SoftwareSerial 半雙工掉位元組。
5. **超音波故障保護**：避障模式下連續多次無回波（感測器脫線/故障）會保守停車，而非盲目前進。

> 仍建議：實車測試時在馬達電源端加一個**實體總開關**作為最終的人為急停。

### 命令語意
| 命令 | 動作 |
|------|------|
| `M` | 手動模式，停止馬達 |
| `O` | 超音波避障模式 |
| `T` | 紅外線循跡模式 |
| `F`/`B`/`L`/`R` | 手動前/後/左/右（僅手動模式） |
| `S` | 緊急停止 — 停馬達並回手動模式（最高優先權） |
| `=l,r` | 比例左右輪 PWM（僅手動模式，來自網頁搖桿） |

小寫字母會被 `normalizeCommand()` 轉成大寫。

---

## 校正提示

- 車子前後相反 → 交換該馬達兩條控制線。
- 循跡邏輯相反 → 把 Uno 的 `LINE_DETECTED_LEVEL` 改成 `HIGH`。
- 面板顯示「車子斷線」/ 遙測無數值 → 檢查降壓分壓、共地、TX/RX 是否交叉接對（ESP32 TX→Uno RX、Uno TX→ESP32 RX）。
- 速度/距離微調 → 改 Uno sketch 檔頭的速度常數與 `OBSTACLE_DISTANCE_CM`。

---

## 程式風格

- 註解一律繁體中文。
- 常數用 `const byte`/`const int`；邏輯中禁止魔術數字。
- 每個行為（避障、循跡、馬達控制、命令解析、遙測、網頁服務）各自獨立成函式。
