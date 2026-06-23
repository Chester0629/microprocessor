/*
  智能閃電麥香 - 智慧物流自走車 ESP32 大腦韌體（雙板架構）

  角色：ESP32 開 WiFi AP 熱點、用內建 WebServer 服務網頁控制面板，
        把使用者操作透過 UART2 轉發給 Arduino Uno，並接收 Uno 回傳的遙測。

  ESP32（DevKit v1 / ESP-WROOM-32）接線：
    UART2 TX  -> GPIO17 -> Uno D11 (RX)          可直接接（Uno 把 3.3V 讀為 HIGH）
    UART2 RX  <- GPIO16 <- Uno D12 (TX) 需降壓！  此方向（Uno D12 -> GPIO16）須 1kΩ+2kΩ 分壓或邏輯準位板
    GND       <-> Uno GND                        必須共地
    避開 GPIO 6–11（內部 SPI Flash）

  使用方式：
    1. 手機/筆電 WiFi 連到熱點（SSID 見下方常數，密碼同），
    2. 瀏覽器開 http://192.168.4.1/ 即可操控。

  UART 文字協定（9600 baud，皆以 \n 結尾）：
    送 Uno：M/O/T/F/B/L/R/S、=<left>,<right>、H（心跳）；每行附 "*HH" XOR 校驗碼，Uno 校驗失敗即丟棄
    收 Uno：#<mode>,<dist>,<lineL>,<lineR>

  安全機制：
    - 操控端（手機/瀏覽器）離線偵測：/status 每 200ms 輪詢即心跳；逾 CLIENT_TIMEOUT_MS 沒請求即視為離線，
      當下對 Uno 送一次 'S'，並停止心跳，使 Uno 端看門狗於 LINK_TIMEOUT 後也停車（兜底）。
    - 緊急停止 'S' 會多送幾次，抵抗 SoftwareSerial 半雙工掉位元組。
*/

#include <WiFi.h>
#include <WebServer.h>

// ===== WiFi AP 設定（可改）=====
const char *AP_SSID = "Lightning-Maixiang";
const char *AP_PASS = "12345678";  // 至少 8 碼，否則 softAP 會開放或失敗

// ===== UART2 與 Uno 通訊腳位 =====
const int UNO_LINK_RX_PIN = 16;  // 接 Uno D12（此方向需降壓）
const int UNO_LINK_TX_PIN = 17;  // 接 Uno D11
const unsigned long UNO_LINK_BAUD = 9600;

const unsigned long TELEMETRY_STALE_MS = 1000;  // 超過此時間沒收到遙測視為斷線
const unsigned long CLIENT_TIMEOUT_MS   = 1000; // 前端逾此時間沒任何 HTTP 請求 -> 視為操控端離線
const unsigned long HEARTBEAT_TO_UNO_MS = 200;  // 操控端在線時，定期送心跳 'H' 餵 Uno 失效保護看門狗

WebServer server(80);
HardwareSerial UnoLink(2);  // 使用 ESP32 的 UART2

// ===== 遙測快取（由 Uno 回傳更新）=====
int  gMode  = 0;
long gDist  = 0;
int  gLineL = 0;
int  gLineR = 0;
unsigned long gLastTelemetryMs = 0;

// 操控端（瀏覽器）連線狀態
unsigned long gLastClientMs    = 0;  // 最近一次收到前端 HTTP 請求的時間（/status 每 200ms 輪詢即為心跳）
unsigned long gLastHeartbeatMs = 0;
bool gClientWasOnline = false;       // 偵測「在線 -> 離線」邊緣，離線當下對 Uno 送一次 S
int gCommandedMode = 0;              // ESP32 端記錄最後下達的模式(0手動/1避障/2循跡)，供面板即時顯示（不依賴 Uno 遙測）

// 遙測接收緩衝
char telBuf[24];
byte telLen = 0;

// ===== 網頁控制面板 =====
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
const STREAM_MS = 100;     // 操控時以 ~10Hz 連續送出目前指令（單一掉包會在下一拍補正）
const STOP_TAIL_MS = 500;  // 放開後仍續送 0,0 一小段，確保停車指令送達（抵抗掉包）

let curL = 0, curR = 0;    // 目前要送給車子的左右輪 PWM（-255..255）
let engaged = false;       // 是否正在操控（搖桿或方向鈕按住）
let stopAt = 0;            // 放開後續送 0,0 的截止時間戳
let streamTimer = null;
let dragging = false;
let padPointerId = null;   // 目前搖桿拖曳的 pointerId（用於停止時釋放捕捉）

function cmd(c) { fetch('/cmd?c=' + c).catch(()=>{}); }
let driveInFlight = false;
function drive(l, r) {
  if (driveInFlight) return;       // 上一筆還沒回來就跳過，避免 HTTP 塞車排隊造成「操作完才動」的延遲
  driveInFlight = true;
  fetch('/drive?l=' + l + '&r=' + r).catch(()=>{}).finally(() => { driveInFlight = false; });
}

// 連續串流目前指令；放開後續送 0,0 直到 STOP_TAIL_MS 過後才停止計時器
function startStream() {
  if (streamTimer) return;
  streamTimer = setInterval(() => {
    drive(curL, curR);
    if (!engaged && stopAt && Date.now() > stopAt) {
      clearInterval(streamTimer); streamTimer = null; stopAt = 0;
    }
  }, STREAM_MS);
}
function beginDrive(l, r) { curL = l; curR = r; engaged = true; stopAt = 0; startStream(); }
function endDrive() {
  curL = 0; curR = 0; engaged = false; stopAt = Date.now() + STOP_TAIL_MS;
  // 同時拆除任何進行中的搖桿拖曳：否則按下停止後手指仍在拖曳會把指令蓋回非零值，使急停失效。
  dragging = false; resetKnob();
  if (padPointerId !== null) {
    try { if (pad.hasPointerCapture(padPointerId)) pad.releasePointerCapture(padPointerId); } catch (e) {}
    padPointerId = null;
  }
  drive(0, 0); startStream();
}

// 模式 / 停止按鈕（M/O/T/S）：切換前先讓任何進行中的串流驅動歸零
document.querySelectorAll('[data-cmd]').forEach(b => {
  b.addEventListener('click', () => {
    if (engaged || streamTimer) endDrive();
    cmd(b.dataset.cmd);
  });
});

// 方向按鈕：按住用比例通道驅動、放開停（與搖桿共用同一套串流 + 失效保護）
const PRESETS = { F: [200, 200], B: [-180, -180], L: [-170, 170], R: [170, -170] };
document.querySelectorAll('[data-press]').forEach(b => {
  b.addEventListener('pointerdown', e => { e.preventDefault(); const p = PRESETS[b.dataset.press]; beginDrive(p[0], p[1]); });
  const stop = e => { e.preventDefault(); endDrive(); };
  b.addEventListener('pointerup', stop);
  b.addEventListener('pointerleave', stop);
  b.addEventListener('pointercancel', stop);
});

// 虛擬搖桿
const pad = document.getElementById('pad');
const knob = document.getElementById('knob');

function moveKnob(dx, dy) {
  // dx,dy 為 -1..1（已正規化）。畫面位置：中心 110、半徑 70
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
  // 差速混合：上(dy<0)=前進；右(dx>0)=右轉。只更新目前值，實際送出交給串流計時器。
  const f = -dy, t = dx;
  curL = Math.max(-255, Math.min(255, Math.round((f + t) * MAX)));
  curR = Math.max(-255, Math.min(255, Math.round((f - t) * MAX)));
}

pad.addEventListener('pointerdown', e => { dragging = true; padPointerId = e.pointerId; pad.setPointerCapture(e.pointerId); engaged = true; stopAt = 0; startStream(); handle(e); });
pad.addEventListener('pointermove', e => { if (dragging && engaged) handle(e); });
function release() { if (!dragging) return; dragging = false; resetKnob(); endDrive(); }
pad.addEventListener('pointerup', release);
pad.addEventListener('pointercancel', release);

// 遙測輪詢
const modeNames = ['手動', '避障', '循跡'];
function setBadge(el, on, text) { el.className = 'badge ' + (on ? 'on' : 'off'); el.textContent = text; }
let pollInFlight = false;
async function poll() {
  if (pollInFlight) return;
  pollInFlight = true;
  try {
    const r = await fetch('/status');
    const s = await r.json();
    const lk = document.getElementById('link');
    lk.className = 'badge on';
    lk.textContent = '模式：' + (modeNames[s.mode] || '—');
    document.getElementById('tMode').textContent = modeNames[s.mode] || '—';
    document.getElementById('tDist').textContent = (s.dist < 0) ? '—' : (s.dist + ' cm');
    setBadge(document.getElementById('tL'), s.lineL === 1, s.lineL === 1 ? '有線' : '無');
    setBadge(document.getElementById('tR'), s.lineR === 1, s.lineR === 1 ? '有線' : '無');
    ['M','O','T'].forEach((c,i) => {
      document.getElementById('m'+c).classList.toggle('active', s.mode === i);
    });
  } catch (e) {} finally { pollInFlight = false; }
}
setInterval(poll, 200);
poll();
</script>
</body>
</html>
)rawhtml";

// 每行附加 XOR 校驗碼 "*HH"，讓 Uno 能丟棄被雜訊損毀的命令（避免亂值或亂入模式造成暴衝）。
void sendToUno(const String &msg) {
  byte ck = 0;
  for (unsigned int i = 0; i < msg.length(); i++) ck ^= (byte)msg[i];
  char tail[5];
  sprintf(tail, "*%02X", ck);
  UnoLink.print(msg);
  UnoLink.print(tail);
  UnoLink.print('\n');
}

// ---- HTTP 端點 ----
void handleRoot() {
  server.send_P(200, "text/html", INDEX_HTML);
}

void handleCmd() {
  gLastClientMs = millis();
  if (!server.hasArg("c")) { server.send(400, "text/plain", "missing c"); return; }
  String c = server.arg("c");
  if (c.length() != 1 || strchr("MOTFBLRS", c[0]) == NULL) {
    server.send(400, "text/plain", "bad c");
    return;
  }
  char ch = c[0];
  // 記錄目前模式（供面板即時顯示，不必等 Uno 遙測）
  if (ch == 'M' || ch == 'S') gCommandedMode = 0;
  else if (ch == 'O')         gCommandedMode = 1;
  else if (ch == 'T')         gCommandedMode = 2;

  sendToUno(String(ch));
  // 模式切換與緊急停止較關鍵：半雙工可能掉位元組，多送幾次提高送達率。
  if (ch == 'M' || ch == 'O' || ch == 'T' || ch == 'S') {
    sendToUno(String(ch));
    sendToUno(String(ch));
  }
  server.send(200, "text/plain", "ok");
}

void handleDrive() {
  gLastClientMs = millis();
  int left  = constrain(server.arg("l").toInt(), -255, 255);
  int right = constrain(server.arg("r").toInt(), -255, 255);
  sendToUno("=" + String(left) + "," + String(right));
  server.send(200, "text/plain", "ok");
}

void handleStatus() {
  gLastClientMs = millis();
  bool stale = (millis() - gLastTelemetryMs) > TELEMETRY_STALE_MS;
  String json = "{";
  json += "\"mode\":"  + String(gCommandedMode) + ",";
  // gDist==0 代表超音波逾時/無回波（非真的 0cm），與斷線一樣回 -1，前端顯示「—」。
  json += "\"dist\":"  + String((stale || gDist == 0) ? -1 : gDist) + ",";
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

// 監看操控端（瀏覽器）是否還在線：
//  - 在線：定期送心跳 'H' 給 Uno，餵它的失效保護看門狗（自動模式下也維持運轉）。
//  - 剛離線：對 Uno 送一次 'S' 立即停車；之後停止心跳，Uno 看門狗於 LINK_TIMEOUT 後也會接手兜底。
void serviceClientLink() {
  unsigned long now = millis();
  bool clientOnline = (gLastClientMs != 0) && (now - gLastClientMs <= CLIENT_TIMEOUT_MS);

  if (clientOnline) {
    if (now - gLastHeartbeatMs >= HEARTBEAT_TO_UNO_MS) {
      gLastHeartbeatMs = now;
      sendToUno("H");
    }
    gClientWasOnline = true;
  } else if (gClientWasOnline) {
    sendToUno("S");
    gClientWasOnline = false;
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
  serviceClientLink();  // 操控端離線偵測 + 心跳餵狗
}
