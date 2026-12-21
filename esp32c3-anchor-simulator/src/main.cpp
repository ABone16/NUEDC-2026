#include <Preferences.h>
#include <WebServer.h>
#include <WiFi.h>
#include <esp_system.h>

namespace {

constexpr char AP_SSID[] = "UWB-Anchor-Sim";
constexpr char AP_PASSWORD[] = "uwb12345";

constexpr uint8_t UART_TX_PIN = 4;
constexpr uint8_t UART_RX_PIN = 5;
constexpr uint32_t UART_BAUD = 115200;

constexpr size_t FRAME_SIZE = 37;
constexpr uint16_t PROTOCOL_VERSION = 0x0100;
constexpr uint16_t COMMAND_POSITION = 0x2001;
constexpr uint32_t MIN_INTERVAL_MS = 25;
constexpr uint32_t MAX_INTERVAL_MS = 10000;
constexpr uint32_t RANDOM_MIN_DISTANCE_CM = 20;
constexpr uint32_t RANDOM_MAX_DISTANCE_CM = 400;
constexpr int16_t RANDOM_MIN_AZIMUTH_DEG = -45;
constexpr int16_t RANDOM_MAX_AZIMUTH_DEG = 45;
constexpr int16_t RANDOM_MIN_ELEVATION_DEG = -10;
constexpr int16_t RANDOM_MAX_ELEVATION_DEG = 10;

struct SimulatorConfig {
  uint32_t anchorId = 0x0000AAA2;
  uint32_t tagId = 0x0000AAA1;
  uint32_t distanceCm = 25;
  int16_t azimuthDeg = 18;
  int16_t elevationDeg = -54;
  uint16_t tagStatus = 0x1234;
  uint16_t batchSn = 0;
  uint32_t intervalMs = 100;
  bool running = true;
  bool randomMove = false;
};

HardwareSerial anchorSerial(1);
Preferences preferences;
WebServer server(80);
SimulatorConfig config;

uint16_t sequenceId = 0;
uint32_t frameCount = 0;
uint32_t lastFrameAt = 0;
uint8_t lastFrame[FRAME_SIZE] = {};
float randomDistanceCm = 25.0f;
float randomAzimuthDeg = 18.0f;
float randomElevationDeg = -2.0f;
float randomDistanceVelocity = 1.2f;
float randomAzimuthVelocity = 0.7f;
float randomElevationVelocity = 0.2f;

const char INDEX_HTML[] PROGMEM = R"HTML(
<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>UWB 模拟基站</title>
  <style>
    :root { color-scheme: dark; --bg:#101416; --panel:#171d20; --line:#344047; --text:#f1f5f6; --muted:#9facb2; --cyan:#35c4c8; --green:#76d46b; --amber:#ffbd59; --red:#ff6b65; }
    * { box-sizing:border-box; }
    body { margin:0; background:var(--bg); color:var(--text); font:15px/1.45 system-ui,"Microsoft YaHei",sans-serif; }
    header { border-bottom:1px solid var(--line); padding:20px max(18px,calc((100vw - 980px)/2)); display:flex; justify-content:space-between; align-items:center; gap:16px; }
    h1 { margin:0; font-size:22px; font-weight:700; }
    .live { color:var(--green); font:700 13px ui-monospace,monospace; }
    main { max-width:980px; margin:auto; padding:24px 18px 40px; display:grid; grid-template-columns:minmax(0,1fr) 300px; gap:24px; }
    section { min-width:0; }
    h2 { margin:0 0 14px; font-size:15px; color:var(--muted); text-transform:uppercase; }
    form { display:grid; grid-template-columns:1fr 1fr; gap:14px 18px; }
    label { display:grid; gap:6px; color:var(--muted); }
    input { width:100%; border:1px solid var(--line); border-radius:5px; background:#0d1113; color:var(--text); padding:10px 11px; font:15px ui-monospace,monospace; outline:none; }
    input[type="checkbox"] { width:auto; transform:scale(1.2); }
    input:focus { border-color:var(--cyan); }
    .actions { grid-column:1/-1; display:flex; gap:10px; padding-top:8px; }
    button { border:1px solid var(--line); border-radius:5px; padding:10px 16px; background:#253036; color:var(--text); font-weight:700; cursor:pointer; }
    button.primary { border-color:var(--cyan); background:var(--cyan); color:#071113; }
    button.danger { border-color:var(--red); color:var(--red); background:transparent; }
    .stats { display:grid; grid-template-columns:1fr 1fr; border:1px solid var(--line); }
    .stat { padding:13px; border-right:1px solid var(--line); border-bottom:1px solid var(--line); }
    .stat:nth-child(2n) { border-right:0; }
    .stat:nth-last-child(-n+2) { border-bottom:0; }
    .stat small { display:block; color:var(--muted); margin-bottom:3px; }
    .stat strong { font:700 18px ui-monospace,monospace; }
    .frame { margin-top:20px; padding:14px; background:#090c0d; border-left:3px solid var(--amber); color:#e7d5b6; overflow-wrap:anywhere; font:13px/1.7 ui-monospace,monospace; }
    .note { color:var(--muted); font-size:13px; margin-top:14px; }
    #message { min-height:22px; color:var(--green); }
    @media (max-width:760px) { main { grid-template-columns:1fr; } header { align-items:flex-start; } }
    @media (max-width:480px) { form { grid-template-columns:1fr; } .actions { grid-column:1; flex-wrap:wrap; } }
  </style>
</head>
<body>
  <header><h1>UWB 模拟基站</h1><span class="live" id="runState">连接中</span></header>
  <main>
    <section>
      <h2>0x2001 通讯信标数据</h2>
      <form id="configForm">
        <label>基站 ID（8 位 HEX）<input name="anchorId" maxlength="8" pattern="[0-9A-Fa-f]{1,8}" required></label>
        <label>信标 ID（8 位 HEX）<input name="tagId" maxlength="8" pattern="[0-9A-Fa-f]{1,8}" required></label>
        <label>距离（cm）<input name="distanceCm" type="number" min="0" max="4294967295" required></label>
        <label>发送周期（ms）<input name="intervalMs" type="number" min="25" max="10000" required></label>
        <label>方位角（°）<input name="azimuthDeg" type="number" min="-32768" max="32767" required></label>
        <label>俯仰角（°）<input name="elevationDeg" type="number" min="-32768" max="32767" required></label>
        <label>标签状态（4 位 HEX）<input name="tagStatus" maxlength="4" pattern="[0-9A-Fa-f]{1,4}" required></label>
        <label>下一个测距序号<input name="batchSn" type="number" min="0" max="65535" required></label>
        <label style="display:flex;align-items:center;gap:10px;color:var(--text)"><input name="randomMove" type="checkbox" value="1"> 随机连续移动</label>
        <div class="actions">
          <button class="primary" type="submit">应用并保存</button>
          <button type="button" id="sendOnce">立即发送</button>
          <button class="danger" type="button" id="toggleRun">暂停输出</button>
        </div>
      </form>
      <p id="message"></p>
    </section>
    <section>
      <h2>设备状态</h2>
      <div class="stats">
        <div class="stat"><small>已发送</small><strong id="frameCount">0</strong></div>
        <div class="stat"><small>流水号</small><strong id="sequenceId">0</strong></div>
        <div class="stat"><small>频率</small><strong id="rateHz">0 Hz</strong></div>
        <div class="stat"><small>客户端</small><strong id="clients">0</strong></div>
      </div>
      <div class="frame" id="frameHex">等待首帧</div>
      <p class="note">UART1: 115200 8N1 · TX GPIO4 · RX GPIO5<br>协议版本 0x0100 · XOR 校验</p>
    </section>
  </main>
  <script>
    const form = document.querySelector('#configForm');
    const fields = [...form.elements].filter(x => x.name);
    let loaded = false;
    let running = true;

    async function refresh() {
      try {
        const state = await fetch('/api/state', {cache:'no-store'}).then(r => r.json());
        if (!loaded) {
          fields.forEach(el => {
            if (el.type === 'checkbox') el.checked = !!state[el.name];
            else el.value = state[el.name];
          });
          loaded = true;
        }
        running = state.running;
        document.querySelector('#runState').textContent = running ? '● 正在输出' : '■ 已暂停';
        document.querySelector('#runState').style.color = running ? 'var(--green)' : 'var(--red)';
        document.querySelector('#toggleRun').textContent = running ? '暂停输出' : '开始输出';
        document.querySelector('#frameCount').textContent = state.frameCount;
        document.querySelector('#sequenceId').textContent = state.sequenceId;
        document.querySelector('#rateHz').textContent = state.rateHz + ' Hz';
        document.querySelector('#clients').textContent = state.clients;
        document.querySelector('#frameHex').textContent = state.frameHex || '等待首帧';
      } catch (_) {
        document.querySelector('#runState').textContent = '连接断开';
        document.querySelector('#runState').style.color = 'var(--red)';
      }
    }

    form.addEventListener('submit', async event => {
      event.preventDefault();
      const body = new URLSearchParams(new FormData(form));
      const response = await fetch('/api/config', {method:'POST', body});
      document.querySelector('#message').textContent = await response.text();
      loaded = false;
      refresh();
    });
    document.querySelector('#sendOnce').onclick = async () => { await fetch('/api/send', {method:'POST'}); refresh(); };
    document.querySelector('#toggleRun').onclick = async () => {
      await fetch('/api/run', {method:'POST', body:new URLSearchParams({running:running ? '0' : '1'})});
      refresh();
    };
    refresh();
    setInterval(refresh, 1000);
  </script>
</body>
</html>
)HTML";

void writeBe16(uint8_t *target, uint16_t value) {
  target[0] = static_cast<uint8_t>(value >> 8);
  target[1] = static_cast<uint8_t>(value);
}

void writeBe32(uint8_t *target, uint32_t value) {
  target[0] = static_cast<uint8_t>(value >> 24);
  target[1] = static_cast<uint8_t>(value >> 16);
  target[2] = static_cast<uint8_t>(value >> 8);
  target[3] = static_cast<uint8_t>(value);
}

uint8_t calculateXor(const uint8_t *data, size_t length) {
  uint8_t result = 0;
  for (size_t i = 0; i < length; ++i) {
    result ^= data[i];
  }
  return result;
}

String frameToHex(const uint8_t *frame, size_t length) {
  String result;
  result.reserve(length * 3);
  char byteText[4];
  for (size_t i = 0; i < length; ++i) {
    snprintf(byteText, sizeof(byteText), "%02X", frame[i]);
    if (i > 0) result += ' ';
    result += byteText;
  }
  return result;
}

void buildPositionFrame(uint8_t *frame) {
  memset(frame, 0, FRAME_SIZE);
  memset(frame, 0xFF, 4);
  writeBe16(&frame[4], FRAME_SIZE);
  writeBe16(&frame[6], sequenceId);
  writeBe16(&frame[8], COMMAND_POSITION);
  writeBe16(&frame[10], PROTOCOL_VERSION);
  writeBe32(&frame[12], config.anchorId);
  writeBe32(&frame[16], config.tagId);
  writeBe32(&frame[20], config.distanceCm);
  writeBe16(&frame[24], static_cast<uint16_t>(config.azimuthDeg));
  writeBe16(&frame[26], static_cast<uint16_t>(config.elevationDeg));
  writeBe16(&frame[28], config.tagStatus);
  writeBe16(&frame[30], config.batchSn);
  frame[36] = calculateXor(frame, 36);
}

void updateRandomMove() {
  if (!config.randomMove) return;

  randomDistanceVelocity += random(-20, 21) / 100.0f;
  randomAzimuthVelocity += random(-15, 16) / 100.0f;
  randomElevationVelocity += random(-8, 9) / 100.0f;

  randomDistanceVelocity = constrain(randomDistanceVelocity, -3.5f, 3.5f);
  randomAzimuthVelocity = constrain(randomAzimuthVelocity, -2.2f, 2.2f);
  randomElevationVelocity = constrain(randomElevationVelocity, -0.8f, 0.8f);

  randomDistanceCm += randomDistanceVelocity;
  randomAzimuthDeg += randomAzimuthVelocity;
  randomElevationDeg += randomElevationVelocity;

  if (randomDistanceCm < RANDOM_MIN_DISTANCE_CM || randomDistanceCm > RANDOM_MAX_DISTANCE_CM) {
    randomDistanceCm = constrain(randomDistanceCm, static_cast<float>(RANDOM_MIN_DISTANCE_CM), static_cast<float>(RANDOM_MAX_DISTANCE_CM));
    randomDistanceVelocity = -randomDistanceVelocity;
  }
  if (randomAzimuthDeg < RANDOM_MIN_AZIMUTH_DEG || randomAzimuthDeg > RANDOM_MAX_AZIMUTH_DEG) {
    randomAzimuthDeg = constrain(randomAzimuthDeg, static_cast<float>(RANDOM_MIN_AZIMUTH_DEG), static_cast<float>(RANDOM_MAX_AZIMUTH_DEG));
    randomAzimuthVelocity = -randomAzimuthVelocity;
  }
  if (randomElevationDeg < RANDOM_MIN_ELEVATION_DEG || randomElevationDeg > RANDOM_MAX_ELEVATION_DEG) {
    randomElevationDeg = constrain(randomElevationDeg, static_cast<float>(RANDOM_MIN_ELEVATION_DEG), static_cast<float>(RANDOM_MAX_ELEVATION_DEG));
    randomElevationVelocity = -randomElevationVelocity;
  }

  config.distanceCm = static_cast<uint32_t>(randomDistanceCm + 0.5f);
  config.azimuthDeg = static_cast<int16_t>(randomAzimuthDeg + (randomAzimuthDeg >= 0 ? 0.5f : -0.5f));
  config.elevationDeg = static_cast<int16_t>(randomElevationDeg + (randomElevationDeg >= 0 ? 0.5f : -0.5f));
}

void sendPositionFrame() {
  updateRandomMove();
  buildPositionFrame(lastFrame);
  anchorSerial.write(lastFrame, FRAME_SIZE);
  anchorSerial.flush();
  Serial.println(frameToHex(lastFrame, FRAME_SIZE));
  ++sequenceId;
  ++config.batchSn;
  ++frameCount;
  lastFrameAt = millis();
}

void saveConfig() {
  preferences.begin("uwb-anchor", false);
  preferences.putULong("anchor", config.anchorId);
  preferences.putULong("tag", config.tagId);
  preferences.putULong("distance", config.distanceCm);
  preferences.putShort("azimuth", config.azimuthDeg);
  preferences.putShort("elevation", config.elevationDeg);
  preferences.putUShort("status", config.tagStatus);
  preferences.putULong("interval", config.intervalMs);
  preferences.putBool("running", config.running);
  preferences.putBool("random", config.randomMove);
  preferences.end();
}

void loadConfig() {
  preferences.begin("uwb-anchor", true);
  config.anchorId = preferences.getULong("anchor", config.anchorId);
  config.tagId = preferences.getULong("tag", config.tagId);
  config.distanceCm = preferences.getULong("distance", config.distanceCm);
  config.azimuthDeg = preferences.getShort("azimuth", config.azimuthDeg);
  config.elevationDeg = preferences.getShort("elevation", config.elevationDeg);
  config.tagStatus = preferences.getUShort("status", config.tagStatus);
  config.intervalMs = preferences.getULong("interval", config.intervalMs);
  config.running = preferences.getBool("running", config.running);
  config.randomMove = preferences.getBool("random", config.randomMove);
  preferences.end();
  config.intervalMs = constrain(config.intervalMs, MIN_INTERVAL_MS, MAX_INTERVAL_MS);
  randomDistanceCm = static_cast<float>(constrain(config.distanceCm, RANDOM_MIN_DISTANCE_CM, RANDOM_MAX_DISTANCE_CM));
  randomAzimuthDeg = static_cast<float>(constrain(config.azimuthDeg, RANDOM_MIN_AZIMUTH_DEG, RANDOM_MAX_AZIMUTH_DEG));
  randomElevationDeg = static_cast<float>(constrain(config.elevationDeg, RANDOM_MIN_ELEVATION_DEG, RANDOM_MAX_ELEVATION_DEG));
}

bool parseUnsigned(const String &text, uint32_t maxValue, uint32_t &value, int base = 10) {
  if (text.isEmpty()) return false;
  char *end = nullptr;
  const unsigned long parsed = strtoul(text.c_str(), &end, base);
  if (*end != '\0' || parsed > maxValue) return false;
  value = parsed;
  return true;
}

bool parseSigned16(const String &text, int16_t &value) {
  if (text.isEmpty()) return false;
  char *end = nullptr;
  const long parsed = strtol(text.c_str(), &end, 10);
  if (*end != '\0' || parsed < INT16_MIN || parsed > INT16_MAX) return false;
  value = static_cast<int16_t>(parsed);
  return true;
}

String idToHex(uint32_t value) {
  char text[9];
  snprintf(text, sizeof(text), "%08lX", static_cast<unsigned long>(value));
  return String(text);
}

String statusToHex(uint16_t value) {
  char text[5];
  snprintf(text, sizeof(text), "%04X", value);
  return String(text);
}

void sendStateJson() {
  const String frameHex = frameCount > 0 ? frameToHex(lastFrame, FRAME_SIZE) : "";
  String json;
  json.reserve(500);
  json += F("{\"anchorId\":\""); json += idToHex(config.anchorId);
  json += F("\",\"tagId\":\""); json += idToHex(config.tagId);
  json += F("\",\"distanceCm\":"); json += config.distanceCm;
  json += F(",\"azimuthDeg\":"); json += config.azimuthDeg;
  json += F(",\"elevationDeg\":"); json += config.elevationDeg;
  json += F(",\"tagStatus\":\""); json += statusToHex(config.tagStatus);
  json += F("\",\"batchSn\":"); json += config.batchSn;
  json += F(",\"intervalMs\":"); json += config.intervalMs;
  json += F(",\"running\":"); json += config.running ? F("true") : F("false");
  json += F(",\"randomMove\":"); json += config.randomMove ? F("true") : F("false");
  json += F(",\"frameCount\":"); json += frameCount;
  json += F(",\"sequenceId\":"); json += sequenceId;
  json += F(",\"rateHz\":"); json += String(1000.0f / config.intervalMs, 1);
  json += F(",\"clients\":"); json += WiFi.softAPgetStationNum();
  json += F(",\"frameHex\":\""); json += frameHex; json += F("\"}");
  server.send(200, "application/json", json);
}

void handleConfigUpdate() {
  uint32_t anchorId, tagId, distanceCm, intervalMs, tagStatus, batchSn;
  int16_t azimuthDeg, elevationDeg;
  const bool valid =
      parseUnsigned(server.arg("anchorId"), UINT32_MAX, anchorId, 16) &&
      parseUnsigned(server.arg("tagId"), UINT32_MAX, tagId, 16) &&
      parseUnsigned(server.arg("distanceCm"), UINT32_MAX, distanceCm) &&
      parseUnsigned(server.arg("intervalMs"), MAX_INTERVAL_MS, intervalMs) && intervalMs >= MIN_INTERVAL_MS &&
      parseSigned16(server.arg("azimuthDeg"), azimuthDeg) &&
      parseSigned16(server.arg("elevationDeg"), elevationDeg) &&
      parseUnsigned(server.arg("tagStatus"), UINT16_MAX, tagStatus, 16) &&
      parseUnsigned(server.arg("batchSn"), UINT16_MAX, batchSn);

  if (!valid) {
    server.send(400, "text/plain; charset=utf-8", "参数无效，请检查取值范围");
    return;
  }

  config.anchorId = anchorId;
  config.tagId = tagId;
  config.distanceCm = distanceCm;
  config.intervalMs = intervalMs;
  config.azimuthDeg = azimuthDeg;
  config.elevationDeg = elevationDeg;
  config.tagStatus = static_cast<uint16_t>(tagStatus);
  config.batchSn = static_cast<uint16_t>(batchSn);
  config.randomMove = server.hasArg("randomMove");
  randomDistanceCm = static_cast<float>(constrain(config.distanceCm, RANDOM_MIN_DISTANCE_CM, RANDOM_MAX_DISTANCE_CM));
  randomAzimuthDeg = static_cast<float>(constrain(config.azimuthDeg, RANDOM_MIN_AZIMUTH_DEG, RANDOM_MAX_AZIMUTH_DEG));
  randomElevationDeg = static_cast<float>(constrain(config.elevationDeg, RANDOM_MIN_ELEVATION_DEG, RANDOM_MAX_ELEVATION_DEG));
  saveConfig();
  server.send(200, "text/plain; charset=utf-8", "配置已应用并写入设备");
}

void setupWebServer() {
  server.on("/", HTTP_GET, [] { server.send_P(200, "text/html; charset=utf-8", INDEX_HTML); });
  server.on("/api/state", HTTP_GET, sendStateJson);
  server.on("/api/config", HTTP_POST, handleConfigUpdate);
  server.on("/api/send", HTTP_POST, [] {
    sendPositionFrame();
    server.send(204);
  });
  server.on("/api/run", HTTP_POST, [] {
    config.running = server.arg("running") == "1";
    saveConfig();
    server.send(204);
  });
  server.onNotFound([] { server.send(404, "text/plain", "Not found"); });
  server.begin();
}

}  // namespace

void setup() {
  Serial.begin(115200);
  delay(1500);
  randomSeed(esp_random());
  loadConfig();

  anchorSerial.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD);
  setupWebServer();

  Serial.printf("UWB anchor simulator: http://%s\n", WiFi.softAPIP().toString().c_str());
  Serial.printf("UART1 TX=%u RX=%u, 115200 8N1\n", UART_TX_PIN, UART_RX_PIN);
}

void loop() {
  server.handleClient();

  if (config.running && millis() - lastFrameAt >= config.intervalMs) {
    sendPositionFrame();
  }
}
