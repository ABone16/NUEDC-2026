/*
  ESP32-S3 beacon-side controller.

  - Reads four DIP switches as a 4-bit tag ID.
  - Broadcasts the tag ID to the anchor-side ESP32-S3 over ESP-NOW.
  - Shows the configured 4-bit ID on a two-74HC595 4-digit display.
*/

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_arduino_version.h>

constexpr int SWITCH_PINS[] = {15, 16, 17, 18};

// Two-74HC595 4-digit display. Kept away from switch and debug UART pins.
constexpr int DISPLAY_SCLK_PIN = 10;
constexpr int DISPLAY_RCLK_PIN = 11;
constexpr int DISPLAY_DIO_PIN = 14;
constexpr bool DISPLAY_COMMON_ANODE = true;
constexpr bool DISPLAY_DIGIT_SELECT_ACTIVE_LOW = false;
constexpr bool DISPLAY_SHIFT_DIGIT_BYTE_FIRST = false;
constexpr uint32_t DISPLAY_REFRESH_INTERVAL_US = 2000;

// Optional CH340 text command UART. Wire CH340 TX to GPIO8 and CH340 RX to GPIO9.
constexpr int DEBUG_UART_RX_PIN = 8;
constexpr int DEBUG_UART_TX_PIN = 9;
constexpr uint32_t DEBUG_UART_BAUD = 115200;

constexpr uint8_t ESPNOW_CHANNEL = 1;
constexpr uint32_t ESPNOW_MAGIC = 0x31574255;  // "UWB1" little-endian on ESP32.
constexpr uint8_t ESPNOW_ROLE_ANCHOR = 1;
constexpr uint8_t ESPNOW_ROLE_TAG = 2;
// Fill this with the anchor-side ESP32-S3 WiFi STA MAC printed at boot.
const uint8_t ESPNOW_PEER_MAC[] = {0x7C, 0x4F, 0xAD, 0x24, 0x67, 0x68};
const uint8_t ESPNOW_PMK[] = "uwb-espnow-pmk1";  // 16 bytes including visible chars.
const uint8_t ESPNOW_LMK[] = "uwb-espnow-lmk1";  // Must match on both ESP32 boards.

struct __attribute__((packed)) EspNowIdMessage {
  uint32_t magic;
  uint8_t role;
  uint8_t idBits;
  uint16_t reserved;
  uint32_t uptimeMs;
};

HardwareSerial DebugSerial(2);

bool switchState[4] = {false, false, false, false};
bool lastSwitchState[4] = {false, false, false, false};
uint8_t localTagBits = 0;
uint8_t remoteAnchorBits = 0xFF;
bool espNowMatched = false;
uint32_t lastEspNowSendMs = 0;
uint32_t lastEspNowRecvMs = 0;
bool espNowReady = false;
uint8_t displayDigits[4] = {0, 0, 0, 0};

const uint8_t DISPLAY_SEGMENT_MAP[10] = {
  0b00111111,  // 0
  0b00000110,  // 1
  0b01011011,  // 2
  0b01001111,  // 3
  0b01100110,  // 4
  0b01101101,  // 5
  0b01111101,  // 6
  0b00000111,  // 7
  0b01111111,  // 8
  0b01101111   // 9
};

const uint8_t DISPLAY_DIGIT_MAP[4] = {
  0b00000001,
  0b00000010,
  0b00000100,
  0b00001000
};

uint8_t switchBitsToId() {
  uint8_t value = 0;
  for (size_t i = 0; i < 4; i++) {
    value <<= 1;
    if (switchState[i]) {
      value |= 1;
    }
  }
  return value;
}

void formatBits(uint8_t value, char *buffer, size_t bufferSize) {
  if (bufferSize < 5) {
    return;
  }
  for (uint8_t i = 0; i < 4; i++) {
    buffer[i] = (value & (1 << (3 - i))) ? '1' : '0';
  }
  buffer[4] = '\0';
}

uint8_t displaySegmentByte(uint8_t number) {
  uint8_t value = DISPLAY_SEGMENT_MAP[number % 10];
  return DISPLAY_COMMON_ANODE ? static_cast<uint8_t>(~value) : value;
}

uint8_t displayDigitByte(uint8_t position) {
  uint8_t value = DISPLAY_DIGIT_MAP[position % 4];
  return DISPLAY_DIGIT_SELECT_ACTIVE_LOW ? static_cast<uint8_t>(~value) : value;
}

void writeDisplayBytes(uint8_t digitSelect, uint8_t segments) {
  digitalWrite(DISPLAY_RCLK_PIN, LOW);

  if (DISPLAY_SHIFT_DIGIT_BYTE_FIRST) {
    shiftOut(DISPLAY_DIO_PIN, DISPLAY_SCLK_PIN, MSBFIRST, digitSelect);
    shiftOut(DISPLAY_DIO_PIN, DISPLAY_SCLK_PIN, MSBFIRST, segments);
  } else {
    shiftOut(DISPLAY_DIO_PIN, DISPLAY_SCLK_PIN, MSBFIRST, segments);
    shiftOut(DISPLAY_DIO_PIN, DISPLAY_SCLK_PIN, MSBFIRST, digitSelect);
  }

  digitalWrite(DISPLAY_RCLK_PIN, HIGH);
}

void initDisplay() {
  pinMode(DISPLAY_SCLK_PIN, OUTPUT);
  pinMode(DISPLAY_RCLK_PIN, OUTPUT);
  pinMode(DISPLAY_DIO_PIN, OUTPUT);

  digitalWrite(DISPLAY_SCLK_PIN, LOW);
  digitalWrite(DISPLAY_RCLK_PIN, LOW);
  digitalWrite(DISPLAY_DIO_PIN, LOW);
}

void setDisplayId(uint8_t idBits) {
  idBits &= 0x0F;
  displayDigits[0] = idBits & 0x01;
  displayDigits[1] = (idBits >> 1) & 0x01;
  displayDigits[2] = (idBits >> 2) & 0x01;
  displayDigits[3] = (idBits >> 3) & 0x01;
}

void serviceDisplay() {
  static uint8_t position = 0;
  static uint32_t lastRefreshUs = 0;

  const uint32_t nowUs = micros();
  if (nowUs - lastRefreshUs < DISPLAY_REFRESH_INTERVAL_US) {
    return;
  }
  lastRefreshUs = nowUs;

  writeDisplayBytes(displayDigitByte(position), displaySegmentByte(displayDigits[position]));
  position = (position + 1) % 4;
}

void refreshLocalTagBitsFromSwitches() {
  localTagBits = switchBitsToId();
  setDisplayId(localTagBits);
  espNowMatched = remoteAnchorBits != 0xFF && remoteAnchorBits == localTagBits;
}

void sendEspNowId() {
  if (!espNowReady) {
    return;
  }

  EspNowIdMessage message = {};
  message.magic = ESPNOW_MAGIC;
  message.role = ESPNOW_ROLE_TAG;
  message.idBits = localTagBits;
  message.uptimeMs = millis();

  esp_now_send(ESPNOW_PEER_MAC, reinterpret_cast<const uint8_t *>(&message), sizeof(message));
  lastEspNowSendMs = millis();
}

bool isEspNowPeer(const uint8_t *mac) {
  return memcmp(mac, ESPNOW_PEER_MAC, 6) == 0;
}

void handleEspNowData(const uint8_t *mac, const uint8_t *data, int length) {
  if (!isEspNowPeer(mac)) {
    return;
  }

  if (length != sizeof(EspNowIdMessage)) {
    return;
  }

  EspNowIdMessage message;
  memcpy(&message, data, sizeof(message));
  if (message.magic != ESPNOW_MAGIC || message.role != ESPNOW_ROLE_ANCHOR || message.idBits > 0x0F) {
    return;
  }

  remoteAnchorBits = message.idBits;
  espNowMatched = remoteAnchorBits == localTagBits;
  lastEspNowRecvMs = millis();

  char bits[5];
  formatBits(remoteAnchorBits, bits, sizeof(bits));
  Serial.printf("ESP-NOW anchor=%s match=%s\n", bits, espNowMatched ? "YES" : "NO");
}

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onEspNowRecv(const esp_now_recv_info_t *info, const uint8_t *data, int length) {
  handleEspNowData(info->src_addr, data, length);
}
#else
void onEspNowRecv(const uint8_t *mac, const uint8_t *data, int length) {
  handleEspNowData(mac, data, length);
}
#endif

void initEspNow() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
  Serial.print("Beacon ESP MAC: ");
  Serial.println(WiFi.macAddress());

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    return;
  }

  esp_now_set_pmk(ESPNOW_PMK);

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, ESPNOW_PEER_MAC, 6);
  peer.channel = ESPNOW_CHANNEL;
  peer.encrypt = true;
  memcpy(peer.lmk, ESPNOW_LMK, 16);
  if (esp_now_add_peer(&peer) != ESP_OK) {
    Serial.println("ESP-NOW peer add failed. Check ESPNOW_PEER_MAC.");
    return;
  }

  esp_now_register_recv_cb(onEspNowRecv);
  espNowReady = true;
}

void initPins() {
  for (int pin : SWITCH_PINS) {
    pinMode(pin, INPUT_PULLUP);
  }
}

void readSwitches() {
  for (size_t i = 0; i < 4; i++) {
    switchState[i] = digitalRead(SWITCH_PINS[i]) == LOW;
  }
}

void applyOutputs() {
  bool changed = false;
  for (size_t i = 0; i < 4; i++) {
    if (switchState[i] != lastSwitchState[i]) {
      lastSwitchState[i] = switchState[i];
      changed = true;
    }
  }

  if (changed) {
    refreshLocalTagBitsFromSwitches();
    sendEspNowId();
    char bits[5];
    formatBits(localTagBits, bits, sizeof(bits));
    Serial.printf("Local tag ID=%s\n", bits);
  }
}

void printHelp() {
  const char *helpText = "Commands:\r\n  help";
  Serial.println(helpText);
  DebugSerial.println(helpText);
}

String usbLine;
String debugUartLine;

String tokenAt(const String &line, uint8_t index) {
  int start = 0;
  uint8_t current = 0;
  while (start < line.length()) {
    while (start < line.length() && line[start] == ' ') {
      start++;
    }
    int end = line.indexOf(' ', start);
    if (end < 0) {
      end = line.length();
    }
    if (current == index) {
      return line.substring(start, end);
    }
    current++;
    start = end + 1;
  }
  return "";
}

void handleUsbCommand(String line) {
  line.trim();
  line.toLowerCase();
  if (line.length() == 0) {
    return;
  }

  const String command = tokenAt(line, 0);
  if (command == "help") {
    printHelp();
  } else {
    Serial.println("Unknown command. Type: help");
  }
}

void readCommandStream(Stream &stream, String &lineBuffer) {
  while (stream.available()) {
    const char ch = static_cast<char>(stream.read());
    if (ch == '\r') {
      continue;
    }
    if (ch == '\n') {
      handleUsbCommand(lineBuffer);
      lineBuffer = "";
      continue;
    }
    if (lineBuffer.length() < 80) {
      lineBuffer += ch;
    }
  }
}

void readUsbCommands() {
  readCommandStream(Serial, usbLine);
  readCommandStream(DebugSerial, debugUartLine);
}

void setup() {
  Serial.begin(115200);
  DebugSerial.begin(DEBUG_UART_BAUD, SERIAL_8N1, DEBUG_UART_RX_PIN, DEBUG_UART_TX_PIN);
  initPins();
  initDisplay();
  initEspNow();

  readSwitches();
  refreshLocalTagBitsFromSwitches();
  for (size_t i = 0; i < 4; i++) {
    lastSwitchState[i] = switchState[i];
  }

  char bits[5];
  formatBits(localTagBits, bits, sizeof(bits));
  Serial.printf("Beacon ESP ready, local tag ID=%s\n", bits);
  printHelp();
  sendEspNowId();
}

void loop() {
  serviceDisplay();
  readSwitches();
  applyOutputs();
  readUsbCommands();

  if (millis() - lastEspNowSendMs >= 500) {
    sendEspNowId();
  }
}
