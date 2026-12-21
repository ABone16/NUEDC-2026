/*
  ESP32-S3 peripheral demo for Arduino.

  Required libraries:
  - LovyanGFX
  - lvgl

  LCD module pins: BL, CS, DC, RESET, SDA, SCL, VCC, GND.
  On this SPI LCD, SDA is MOSI and SCL is SCLK.
*/

#include <LovyanGFX.hpp>
#define LV_CONF_INCLUDE_SIMPLE
#include <lvgl.h>

#if LV_COLOR_DEPTH != 16
#error "Set LV_COLOR_DEPTH to 16 in lv_conf.h for RGB565 SPI LCD flushing."
#endif

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_arduino_version.h>
#include <math.h>

// -------- Pin map --------
// 8-pin SPI LCD: BL, CS, DC, RESET, SDA(MOSI), SCL(SCLK), VCC, GND.
constexpr int LCD_BACKLIGHT_PIN = 42;
constexpr int LCD_CS_PIN = 10;
constexpr int LCD_DC_PIN = 39;
constexpr int LCD_RST_PIN = 11;
constexpr int LCD_MOSI_PIN = 40;
constexpr int LCD_SCLK_PIN = 41;

// 1.14-inch 135x240 ST7789 status LCD, sharing MOSI/SCLK with the main LCD.
constexpr int RADAR_LCD_CS_PIN = 14;
constexpr int RADAR_LCD_DC_PIN = 38;
constexpr int RADAR_LCD_RST_PIN = 3;
constexpr int RADAR_LCD_BACKLIGHT_PIN = 2;

// User peripherals. These avoid LCD, USB, flash/PSRAM, and common boot pins.
constexpr int LED_PINS[] = {4, 5, 6, 7};
constexpr int SWITCH_PINS[] = {15, 16, 17, 18};
constexpr int BUZZER_PIN = 21;

// Anchor UART1. Wire ESP32-S3 TX to base-station RX, and RX to base-station TX.
constexpr int UART_RX_PIN = 12;
constexpr int UART_TX_PIN = 13;
constexpr uint32_t UART_BAUD = 115200;

// ASR voice module UART. Wire ESP32-S3 TX to ASR RX, and RX to ASR TX.
constexpr int ASR_UART_RX_PIN = 8;
constexpr int ASR_UART_TX_PIN = 9;
constexpr uint32_t ASR_UART_BAUD = 115200;

constexpr int LCD_NATIVE_WIDTH = 240;
constexpr int LCD_NATIVE_HEIGHT = 320;
constexpr int STATUS_LCD_NATIVE_WIDTH = 135;
constexpr int STATUS_LCD_NATIVE_HEIGHT = 240;
constexpr int STATUS_LCD_MEMORY_WIDTH = 240;
constexpr int STATUS_LCD_MEMORY_HEIGHT = 320;
constexpr int STATUS_LCD_OFFSET_X = 52;
constexpr int STATUS_LCD_OFFSET_Y = 40;
constexpr int LCD_WIDTH = 320;
constexpr int LCD_HEIGHT = 240;
constexpr int STATUS_LCD_WIDTH = 240;
constexpr int STATUS_LCD_HEIGHT = 135;
constexpr bool STATUS_LCD_SOFTWARE_INVERT = true;
constexpr uint32_t LCD_SPI_SPEED = 20000000;
constexpr uint32_t RADAR_LCD_SPI_SPEED = 16000000;
constexpr uint32_t RADAR_MAX_DISTANCE_CM = 400;
constexpr uint32_t DISPLAY_MAX_DISTANCE_CM = 320;
constexpr uint32_t ANCHOR_CYLINDER_RADIUS_CM = 30;
constexpr uint32_t UNLOCK_ZONE_CM = 100;
constexpr uint32_t WELCOME_ZONE_CM = 200;
constexpr uint32_t BUZZER_ACTIVE_DISTANCE_CM = 200;
constexpr uint32_t DISTANCE_LED_PULSE_MS = 1000;
constexpr uint32_t STATUS_POPUP_DURATION_MS = 2000;
constexpr int16_t ZONE_AZIMUTH_LIMIT_DEG = 45;
constexpr uint32_t COLOR_BG = 0x000000;
constexpr uint32_t COLOR_ON = 0x22C55E;
constexpr uint32_t COLOR_OFF = 0x7B7F7B;
constexpr uint32_t COLOR_ORANGE = 0xF97316;
constexpr uint32_t COLOR_GRID = 0x3A3A3A;
constexpr uint32_t COLOR_WHITE = 0xFFFFFF;
constexpr uint32_t COLOR_RED = 0xEF4444;
constexpr uint32_t COLOR_YELLOW = 0xEAB308;
constexpr uint32_t COLOR_CYAN = 0x06B6D4;
constexpr uint8_t ESPNOW_CHANNEL = 1;
constexpr uint32_t ESPNOW_MAGIC = 0x31574255;  // "UWB1" little-endian on ESP32.
constexpr uint8_t ESPNOW_ROLE_ANCHOR = 1;
constexpr uint8_t ESPNOW_ROLE_TAG = 2;
constexpr uint32_t ESPNOW_LINK_TIMEOUT_MS = 1000;
constexpr uint32_t ANCHOR_UART_LINK_TIMEOUT_MS = 3000;
constexpr double DISTANCE_FILTER_INITIAL_ERROR = 10.0;
constexpr double DISTANCE_FILTER_PROCESS_NOISE = 0.01;
constexpr double DISTANCE_FILTER_MEASUREMENT_NOISE = 10.0;
constexpr double DISTANCE_FILTER_FAST_THRESHOLD = 12.0;
constexpr double DISTANCE_FILTER_FAST_GAIN = 20.0;
constexpr double AZIMUTH_FILTER_INITIAL_ERROR = 10.0;
constexpr double AZIMUTH_FILTER_PROCESS_NOISE = 0.01;
constexpr double AZIMUTH_FILTER_MEASUREMENT_NOISE = 60.0;
constexpr double AZIMUTH_FILTER_FAST_THRESHOLD = 6.0;
constexpr double AZIMUTH_FILTER_FAST_GAIN = 18.0;
// Fill this with the beacon-side ESP32-S3 WiFi STA MAC printed at boot.
const uint8_t ESPNOW_PEER_MAC[] = {0x14, 0xC1, 0x9F, 0x42, 0x96, 0x38};
const uint8_t ESPNOW_PMK[] = "uwb-espnow-pmk1";  // 16 bytes including visible chars.
const uint8_t ESPNOW_LMK[] = "uwb-espnow-lmk1";  // Must match on both ESP32 boards.

struct __attribute__((packed)) EspNowIdMessage {
  uint32_t magic;
  uint8_t role;
  uint8_t idBits;
  uint16_t reserved;
  uint32_t uptimeMs;
};

enum ZoneState : uint8_t {
  ZONE_NONE,
  ZONE_SENSE,
  ZONE_WELCOME,
  ZONE_UNLOCK,
};

const uint8_t ASR_WELCOME_HOME[] = {0xAA, 0x55, 0x01, 0x61, 0x55, 0xAA};
const uint8_t ASR_UNLOCKED[] = {0xAA, 0x55, 0x02, 0x62, 0x55, 0xAA};
const uint8_t ASR_LOCKED[] = {0xAA, 0x55, 0x03, 0x63, 0x55, 0xAA};
const uint8_t ASR_GOODBYE[] = {0xAA, 0x55, 0x04, 0x64, 0x55, 0xAA};
const uint8_t ASR_INTRUDER[] = {0xAA, 0x55, 0x05, 0x65, 0x55, 0xAA};
const char TEXT_ID_DISCONNECTED[] = "ID OFFLINE";
const char TEXT_REACH_WELCOME[] = "ENTER WELCOME";
const char TEXT_REACH_UNLOCK[] = "ENTER UNLOCK";
const char TEXT_LEAVE_UNLOCK[] = "EXIT UNLOCK";
const char TEXT_LEAVE_WELCOME[] = "EXIT WELCOME";
const char TEXT_ZONE_STATUS_NONE[] = "";

class MainDisplay : public lgfx::LGFX_Device {
  lgfx::Panel_ST7789 _panel;
  lgfx::Bus_SPI _bus;

 public:
  MainDisplay() {
    auto busConfig = _bus.config();
    busConfig.spi_host = SPI2_HOST;
    busConfig.spi_mode = 0;
    busConfig.freq_write = LCD_SPI_SPEED;
    busConfig.freq_read = LCD_SPI_SPEED;
    busConfig.spi_3wire = false;
    busConfig.use_lock = true;
    busConfig.dma_channel = SPI_DMA_CH_AUTO;
    busConfig.pin_sclk = LCD_SCLK_PIN;
    busConfig.pin_mosi = LCD_MOSI_PIN;
    busConfig.pin_miso = -1;
    busConfig.pin_dc = LCD_DC_PIN;
    _bus.config(busConfig);
    _panel.setBus(&_bus);

    auto panelConfig = _panel.config();
    panelConfig.pin_cs = LCD_CS_PIN;
    panelConfig.pin_rst = LCD_RST_PIN;
    panelConfig.pin_busy = -1;
    panelConfig.panel_width = LCD_NATIVE_WIDTH;
    panelConfig.panel_height = LCD_NATIVE_HEIGHT;
    panelConfig.memory_width = LCD_NATIVE_WIDTH;
    panelConfig.memory_height = LCD_NATIVE_HEIGHT;
    panelConfig.offset_x = 0;
    panelConfig.offset_y = 0;
    panelConfig.offset_rotation = 0;
    panelConfig.dummy_read_pixel = 8;
    panelConfig.dummy_read_bits = 1;
    panelConfig.readable = false;
    panelConfig.invert = false;
    panelConfig.rgb_order = false;
    panelConfig.dlen_16bit = false;
    panelConfig.bus_shared = true;
    _panel.config(panelConfig);
    setPanel(&_panel);
  }
};

class StatusDisplay : public lgfx::LGFX_Device {
  lgfx::Panel_ST7789 _panel;
  lgfx::Bus_SPI _bus;

 public:
  StatusDisplay() {
    auto busConfig = _bus.config();
    busConfig.spi_host = SPI2_HOST;
    busConfig.spi_mode = 0;
    busConfig.freq_write = RADAR_LCD_SPI_SPEED;
    busConfig.freq_read = RADAR_LCD_SPI_SPEED;
    busConfig.spi_3wire = false;
    busConfig.use_lock = true;
    busConfig.dma_channel = SPI_DMA_CH_AUTO;
    busConfig.pin_sclk = LCD_SCLK_PIN;
    busConfig.pin_mosi = LCD_MOSI_PIN;
    busConfig.pin_miso = -1;
    busConfig.pin_dc = RADAR_LCD_DC_PIN;
    _bus.config(busConfig);
    _panel.setBus(&_bus);

    auto panelConfig = _panel.config();
    panelConfig.pin_cs = RADAR_LCD_CS_PIN;
    panelConfig.pin_rst = RADAR_LCD_RST_PIN;
    panelConfig.pin_busy = -1;
    panelConfig.panel_width = STATUS_LCD_NATIVE_WIDTH;
    panelConfig.panel_height = STATUS_LCD_NATIVE_HEIGHT;
    panelConfig.memory_width = STATUS_LCD_MEMORY_WIDTH;
    panelConfig.memory_height = STATUS_LCD_MEMORY_HEIGHT;
    panelConfig.offset_x = STATUS_LCD_OFFSET_X;
    panelConfig.offset_y = STATUS_LCD_OFFSET_Y;
    panelConfig.offset_rotation = 0;
    panelConfig.dummy_read_pixel = 8;
    panelConfig.dummy_read_bits = 1;
    panelConfig.readable = false;
    panelConfig.invert = false;
    panelConfig.rgb_order = false;
    panelConfig.dlen_16bit = false;
    panelConfig.bus_shared = true;
    _panel.config(panelConfig);
    setPanel(&_panel);
  }
};

class ScalarKalmanFilter {
 public:
  void reset(double initialState, double initialEstimateError, double processNoise, double measurementNoise) {
    q = processNoise;
    r = measurementNoise;
    p = initialEstimateError;
    xEstimate = initialState;
    xEstimatePrev = initialState;
    initialized = true;
  }

  double filter(double measurement, double fastThreshold, double fastGain) {
    if (!initialized) {
      reset(measurement, 10.0, 0.01, 10.0);
      return measurement;
    }

    const double predicted = xEstimatePrev;
    double predictedError = p + q;
    if (fabs(measurement - predicted) >= fastThreshold) {
      predictedError *= fastGain;
    }
    const double gain = predictedError / (predictedError + r);
    xEstimate = predicted + gain * (measurement - predicted);
    p = (1.0 - gain) * predictedError;
    xEstimatePrev = xEstimate;
    return xEstimate;
  }

  bool isInitialized() const {
    return initialized;
  }

  void clear() {
    initialized = false;
  }

 private:
  double q = 0.01;
  double r = 10.0;
  double p = 10.0;
  double xEstimate = 0.0;
  double xEstimatePrev = 0.0;
  bool initialized = false;
};

MainDisplay lcd;
StatusDisplay statusLcd;
HardwareSerial ExtSerial(1);
HardwareSerial AsrSerial(2);
ScalarKalmanFilter distanceFilter;
ScalarKalmanFilter azimuthFilter;

lv_color_t mainBuffer[LCD_WIDTH * 40];
lv_color_t statusBuffer[STATUS_LCD_WIDTH * 24];
lv_display_t *mainLvDisplay = nullptr;
lv_display_t *statusLvDisplay = nullptr;
lv_obj_t *radarScreen = nullptr;
lv_obj_t *statusScreen = nullptr;
lv_obj_t *radarAngleLines[19] = {};
lv_point_precise_t radarAnglePoints[19][2] = {};
lv_obj_t *radarDistanceLines[4] = {};
lv_point_precise_t radarDistancePoints[4][46] = {};
lv_obj_t *radarDistanceLabels[4] = {};
lv_obj_t *radarAngleLabels[7] = {};
lv_obj_t *radarTargetLine = nullptr;
lv_point_precise_t radarTargetLinePoints[2] = {};
lv_obj_t *radarTargetDot = nullptr;
lv_obj_t *radarNoPositionLabel = nullptr;
lv_obj_t *radarInfoLabel = nullptr;
lv_obj_t *radarZoneStatusLabel = nullptr;
lv_obj_t *statusDoorLabel = nullptr;
lv_obj_t *statusSwLabel = nullptr;
lv_obj_t *statusTagValueLabel = nullptr;
lv_obj_t *statusDistanceLabel = nullptr;
lv_obj_t *statusAzimuthLabel = nullptr;
lv_obj_t *statusPopupBox = nullptr;
lv_obj_t *statusPopupLabel = nullptr;

bool switchState[4] = {false, false, false, false};
bool lastSwitchState[4] = {false, false, false, false};
bool displayedSwitchState[4] = {false, false, false, false};
bool uiInitialized = false;
uint32_t anchorDistanceCm = 0;
uint32_t anchorTagId = 0;
int16_t anchorAzimuthDeg = 0;
int16_t anchorElevationDeg = 0;
bool anchorPositionValid = false;
uint32_t rawAnchorDistanceCm = 0;
int16_t rawAnchorAzimuthDeg = 0;
bool wasInUnlockDistance = false;
bool distanceStateInitialized = false;
uint32_t gpio4LedPulseUntilMs = 0;
uint32_t gpio5LedPulseUntilMs = 0;
ZoneState lastAnnouncedZone = ZONE_NONE;
bool doorZoneInitialized = false;
uint32_t statusPopupUntilMs = 0;
uint32_t displayedAnchorDistanceCm = 0;
int16_t displayedAnchorAzimuthDeg = 0;
bool displayedDoorClosed = false;
bool displayedAnchorPositionValid = false;
bool doorDebugInitialized = false;
bool doorDebugLastClosed = false;
bool doorDebugLastValid = false;
bool doorDebugLastMatched = false;
uint32_t doorDebugLastDistanceCm = 0;
uint32_t doorDebugLastPrintMs = 0;
uint32_t radarDisplayedAnchorDistanceCm = 0;
int16_t radarDisplayedAnchorAzimuthDeg = 0;
bool radarDisplayedAnchorPositionValid = false;
bool radarDisplayedEspNowMatched = false;
uint8_t anchorRxBuffer[80];
size_t anchorRxLength = 0;
uint16_t anchorSequence = 1;
uint32_t anchorFrameCount = 0;
uint32_t displayedAnchorFrameCount = 0;
uint32_t lastAnchorFrameMs = 0;
bool anchorUartOnline = false;
bool kalmanEnableSentForCurrentLink = false;
String lastAnchorText = "-";
String displayedAnchorText;
String usbCommandLine;
String asrLine;
String lastAsrText = "-";
String displayedAsrText;
uint8_t localAnchorBits = 0;
uint8_t remoteTagBits = 0xFF;
bool espNowMatched = false;
uint32_t lastEspNowSendMs = 0;
uint32_t lastEspNowRecvMs = 0;
bool espNowReady = false;
uint8_t displayedRemoteTagBits = 0xFF;
bool displayedEspNowMatched = false;
ZoneState lastMatchedZone = ZONE_NONE;
ZoneState lastUnmatchedZone = ZONE_NONE;

uint16_t readBe16(const uint8_t *data) {
  return (static_cast<uint16_t>(data[0]) << 8) | data[1];
}

uint32_t readBe32(const uint8_t *data) {
  return (static_cast<uint32_t>(data[0]) << 24) |
         (static_cast<uint32_t>(data[1]) << 16) |
         (static_cast<uint32_t>(data[2]) << 8) |
         data[3];
}

int16_t readBeI16(const uint8_t *data) {
  return static_cast<int16_t>(readBe16(data));
}

uint32_t roundToUint32(double value) {
  if (value <= 0.0) {
    return 0;
  }
  return static_cast<uint32_t>(value + 0.5);
}

int16_t roundToInt16(double value) {
  if (value >= 0.0) {
    return static_cast<int16_t>(value + 0.5);
  }
  return static_cast<int16_t>(value - 0.5);
}

uint32_t correctAnchorDistance(uint32_t rawDistanceCm) {
  if (rawDistanceCm <= ANCHOR_CYLINDER_RADIUS_CM) {
    return 0;
  }
  return rawDistanceCm - ANCHOR_CYLINDER_RADIUS_CM;
}

int16_t clampAnchorAzimuth(int16_t rawAzimuthDeg) {
  if (rawAzimuthDeg > ZONE_AZIMUTH_LIMIT_DEG) {
    return ZONE_AZIMUTH_LIMIT_DEG;
  }
  if (rawAzimuthDeg < -ZONE_AZIMUTH_LIMIT_DEG) {
    return -ZONE_AZIMUTH_LIMIT_DEG;
  }
  return rawAzimuthDeg;
}

uint32_t getDisplayDistanceCm() {
  if (anchorDistanceCm > DISPLAY_MAX_DISTANCE_CM) {
    return DISPLAY_MAX_DISTANCE_CM;
  }
  return anchorDistanceCm;
}

void writeBe16(uint8_t *data, uint16_t value) {
  data[0] = static_cast<uint8_t>(value >> 8);
  data[1] = static_cast<uint8_t>(value);
}

void writeBe32(uint8_t *data, uint32_t value) {
  data[0] = static_cast<uint8_t>(value >> 24);
  data[1] = static_cast<uint8_t>(value >> 16);
  data[2] = static_cast<uint8_t>(value >> 8);
  data[3] = static_cast<uint8_t>(value);
}

uint8_t xorBytes(const uint8_t *data, size_t length) {
  uint8_t value = 0;
  for (size_t i = 0; i < length; i++) {
    value ^= data[i];
  }
  return value;
}

void printHexFrame(const char *prefix, const uint8_t *data, size_t length) {
  Serial.print(prefix);
  for (size_t i = 0; i < length; i++) {
    if (i > 0) {
      Serial.print(' ');
    }
    if (data[i] < 0x10) {
      Serial.print('0');
    }
    Serial.print(data[i], HEX);
  }
  Serial.println();
}

void sendAsrFrame(const uint8_t *frame, size_t length, const char *name) {
  AsrSerial.write(frame, length);
  Serial.print("ASR TX ");
  Serial.println(name);
}

bool isInFrontSector() {
  return anchorPositionValid && anchorAzimuthDeg >= -ZONE_AZIMUTH_LIMIT_DEG && anchorAzimuthDeg <= ZONE_AZIMUTH_LIMIT_DEG;
}

bool isDisplayDataValid() {
  return anchorPositionValid && remoteTagBits <= 0x0F;
}

ZoneState getCurrentZone() {
  if (!isInFrontSector()) {
    return ZONE_NONE;
  }

  if (anchorDistanceCm <= UNLOCK_ZONE_CM) {
    return ZONE_UNLOCK;
  }

  if (anchorDistanceCm <= WELCOME_ZONE_CM) {
    return ZONE_WELCOME;
  }

  return ZONE_SENSE;
}

bool isDoorClosed() {
  return !(anchorPositionValid && espNowMatched && anchorDistanceCm <= UNLOCK_ZONE_CM);
}

void debugDoorSwitch(bool doorClosed) {
  const uint32_t now = millis();
  const uint32_t nearLowCm = (UNLOCK_ZONE_CM > 10) ? (UNLOCK_ZONE_CM - 10) : 0;
  const bool stateChanged = !doorDebugInitialized || doorClosed != doorDebugLastClosed;
  const bool validChanged = !doorDebugInitialized || anchorPositionValid != doorDebugLastValid;
  const bool matchedChanged = !doorDebugInitialized || espNowMatched != doorDebugLastMatched;
  const bool crossedThreshold = doorDebugInitialized && anchorPositionValid && doorDebugLastValid &&
                                ((doorDebugLastDistanceCm <= UNLOCK_ZONE_CM && anchorDistanceCm > UNLOCK_ZONE_CM) ||
                                 (doorDebugLastDistanceCm > UNLOCK_ZONE_CM && anchorDistanceCm <= UNLOCK_ZONE_CM));
  const bool nearThreshold = anchorPositionValid &&
                             anchorDistanceCm >= nearLowCm &&
                             anchorDistanceCm <= UNLOCK_ZONE_CM + 10;
  const bool periodicNearThreshold = nearThreshold && (now - doorDebugLastPrintMs >= 1000);

  if (stateChanged || validChanged || matchedChanged || crossedThreshold || periodicNearThreshold) {
    Serial.printf("DOOR DBG valid=%s match=%s filteredD=%lucm threshold=MATCH&&D<=%lucm state=%s prevD=%lucm stateChanged=%s crossed=%s\n",
                  anchorPositionValid ? "YES" : "NO",
                  espNowMatched ? "YES" : "NO",
                  static_cast<unsigned long>(anchorDistanceCm),
                  static_cast<unsigned long>(UNLOCK_ZONE_CM),
                  doorClosed ? "CLOSE" : "OPEN",
                  static_cast<unsigned long>(doorDebugLastDistanceCm),
                  stateChanged ? "YES" : "NO",
                  crossedThreshold ? "YES" : "NO");
    doorDebugLastPrintMs = now;
  }

  doorDebugInitialized = true;
  doorDebugLastClosed = doorClosed;
  doorDebugLastValid = anchorPositionValid;
  doorDebugLastMatched = espNowMatched;
  doorDebugLastDistanceCm = anchorDistanceCm;
}

void showStatusPopup(const char *text, uint32_t color) {
  if (statusPopupBox == nullptr || statusPopupLabel == nullptr) {
    return;
  }

  lv_label_set_text(statusPopupLabel, text);
  setObjTextColor(statusPopupLabel, color);
  lv_obj_clear_flag(statusPopupBox, LV_OBJ_FLAG_HIDDEN);
  statusPopupUntilMs = millis() + STATUS_POPUP_DURATION_MS;
}

void updateStatusPopup() {
  if (statusPopupBox == nullptr || statusPopupUntilMs == 0) {
    return;
  }

  if (static_cast<int32_t>(millis() - statusPopupUntilMs) >= 0) {
    lv_obj_add_flag(statusPopupBox, LV_OBJ_FLAG_HIDDEN);
    statusPopupUntilMs = 0;
  }
}

void setRadarZoneStatus(const char *text, uint32_t color) {
  if (radarZoneStatusLabel == nullptr) {
    return;
  }

  lv_label_set_text(radarZoneStatusLabel, text);
  setObjTextColor(radarZoneStatusLabel, color);
}

void setInitialRadarZoneStatus(ZoneState currentZone) {
  setRadarZoneStatus(TEXT_ZONE_STATUS_NONE, COLOR_OFF);
}

void updateDoorZoneAnnouncements() {
  if (!espNowMatched) {
    doorZoneInitialized = false;
    lastAnnouncedZone = ZONE_NONE;
    setRadarZoneStatus(TEXT_ZONE_STATUS_NONE, COLOR_OFF);
    return;
  }

  const ZoneState currentZone = getCurrentZone();

  if (!doorZoneInitialized) {
    lastAnnouncedZone = currentZone;
    doorZoneInitialized = true;
    setInitialRadarZoneStatus(currentZone);
    return;
  }

  if (currentZone == lastAnnouncedZone) {
    return;
  }

  if (currentZone == ZONE_UNLOCK && lastAnnouncedZone != ZONE_UNLOCK) {
    setRadarZoneStatus(TEXT_REACH_UNLOCK, COLOR_ON);
  } else if ((currentZone == ZONE_WELCOME || currentZone == ZONE_UNLOCK) &&
             lastAnnouncedZone != ZONE_WELCOME && lastAnnouncedZone != ZONE_UNLOCK) {
    setRadarZoneStatus(TEXT_REACH_WELCOME, COLOR_CYAN);
  } else if (lastAnnouncedZone == ZONE_UNLOCK && currentZone != ZONE_UNLOCK) {
    setRadarZoneStatus(TEXT_LEAVE_UNLOCK, COLOR_YELLOW);
  } else if ((lastAnnouncedZone == ZONE_WELCOME || lastAnnouncedZone == ZONE_UNLOCK) &&
             currentZone != ZONE_WELCOME && currentZone != ZONE_UNLOCK) {
    setRadarZoneStatus(TEXT_LEAVE_WELCOME, COLOR_ORANGE);
  }

  lastAnnouncedZone = currentZone;
}

void updateAuthZoneState() {
  const ZoneState currentZone = getCurrentZone();

  if (remoteTagBits == 0xFF) {
    lastMatchedZone = ZONE_NONE;
    lastUnmatchedZone = ZONE_NONE;
    return;
  }

  if (espNowMatched) {
    if (lastMatchedZone != currentZone) {
      if (lastMatchedZone == ZONE_UNLOCK && currentZone != ZONE_UNLOCK) {
        sendAsrFrame(ASR_LOCKED, sizeof(ASR_LOCKED), "locked");
      }
      if ((lastMatchedZone == ZONE_UNLOCK || lastMatchedZone == ZONE_WELCOME) &&
          currentZone != ZONE_UNLOCK && currentZone != ZONE_WELCOME) {
        sendAsrFrame(ASR_GOODBYE, sizeof(ASR_GOODBYE), "goodbye");
      }
      if (currentZone == ZONE_WELCOME && lastMatchedZone != ZONE_UNLOCK) {
        sendAsrFrame(ASR_WELCOME_HOME, sizeof(ASR_WELCOME_HOME), "welcome");
      }
      if (currentZone == ZONE_UNLOCK && lastMatchedZone != ZONE_UNLOCK) {
        sendAsrFrame(ASR_UNLOCKED, sizeof(ASR_UNLOCKED), "unlock");
      }
      lastMatchedZone = currentZone;
    }

    lastUnmatchedZone = ZONE_NONE;
    return;
  }

  lastMatchedZone = ZONE_NONE;
  lastUnmatchedZone = currentZone;
}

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

void formatSwitchBits(char *buffer, size_t bufferSize) {
  if (bufferSize < 5) {
    return;
  }

  for (size_t i = 0; i < 4; i++) {
    buffer[i] = switchState[i] ? '1' : '0';
  }
  buffer[4] = '\0';
}

void refreshLocalAnchorBitsFromSwitches() {
  localAnchorBits = switchBitsToId();
  espNowMatched = remoteTagBits != 0xFF && remoteTagBits == localAnchorBits;
}

void sendEspNowId() {
  if (!espNowReady) {
    return;
  }

  EspNowIdMessage message = {};
  message.magic = ESPNOW_MAGIC;
  message.role = ESPNOW_ROLE_ANCHOR;
  message.idBits = localAnchorBits;
  message.uptimeMs = millis();

  esp_now_send(ESPNOW_PEER_MAC, reinterpret_cast<const uint8_t *>(&message), sizeof(message));
  lastEspNowSendMs = millis();
}

void updateEspNowLinkState() {
  if (remoteTagBits == 0xFF) {
    return;
  }

  if (millis() - lastEspNowRecvMs > ESPNOW_LINK_TIMEOUT_MS) {
    remoteTagBits = 0xFF;
    espNowMatched = false;
  }
}

void notifySwitchIdChanged() {
  char bits[5];
  formatSwitchBits(bits, sizeof(bits));
  refreshLocalAnchorBitsFromSwitches();
  sendEspNowId();
  Serial.println("ESP-NOW ID:" + String(bits));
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
  if (message.magic != ESPNOW_MAGIC || message.role != ESPNOW_ROLE_TAG || message.idBits > 0x0F) {
    return;
  }

  remoteTagBits = message.idBits;
  espNowMatched = remoteTagBits == localAnchorBits;
  lastEspNowRecvMs = millis();

  char tagBits[5];
  for (uint8_t i = 0; i < 4; i++) {
    tagBits[i] = (remoteTagBits & (1 << (3 - i))) ? '1' : '0';
  }
  tagBits[4] = '\0';
  Serial.printf("ESP-NOW tag=%s match=%s\n", tagBits, espNowMatched ? "YES" : "NO");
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
  Serial.print("Anchor ESP MAC: ");
  Serial.println(WiFi.macAddress());

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    lastAnchorText = "ESP-NOW init fail";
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
    lastAnchorText = "Set peer MAC";
    return;
  }

  esp_now_register_recv_cb(onEspNowRecv);
  espNowReady = true;
}

void initPins() {
  pinMode(LCD_CS_PIN, OUTPUT);
  digitalWrite(LCD_CS_PIN, HIGH);
  pinMode(RADAR_LCD_CS_PIN, OUTPUT);
  digitalWrite(RADAR_LCD_CS_PIN, HIGH);

  for (size_t i = 2; i < 4; i++) {
    pinMode(LED_PINS[i], OUTPUT);
    digitalWrite(LED_PINS[i], LOW);
  }
  pinMode(LED_PINS[0], INPUT);  // GPIO4 off: high impedance to avoid leakage current.
  pinMode(LED_PINS[1], INPUT);  // GPIO5 off: high impedance to avoid leakage current.

  for (int pin : SWITCH_PINS) {
    pinMode(pin, INPUT_PULLUP);
  }

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, HIGH);  // Active-low buzzer: HIGH is idle.

  pinMode(LCD_BACKLIGHT_PIN, OUTPUT);
  digitalWrite(LCD_BACKLIGHT_PIN, HIGH);

  pinMode(RADAR_LCD_BACKLIGHT_PIN, OUTPUT);
  digitalWrite(RADAR_LCD_BACKLIGHT_PIN, HIGH);
}

void beep(uint16_t durationMs = 60) {
  digitalWrite(BUZZER_PIN, LOW);
  delay(durationMs);
  digitalWrite(BUZZER_PIN, HIGH);
}

void readSwitches() {
  for (size_t i = 0; i < 4; i++) {
    switchState[i] = digitalRead(SWITCH_PINS[i]) == LOW;
  }
}

void setActiveLowLedHighZ(size_t ledIndex, bool on) {
  if (on) {
    pinMode(LED_PINS[ledIndex], OUTPUT);
    digitalWrite(LED_PINS[ledIndex], LOW);
  } else {
    pinMode(LED_PINS[ledIndex], INPUT);
  }
}

void applyDistanceOutputs() {
  const bool hasAuthenticatedDistance = anchorPositionValid && espNowMatched;
  const bool inUnlockDistance = hasAuthenticatedDistance && anchorDistanceCm <= UNLOCK_ZONE_CM;
  const bool inBuzzerDistance = hasAuthenticatedDistance && anchorDistanceCm <= BUZZER_ACTIVE_DISTANCE_CM;
  const uint32_t nowMs = millis();

  if (!hasAuthenticatedDistance) {
    distanceStateInitialized = false;
    wasInUnlockDistance = false;
    gpio4LedPulseUntilMs = 0;
    gpio5LedPulseUntilMs = 0;
  } else if (!distanceStateInitialized) {
    wasInUnlockDistance = inUnlockDistance;
    distanceStateInitialized = true;
  } else if (inUnlockDistance != wasInUnlockDistance) {
    if (inUnlockDistance) {
      gpio5LedPulseUntilMs = nowMs + DISTANCE_LED_PULSE_MS;
      gpio4LedPulseUntilMs = 0;
    } else {
      gpio4LedPulseUntilMs = nowMs + DISTANCE_LED_PULSE_MS;
      gpio5LedPulseUntilMs = 0;
    }
    wasInUnlockDistance = inUnlockDistance;
  }

  setActiveLowLedHighZ(0, nowMs < gpio4LedPulseUntilMs);
  setActiveLowLedHighZ(1, nowMs < gpio5LedPulseUntilMs);
  digitalWrite(BUZZER_PIN, inBuzzerDistance ? LOW : HIGH);  // Active-low buzzer.
}

void applyOutputs() {
  bool anySwitchChanged = false;

  for (size_t i = 0; i < 4; i++) {
    if (i >= 2) {
      digitalWrite(LED_PINS[i], switchState[i] ? HIGH : LOW);
    }

    if (switchState[i] != lastSwitchState[i]) {
      Serial.printf("SW%u=%s\n", static_cast<unsigned>(i + 1), switchState[i] ? "ON" : "OFF");
      lastSwitchState[i] = switchState[i];
      anySwitchChanged = true;
    }
  }

  if (anySwitchChanged) {
    notifySwitchIdChanged();
  }

  applyDistanceOutputs();
}

lv_color_t lvRgb(uint32_t color) {
  return lv_color_hex(color);
}

void mainFlushCb(lv_display_t *displayDriver, const lv_area_t *area, uint8_t *colorMap) {
  const int32_t width = area->x2 - area->x1 + 1;
  const int32_t height = area->y2 - area->y1 + 1;
  lcd.startWrite();
  lcd.pushImage(area->x1, area->y1, width, height, reinterpret_cast<uint16_t *>(colorMap));
  lcd.endWrite();
  lv_display_flush_ready(displayDriver);
}

void statusFlushCb(lv_display_t *displayDriver, const lv_area_t *area, uint8_t *colorMap) {
  const int32_t width = area->x2 - area->x1 + 1;
  const int32_t height = area->y2 - area->y1 + 1;
  if (STATUS_LCD_SOFTWARE_INVERT) {
    uint16_t *pixels = reinterpret_cast<uint16_t *>(colorMap);
    const int32_t pixelCount = width * height;
    for (int32_t i = 0; i < pixelCount; i++) {
      pixels[i] = ~pixels[i];
    }
  }
  statusLcd.startWrite();
  statusLcd.pushImage(area->x1, area->y1, width, height, reinterpret_cast<uint16_t *>(colorMap));
  statusLcd.endWrite();
  lv_display_flush_ready(displayDriver);
}

void initLvglDisplay(lv_color_t *buffer, uint32_t bufferPixels, int width, int height,
                     lv_display_flush_cb_t flushCb, lv_display_t **display) {
  *display = lv_display_create(width, height);
  lv_display_set_color_format(*display, LV_COLOR_FORMAT_RGB565);
  lv_display_set_flush_cb(*display, flushCb);
  lv_display_set_buffers(*display, buffer, nullptr, bufferPixels * sizeof(lv_color_t), LV_DISPLAY_RENDER_MODE_PARTIAL);
}

void setObjTextColor(lv_obj_t *object, uint32_t color) {
  lv_obj_set_style_text_color(object, lvRgb(color), LV_PART_MAIN);
}

void styleScreen(lv_obj_t *screen) {
  lv_obj_clear_flag(screen, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_set_style_bg_color(screen, lvRgb(COLOR_BG), LV_PART_MAIN);
  lv_obj_set_style_bg_opa(screen, LV_OPA_COVER, LV_PART_MAIN);
}

lv_obj_t *createLabel(lv_obj_t *parent, const lv_font_t *font, uint32_t color, lv_align_t align, int x, int y) {
  lv_obj_t *label = lv_label_create(parent);
  lv_obj_set_style_text_font(label, font, LV_PART_MAIN);
  lv_obj_set_style_text_color(label, lvRgb(color), LV_PART_MAIN);
  lv_obj_set_style_bg_opa(label, LV_OPA_TRANSP, LV_PART_MAIN);
  lv_obj_align(label, align, x, y);
  return label;
}

int radarX(float angleDeg, float radius) {
  return (LCD_WIDTH / 2) - static_cast<int>(sin(angleDeg * PI / 180.0f) * radius);
}

int radarY(float angleDeg, float radius) {
  return 228 - static_cast<int>(cos(angleDeg * PI / 180.0f) * radius);
}

void drawStaticUi() {
  lv_display_set_default(statusLvDisplay);

  statusScreen = lv_obj_create(nullptr);
  styleScreen(statusScreen);

  statusDoorLabel = createLabel(statusScreen, &lv_font_montserrat_20, COLOR_ON, LV_ALIGN_TOP_LEFT, 6, 4);
  statusTagValueLabel = createLabel(statusScreen, &lv_font_montserrat_18, COLOR_OFF, LV_ALIGN_TOP_LEFT, 6, 31);
  statusDistanceLabel = createLabel(statusScreen, &lv_font_montserrat_18, COLOR_ON, LV_ALIGN_TOP_LEFT, 6, 56);
  statusAzimuthLabel = createLabel(statusScreen, &lv_font_montserrat_18, COLOR_YELLOW, LV_ALIGN_TOP_LEFT, 6, 81);
  statusSwLabel = createLabel(statusScreen, &lv_font_montserrat_18, COLOR_WHITE, LV_ALIGN_TOP_LEFT, 6, 107);

  statusPopupBox = lv_obj_create(statusScreen);
  lv_obj_remove_style_all(statusPopupBox);
  lv_obj_set_size(statusPopupBox, 216, 72);
  lv_obj_align(statusPopupBox, LV_ALIGN_CENTER, 0, 0);
  lv_obj_set_style_bg_color(statusPopupBox, lvRgb(0x111827), LV_PART_MAIN);
  lv_obj_set_style_bg_opa(statusPopupBox, LV_OPA_COVER, LV_PART_MAIN);
  lv_obj_set_style_border_width(statusPopupBox, 2, LV_PART_MAIN);
  lv_obj_set_style_border_color(statusPopupBox, lvRgb(COLOR_CYAN), LV_PART_MAIN);
  lv_obj_set_style_radius(statusPopupBox, 8, LV_PART_MAIN);
  lv_obj_add_flag(statusPopupBox, LV_OBJ_FLAG_HIDDEN);

  statusPopupLabel = createLabel(statusPopupBox, &lv_font_montserrat_18, COLOR_CYAN, LV_ALIGN_CENTER, 0, 0);

  lv_display_set_default(statusLvDisplay);
  lv_screen_load(statusScreen);
}

void drawRadarStaticUi() {
  lv_display_set_default(mainLvDisplay);

  radarScreen = lv_obj_create(nullptr);
  styleScreen(radarScreen);

  lv_obj_t *title = createLabel(radarScreen, &lv_font_montserrat_14, COLOR_WHITE, LV_ALIGN_TOP_MID, 0, 8);
  lv_label_set_text(title, "RADAR  -45deg ~ +45deg");

  constexpr int maxRadius = 205;
  constexpr int centerX = LCD_WIDTH / 2;
  constexpr int centerY = 228;

  for (size_t i = 0; i < 4; i++) {
    const uint32_t distance = (i + 1) * 100;
    const float radius = (static_cast<float>(distance) * maxRadius) / RADAR_MAX_DISTANCE_CM;
    for (size_t point = 0; point < 46; point++) {
      const float angle = -45.0f + static_cast<float>(point * 2);
      radarDistancePoints[i][point].x = radarX(angle, radius);
      radarDistancePoints[i][point].y = radarY(angle, radius);
    }
    radarDistanceLines[i] = lv_line_create(radarScreen);
    lv_line_set_points(radarDistanceLines[i], radarDistancePoints[i], 46);
    lv_obj_set_style_line_color(radarDistanceLines[i], lvRgb(COLOR_GRID), LV_PART_MAIN);
    lv_obj_set_style_line_width(radarDistanceLines[i], 1, LV_PART_MAIN);

    radarDistanceLabels[i] = createLabel(radarScreen, &lv_font_montserrat_12, COLOR_OFF, LV_ALIGN_TOP_LEFT, 0, 0);
    lv_label_set_text_fmt(radarDistanceLabels[i], "%lu", static_cast<unsigned long>(distance));
    lv_obj_set_pos(radarDistanceLabels[i], radarX(42.0f, radius) - 8, radarY(42.0f, radius) - 8);
  }

  for (int angle = -45; angle <= 45; angle += 5) {
    const size_t index = static_cast<size_t>((angle + 45) / 5);
    radarAnglePoints[index][0] = {centerX, centerY};
    radarAnglePoints[index][1] = {radarX(static_cast<float>(angle), maxRadius), radarY(static_cast<float>(angle), maxRadius)};
    radarAngleLines[index] = lv_line_create(radarScreen);
    lv_line_set_points(radarAngleLines[index], radarAnglePoints[index], 2);
    lv_obj_set_style_line_color(radarAngleLines[index], lvRgb((angle % 15 == 0) ? COLOR_OFF : COLOR_GRID), LV_PART_MAIN);
    lv_obj_set_style_line_width(radarAngleLines[index], (angle % 15 == 0) ? 2 : 1, LV_PART_MAIN);

    if (angle % 15 == 0) {
      const size_t labelIndex = static_cast<size_t>((angle + 45) / 15);
      radarAngleLabels[labelIndex] = createLabel(radarScreen, &lv_font_montserrat_12, COLOR_WHITE, LV_ALIGN_TOP_LEFT, 0, 0);
      lv_label_set_text_fmt(radarAngleLabels[labelIndex], "%d", angle);
      lv_obj_set_pos(radarAngleLabels[labelIndex], radarX(static_cast<float>(angle), maxRadius - 18) - 10,
                     radarY(static_cast<float>(angle), maxRadius - 18) - 8);
    }
  }

  lv_obj_t *origin = lv_obj_create(radarScreen);
  lv_obj_remove_style_all(origin);
  lv_obj_set_size(origin, 13, 13);
  lv_obj_set_style_bg_color(origin, lvRgb(COLOR_CYAN), LV_PART_MAIN);
  lv_obj_set_style_bg_opa(origin, LV_OPA_COVER, LV_PART_MAIN);
  lv_obj_set_style_radius(origin, LV_RADIUS_CIRCLE, LV_PART_MAIN);
  lv_obj_set_pos(origin, centerX - 6, centerY - 6);

  radarTargetLine = lv_line_create(radarScreen);
  lv_obj_set_style_line_color(radarTargetLine, lvRgb(COLOR_YELLOW), LV_PART_MAIN);
  lv_obj_set_style_line_width(radarTargetLine, 2, LV_PART_MAIN);
  lv_obj_add_flag(radarTargetLine, LV_OBJ_FLAG_HIDDEN);

  radarTargetDot = lv_obj_create(radarScreen);
  lv_obj_remove_style_all(radarTargetDot);
  lv_obj_set_size(radarTargetDot, 16, 16);
  lv_obj_set_style_radius(radarTargetDot, LV_RADIUS_CIRCLE, LV_PART_MAIN);
  lv_obj_set_style_bg_opa(radarTargetDot, LV_OPA_COVER, LV_PART_MAIN);
  lv_obj_set_style_border_width(radarTargetDot, 2, LV_PART_MAIN);
  lv_obj_set_style_border_color(radarTargetDot, lvRgb(COLOR_WHITE), LV_PART_MAIN);
  lv_obj_add_flag(radarTargetDot, LV_OBJ_FLAG_HIDDEN);

  radarNoPositionLabel = createLabel(radarScreen, &lv_font_montserrat_20, COLOR_OFF, LV_ALIGN_CENTER, 0, -8);
  lv_label_set_text(radarNoPositionLabel, "NO POSITION");
  radarInfoLabel = createLabel(radarScreen, &lv_font_montserrat_18, COLOR_WHITE, LV_ALIGN_BOTTOM_LEFT, 10, -8);
  lv_label_set_text(radarInfoLabel, "");
  radarZoneStatusLabel = createLabel(radarScreen, &lv_font_montserrat_18, COLOR_OFF, LV_ALIGN_BOTTOM_RIGHT, -10, -8);
  lv_label_set_text(radarZoneStatusLabel, TEXT_ZONE_STATUS_NONE);

  lv_display_set_default(mainLvDisplay);
  lv_screen_load(radarScreen);
}

void drawRadarPosition() {
  const bool displayDataValid = isDisplayDataValid();
  if (displayDataValid == radarDisplayedAnchorPositionValid &&
      anchorDistanceCm == radarDisplayedAnchorDistanceCm &&
      anchorAzimuthDeg == radarDisplayedAnchorAzimuthDeg &&
      espNowMatched == radarDisplayedEspNowMatched) {
    return;
  }

  if (!displayDataValid) {
    lv_obj_clear_flag(radarNoPositionLabel, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(radarTargetLine, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(radarTargetDot, LV_OBJ_FLAG_HIDDEN);
    lv_label_set_text(radarInfoLabel, "");
  } else {
    int clampedAngle = anchorAzimuthDeg;
    if (clampedAngle < -45) {
      clampedAngle = -45;
    } else if (clampedAngle > 45) {
      clampedAngle = 45;
    }
    uint32_t clampedDistance = getDisplayDistanceCm();
    if (clampedDistance > RADAR_MAX_DISTANCE_CM) {
      clampedDistance = RADAR_MAX_DISTANCE_CM;
    }

    const float range = static_cast<float>(clampedDistance) / static_cast<float>(RADAR_MAX_DISTANCE_CM);
    const float radius = range * 205.0f;
    const int centerX = LCD_WIDTH / 2;
    const int centerY = 228;
    const int targetX = radarX(static_cast<float>(clampedAngle), radius);
    const int targetY = radarY(static_cast<float>(clampedAngle), radius);

    radarTargetLinePoints[0] = {centerX, centerY};
    radarTargetLinePoints[1] = {targetX, targetY};
    lv_line_set_points(radarTargetLine, radarTargetLinePoints, 2);
    lv_obj_clear_flag(radarTargetLine, LV_OBJ_FLAG_HIDDEN);

    lv_obj_set_style_bg_color(radarTargetDot, lvRgb(espNowMatched ? COLOR_ON : COLOR_RED), LV_PART_MAIN);
    lv_obj_set_pos(radarTargetDot, targetX - 8, targetY - 8);
    lv_obj_clear_flag(radarTargetDot, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(radarNoPositionLabel, LV_OBJ_FLAG_HIDDEN);
    lv_label_set_text_fmt(radarInfoLabel, "%lucm  %ddeg", static_cast<unsigned long>(getDisplayDistanceCm()), anchorAzimuthDeg);
  }

  radarDisplayedAnchorPositionValid = displayDataValid;
  radarDisplayedAnchorDistanceCm = anchorDistanceCm;
  radarDisplayedAnchorAzimuthDeg = anchorAzimuthDeg;
  radarDisplayedEspNowMatched = espNowMatched;
}

void drawStatusUi() {
  bool switchChanged = !uiInitialized;
  for (size_t i = 0; i < 4; i++) {
    if (switchState[i] != displayedSwitchState[i]) {
      switchChanged = true;
      break;
    }
  }

  const bool positionValid = anchorPositionValid;
  const bool idReceived = remoteTagBits <= 0x0F;
  const bool doorClosed = isDoorClosed();
  debugDoorSwitch(doorClosed);
  const bool positionChanged = !uiInitialized ||
                               positionValid != displayedAnchorPositionValid ||
                               remoteTagBits != displayedRemoteTagBits ||
                               espNowMatched != displayedEspNowMatched ||
                               doorClosed != displayedDoorClosed ||
                               anchorDistanceCm != displayedAnchorDistanceCm ||
                               anchorAzimuthDeg != displayedAnchorAzimuthDeg;
  const bool redrawInfo = switchChanged || positionChanged;
  if (redrawInfo) {
    char switchText[8];
    strcpy(switchText, "SW:");
    for (size_t i = 0; i < 4; i++) {
      switchText[3 + i] = switchState[i] ? '1' : '0';
      displayedSwitchState[i] = switchState[i];
    }
    switchText[7] = '\0';
    lv_label_set_text(statusSwLabel, switchText);

    lv_label_set_text(statusDoorLabel, doorClosed ? "CLOSE" : "OPEN");
    setObjTextColor(statusDoorLabel, doorClosed ? COLOR_RED : COLOR_ON);

    if (idReceived) {
      char tagBits[5];
      for (uint8_t i = 0; i < 4; i++) {
        tagBits[i] = (remoteTagBits & (1 << (3 - i))) ? '1' : '0';
      }
      tagBits[4] = '\0';
      lv_label_set_text_fmt(statusTagValueLabel, "ID:%s %s", tagBits, espNowMatched ? "MATCH" : "MISMATCH");
      setObjTextColor(statusTagValueLabel, espNowMatched ? COLOR_ON : COLOR_RED);
    } else {
      lv_label_set_text(statusTagValueLabel, TEXT_ID_DISCONNECTED);
      setObjTextColor(statusTagValueLabel, COLOR_OFF);
    }

    if (positionValid) {
      lv_label_set_text_fmt(statusDistanceLabel, "D:%lucm", static_cast<unsigned long>(getDisplayDistanceCm()));
      lv_label_set_text_fmt(statusAzimuthLabel, "AZ:%d", anchorAzimuthDeg);
      setObjTextColor(statusDistanceLabel, COLOR_ON);
      setObjTextColor(statusAzimuthLabel, COLOR_YELLOW);
    } else {
      lv_label_set_text(statusDistanceLabel, "D:---cm");
      lv_label_set_text(statusAzimuthLabel, "AZ:---");
      setObjTextColor(statusDistanceLabel, COLOR_OFF);
      setObjTextColor(statusAzimuthLabel, COLOR_OFF);
    }

    displayedAnchorPositionValid = positionValid;
    displayedRemoteTagBits = remoteTagBits;
    displayedEspNowMatched = espNowMatched;
    displayedDoorClosed = doorClosed;
    displayedAnchorDistanceCm = anchorDistanceCm;
    displayedAnchorAzimuthDeg = anchorAzimuthDeg;
  }

  updateStatusPopup();
  uiInitialized = true;
}

void sendAnchorFrame(uint16_t command, uint32_t anchorId, const uint8_t *extra, size_t extraLength) {
  uint8_t frame[32] = {0xFF, 0xFF, 0xFF, 0xFF};
  const uint16_t length = 16 + extraLength;

  writeBe16(&frame[4], length);
  writeBe16(&frame[6], anchorSequence++);
  writeBe16(&frame[8], command);
  frame[10] = 0x01;
  frame[11] = 0x02;
  writeBe32(&frame[12], anchorId);

  for (size_t i = 0; i < extraLength; i++) {
    frame[16 + i] = extra[i];
  }

  ExtSerial.write(frame, length);
  printHexFrame("ANCHOR TX: ", frame, length);
}

void requestAnchorId() {
  sendAnchorFrame(0x2080, 0xFFFFFFFF, nullptr, 0);
}

void requestConfigMode() {
  sendAnchorFrame(0x2088, 0xFFFFFFFF, nullptr, 0);
}

void setConfigMode(bool enabled) {
  uint8_t extra[] = {static_cast<uint8_t>(enabled ? 1 : 0)};
  sendAnchorFrame(0x208A, 0xFFFFFFFF, extra, sizeof(extra));
}

void requestKalmanFlag(uint32_t anchorId) {
  sendAnchorFrame(0x2084, anchorId, nullptr, 0);
}

void setKalmanFlag(uint32_t anchorId, bool enabled) {
  uint8_t extra[] = {static_cast<uint8_t>(enabled ? 1 : 0)};
  sendAnchorFrame(0x2086, anchorId, extra, sizeof(extra));
}

void enableDefaultKalmanForLink(uint32_t anchorId) {
  if (kalmanEnableSentForCurrentLink || anchorId == 0xFFFFFFFF) {
    return;
  }

  setKalmanFlag(anchorId, true);
  kalmanEnableSentForCurrentLink = true;
  Serial.printf("Default Kalman enable sent to anchor %08lX\n", static_cast<unsigned long>(anchorId));
}

void updateAnchorUartOnlineState() {
  if (!anchorUartOnline) {
    anchorUartOnline = true;
    kalmanEnableSentForCurrentLink = false;
    Serial.println("ANCHOR UART online");
  }
  lastAnchorFrameMs = millis();
}

void resetPositionFilters() {
  distanceFilter.clear();
  azimuthFilter.clear();
}

void applyPositionFilter(uint32_t rawDistanceCm, int16_t rawAzimuthDeg) {
  if (!distanceFilter.isInitialized()) {
    distanceFilter.reset(rawDistanceCm, DISTANCE_FILTER_INITIAL_ERROR,
                         DISTANCE_FILTER_PROCESS_NOISE, DISTANCE_FILTER_MEASUREMENT_NOISE);
  }
  if (!azimuthFilter.isInitialized()) {
    azimuthFilter.reset(rawAzimuthDeg, AZIMUTH_FILTER_INITIAL_ERROR,
                        AZIMUTH_FILTER_PROCESS_NOISE, AZIMUTH_FILTER_MEASUREMENT_NOISE);
  }

  anchorDistanceCm = roundToUint32(distanceFilter.filter(rawDistanceCm,
                                                         DISTANCE_FILTER_FAST_THRESHOLD,
                                                         DISTANCE_FILTER_FAST_GAIN));
  anchorAzimuthDeg = roundToInt16(azimuthFilter.filter(rawAzimuthDeg,
                                                       AZIMUTH_FILTER_FAST_THRESHOLD,
                                                       AZIMUTH_FILTER_FAST_GAIN));
  anchorAzimuthDeg = clampAnchorAzimuth(anchorAzimuthDeg);
}

void updateAnchorUartTimeout() {
  if (anchorUartOnline && millis() - lastAnchorFrameMs > ANCHOR_UART_LINK_TIMEOUT_MS) {
    anchorUartOnline = false;
    anchorPositionValid = false;
    kalmanEnableSentForCurrentLink = false;
    resetPositionFilters();
    Serial.println("ANCHOR UART offline");
  }
}

void requestAnchorType(uint32_t anchorId) {
  sendAnchorFrame(0x208C, anchorId, nullptr, 0);
}

void requestAnchorVersion(uint32_t anchorId) {
  sendAnchorFrame(0x208E, anchorId, nullptr, 0);
}

void handleAnchorFrame(const uint8_t *frame, uint16_t length) {
  const uint16_t seq = readBe16(&frame[6]);
  const uint16_t command = readBe16(&frame[8]);
  const uint16_t version = readBe16(&frame[10]);
  const uint32_t anchorId = readBe32(&frame[12]);

  anchorFrameCount++;
  updateAnchorUartOnlineState();

  printHexFrame("ANCHOR RX: ", frame, length);

  switch (command) {
    case 0x2001: {
      if (length != 37) {
        Serial.printf("ANCHOR 2001 invalid length: %u\n", length);
        return;
      }
      const uint8_t checksum = xorBytes(frame, 36);
      if (checksum != frame[36]) {
        Serial.printf("ANCHOR 2001 bad XOR: calc=%02X recv=%02X\n", checksum, frame[36]);
        return;
      }

      const uint32_t tagId = readBe32(&frame[16]);
      const uint32_t distanceCm = readBe32(&frame[20]);
      const int16_t azimuth = readBeI16(&frame[24]);
      const int16_t elevation = readBeI16(&frame[26]);
      const uint16_t tagStatus = readBe16(&frame[28]);
      const uint16_t batchSn = readBe16(&frame[30]);
      const uint32_t correctedDistanceCm = correctAnchorDistance(distanceCm);
      const int16_t correctedAzimuth = clampAnchorAzimuth(azimuth);

      rawAnchorDistanceCm = distanceCm;
      rawAnchorAzimuthDeg = azimuth;
      applyPositionFilter(correctedDistanceCm, correctedAzimuth);
      anchorTagId = tagId;
      anchorElevationDeg = elevation;
      anchorPositionValid = true;
      enableDefaultKalmanForLink(anchorId);

      char text[80];
      snprintf(text, sizeof(text), "A:%08lX T:%08lX D:%lucm Az:%d El:%d",
               static_cast<unsigned long>(anchorId),
               static_cast<unsigned long>(tagId),
               static_cast<unsigned long>(getDisplayDistanceCm()),
               anchorAzimuthDeg,
               elevation);
      lastAnchorText = text;
      Serial.printf("ANCHOR POS seq=%u ver=%04X status=%04X batch=%u rawD=%lucm rawAz=%d correctedD=%lucm correctedAz=%d %s\n",
                    seq, version, tagStatus, batchSn,
                    static_cast<unsigned long>(distanceCm), azimuth,
                    static_cast<unsigned long>(correctedDistanceCm), correctedAzimuth, text);
      break;
    }

    case 0x2002:
      anchorPositionValid = false;
      resetPositionFilters();
      enableDefaultKalmanForLink(anchorId);
      lastAnchorText = "Heartbeat ID:" + String(anchorId, HEX);
      Serial.printf("ANCHOR HEARTBEAT seq=%u ver=%04X id=%08lX\n",
                    seq, version, static_cast<unsigned long>(anchorId));
      break;

    case 0x2081:
      lastAnchorText = "ID:" + String(anchorId, HEX);
      Serial.printf("ANCHOR ID seq=%u id=%08lX\n", seq, static_cast<unsigned long>(anchorId));
      enableDefaultKalmanForLink(anchorId);
      break;

    case 0x2083:
      lastAnchorText = "New ID:" + String(anchorId, HEX);
      Serial.printf("ANCHOR SET ID OK seq=%u new=%08lX\n", seq, static_cast<unsigned long>(anchorId));
      break;

    case 0x2085:
    case 0x2087:
      if (length >= 17) {
        lastAnchorText = "Kalman:" + String(frame[16] ? "ON" : "OFF");
        Serial.printf("ANCHOR KALMAN seq=%u id=%08lX flag=%u\n", seq, static_cast<unsigned long>(anchorId), frame[16]);
      }
      break;

    case 0x2089:
    case 0x208B:
      if (length >= 17) {
        lastAnchorText = "Config:" + String(frame[16] ? "ON" : "OFF");
        Serial.printf("ANCHOR CONFIG seq=%u id=%08lX mode=%u\n", seq, static_cast<unsigned long>(anchorId), frame[16]);
      }
      break;

    case 0x208D:
      if (length >= 17) {
        lastAnchorText = "Type:" + String(frame[16]);
        Serial.printf("ANCHOR TYPE seq=%u id=%08lX type=%u\n", seq, static_cast<unsigned long>(anchorId), frame[16]);
      }
      break;

    case 0x208F:
      if (length >= 18) {
        const uint16_t fw = readBe16(&frame[16]);
        lastAnchorText = "Version:" + String(fw, HEX);
        Serial.printf("ANCHOR VERSION seq=%u id=%08lX version=%04X\n", seq, static_cast<unsigned long>(anchorId), fw);
      }
      break;

    default:
      Serial.printf("ANCHOR UNKNOWN command=%04X length=%u\n", command, length);
      break;
  }
}

void processAnchorRxBuffer() {
  while (anchorRxLength >= 6) {
    if (anchorRxBuffer[0] != 0xFF || anchorRxBuffer[1] != 0xFF ||
        anchorRxBuffer[2] != 0xFF || anchorRxBuffer[3] != 0xFF) {
      memmove(anchorRxBuffer, anchorRxBuffer + 1, anchorRxLength - 1);
      anchorRxLength--;
      continue;
    }

    const uint16_t packetLength = readBe16(&anchorRxBuffer[4]);
    if (packetLength < 16 || packetLength > sizeof(anchorRxBuffer)) {
      memmove(anchorRxBuffer, anchorRxBuffer + 1, anchorRxLength - 1);
      anchorRxLength--;
      continue;
    }

    if (anchorRxLength < packetLength) {
      return;
    }

    handleAnchorFrame(anchorRxBuffer, packetLength);

    const size_t remaining = anchorRxLength - packetLength;
    memmove(anchorRxBuffer, anchorRxBuffer + packetLength, remaining);
    anchorRxLength = remaining;
  }
}

void readAnchorUart() {
  while (ExtSerial.available()) {
    const uint8_t byteValue = static_cast<uint8_t>(ExtSerial.read());
    if (anchorRxLength < sizeof(anchorRxBuffer)) {
      anchorRxBuffer[anchorRxLength++] = byteValue;
    } else {
      anchorRxLength = 0;
    }
  }

  processAnchorRxBuffer();
}

void printUsbHelp() {
  Serial.println("USB commands:");
  Serial.println("  aid");
  Serial.println("  cfg?");
  Serial.println("  cfg 0|1");
  Serial.println("  kal? <anchor_hex>");
  Serial.println("  kal <anchor_hex> 0|1");
  Serial.println("  type? <anchor_hex>");
  Serial.println("  ver? <anchor_hex>");
}

uint32_t parseHexValue(const String &text) {
  return strtoul(text.c_str(), nullptr, 16);
}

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
  const String arg1 = tokenAt(line, 1);
  const String arg2 = tokenAt(line, 2);

  if (command == "help") {
    printUsbHelp();
  } else if (command == "aid") {
    requestAnchorId();
  } else if (command == "cfg?") {
    requestConfigMode();
  } else if (command == "cfg" && arg1.length() > 0) {
    setConfigMode(arg1 != "0");
  } else if (command == "kal?" && arg1.length() > 0) {
    requestKalmanFlag(parseHexValue(arg1));
  } else if (command == "kal" && arg1.length() > 0 && arg2.length() > 0) {
    setKalmanFlag(parseHexValue(arg1), arg2 != "0");
  } else if (command == "type?" && arg1.length() > 0) {
    requestAnchorType(parseHexValue(arg1));
  } else if (command == "ver?" && arg1.length() > 0) {
    requestAnchorVersion(parseHexValue(arg1));
  } else {
    Serial.println("Unknown command. Type: help");
  }
}

void readUsbCommands() {
  while (Serial.available()) {
    const char ch = static_cast<char>(Serial.read());
    if (ch == '\r') {
      continue;
    }
    if (ch == '\n') {
      handleUsbCommand(usbCommandLine);
      usbCommandLine = "";
      continue;
    }
    if (usbCommandLine.length() < 80) {
      usbCommandLine += ch;
    }
  }
}

void readAsrUart() {
  while (AsrSerial.available()) {
    const char ch = static_cast<char>(AsrSerial.read());

    if (ch == '\r') {
      continue;
    }

    if (ch == '\n') {
      asrLine.trim();
      if (asrLine.length() > 0) {
        lastAsrText = asrLine;
        Serial.print("ASR: ");
        Serial.println(asrLine);
      }
      asrLine = "";
      continue;
    }

    if (asrLine.length() < 96) {
      asrLine += ch;
    }
  }
}

void setup() {
  Serial.begin(115200);
  ExtSerial.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
  AsrSerial.begin(ASR_UART_BAUD, SERIAL_8N1, ASR_UART_RX_PIN, ASR_UART_TX_PIN);

  initPins();
  initEspNow();

  lcd.init();
  lcd.invertDisplay(false);
  lcd.setRotation(3);
  lcd.setSwapBytes(true);
  lcd.setBrightness(255);
  statusLcd.init();
  statusLcd.invertDisplay(false);
  statusLcd.setRotation(1);
  statusLcd.setSwapBytes(true);
  statusLcd.setBrightness(255);

  lv_init();
  initLvglDisplay(mainBuffer, sizeof(mainBuffer) / sizeof(mainBuffer[0]), LCD_WIDTH, LCD_HEIGHT,
                  mainFlushCb, &mainLvDisplay);
  initLvglDisplay(statusBuffer, sizeof(statusBuffer) / sizeof(statusBuffer[0]), STATUS_LCD_WIDTH, STATUS_LCD_HEIGHT,
                  statusFlushCb, &statusLvDisplay);

  drawStaticUi();
  drawRadarStaticUi();
  readSwitches();
  refreshLocalAnchorBitsFromSwitches();
  for (size_t i = 0; i < 4; i++) {
    lastSwitchState[i] = switchState[i];
  }
  applyOutputs();
  drawStatusUi();
  drawRadarPosition();

  Serial.println("ESP32-S3 peripheral demo ready");
  printUsbHelp();
  requestAnchorId();
}

void loop() {
  static uint32_t lastLvglTickMs = millis();
  const uint32_t nowMs = millis();
  const uint32_t elapsedMs = nowMs - lastLvglTickMs;
  if (elapsedMs > 0) {
    lv_tick_inc(elapsedMs);
    lastLvglTickMs = nowMs;
  }

  readSwitches();
  applyOutputs();
  readAnchorUart();
  updateAnchorUartTimeout();
  readUsbCommands();
  readAsrUart();
  updateEspNowLinkState();
  updateAuthZoneState();
  updateDoorZoneAnnouncements();

  drawStatusUi();
  drawRadarPosition();

  if (millis() - lastEspNowSendMs >= 500) {
    sendEspNowId();
  }

  lv_timer_handler();
}
