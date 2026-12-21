// ESP32-S3 + two 74HC595 chips + 4-digit 7-segment display
// Wiring:
//   Module SCLK -> ESP32-S3 GPIO5
//   Module RCLK -> ESP32-S3 GPIO6
//   Module DIO  -> ESP32-S3 GPIO7
//   Module VCC  -> 3V3 or 5V, depending on your module
//   Module GND  -> GND

#define SCLK_PIN 5
#define RCLK_PIN 6
#define DIO_PIN  7

// Change these two options if your module displays wrong segments or all digits stay dark.
#define COMMON_ANODE true
#define DIGIT_SELECT_ACTIVE_LOW false

// Most two-74HC595 display modules shift the segment byte first, then the digit-select byte.
#define SHIFT_DIGIT_BYTE_FIRST false

const byte SEGMENT_MAP[10] = {
  0b00111111, // 0
  0b00000110, // 1
  0b01011011, // 2
  0b01001111, // 3
  0b01100110, // 4
  0b01101101, // 5
  0b01111101, // 6
  0b00000111, // 7
  0b01111111, // 8
  0b01101111  // 9
};

const byte DIGIT_MAP[4] = {
  0b00000001,
  0b00000010,
  0b00000100,
  0b00001000
};

int digits[4] = {0, 0, 0, 0};
unsigned int counter = 0;
unsigned long lastCounterUpdate = 0;

byte segmentByte(byte number)
{
  byte value = SEGMENT_MAP[number % 10];

  if (COMMON_ANODE) {
    value = ~value;
  }

  return value;
}

byte digitByte(byte position)
{
  byte value = DIGIT_MAP[position % 4];

  if (DIGIT_SELECT_ACTIVE_LOW) {
    value = ~value;
  }

  return value;
}

void writeDisplayBytes(byte digitSelect, byte segments)
{
  digitalWrite(RCLK_PIN, LOW);

  if (SHIFT_DIGIT_BYTE_FIRST) {
    shiftOut(DIO_PIN, SCLK_PIN, MSBFIRST, digitSelect);
    shiftOut(DIO_PIN, SCLK_PIN, MSBFIRST, segments);
  } else {
    shiftOut(DIO_PIN, SCLK_PIN, MSBFIRST, segments);
    shiftOut(DIO_PIN, SCLK_PIN, MSBFIRST, digitSelect);
  }

  digitalWrite(RCLK_PIN, HIGH);
}

void refreshDisplay()
{
  static byte position = 0;

  writeDisplayBytes(digitByte(position), segmentByte(digits[position]));
  position = (position + 1) % 4;
}

void setNumber(unsigned int value)
{
  value %= 10000;
  digits[0] = value % 10;
  digits[1] = (value / 10) % 10;
  digits[2] = (value / 100) % 10;
  digits[3] = value / 1000;
}

void setup()
{
  pinMode(SCLK_PIN, OUTPUT);
  pinMode(RCLK_PIN, OUTPUT);
  pinMode(DIO_PIN, OUTPUT);

  digitalWrite(SCLK_PIN, LOW);
  digitalWrite(RCLK_PIN, LOW);
  digitalWrite(DIO_PIN, LOW);

  setNumber(counter);
}

void loop()
{
  refreshDisplay();
  delay(2);

  if (millis() - lastCounterUpdate >= 1000) {
    lastCounterUpdate = millis();
    counter++;
    setNumber(counter);
  }
}
