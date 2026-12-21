# 74HC595 四位数码管测试程序

这是数字钥匙数码管的独立测试工程，用来确认两片 74HC595 和四位数码管接线是否正确。正式钥匙固件见 `arduino-esp32s3-beacon/`。

## 接线

| 数码管模块 | ESP32-S3 |
| --- | --- |
| `SCLK` | GPIO5 |
| `RCLK` | GPIO6 |
| `DIO` / `DIN` / `DS` | GPIO7 |
| `VCC` | 3V3 或 5V，按模块要求 |
| `GND` | GND |

注意：这里的测试脚位和正式钥匙固件不同。钥匙工程使用 GPIO10、GPIO11、GPIO14。

## 现象

程序会从 0 开始每秒加 1，并循环显示在四位数码管上。如果段码颠倒、全亮或全灭，可修改文件顶部的：

- `COMMON_ANODE`
- `DIGIT_SELECT_ACTIVE_LOW`
- `SHIFT_DIGIT_BYTE_FIRST`
