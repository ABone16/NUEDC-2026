# 数字钥匙固件

本工程运行在钥匙端 ESP32-S3 上，读取 4 位拨码 ID，用数码管显示，并通过 ESP-NOW 把身份发给智能门锁。

目录名和 `.ino` 文件名保持 `arduino-esp32s3-beacon`，这样 Arduino IDE 可以直接打开。

## 接线

| 外设 | 信号 | ESP32-S3 GPIO | 说明 |
| --- | --- | ---: | --- |
| 拨码开关 1-4 | 输入 | 15, 16, 17, 18 | 开关接到 GND，使用内部上拉 |
| CH340 调试串口 | RX | 8 | 接 CH340 TX |
| CH340 调试串口 | TX | 9 | 接 CH340 RX |
| 74HC595 四位数码管 | SCLK | 10 | 移位时钟 |
| 74HC595 四位数码管 | RCLK | 11 | 锁存时钟 |
| 74HC595 四位数码管 | DIO / DIN / DS | 14 | 串行数据 |

## 数码管接线

| 数码管模块 | ESP32-S3 GPIO |
| --- | ---: |
| `SCLK` | 10 |
| `RCLK` | 11 |
| `DIO` / `DIN` / `DS` | 14 |
| `VCC` | 3V3 或 5V，按模块要求 |
| `GND` | GND |

当前配置为共阳、段选低电平有效、位选高电平有效，并且先移送段码、再移送位选码。

如果只想先确认数码管硬件，可先烧录 `arduino-esp32s3-74HC595_4Digit_Display/`。注意测试工程的脚位与本工程不同。

## 运行行为

- 4 位拨码开关组成钥匙 ID。
- 输入使用内部上拉，因此低电平表示 `1`，高电平表示 `0`。
- 数码管以二进制形式显示当前 ID，例如 `0101`。
- 钥匙每 500 ms 向配对门锁发送一次 4 位 ID；拨码变化时会立即再发一次。
- 收到门锁 ID 后，串口会打印双方是否匹配。
- 本工程不直接驱动 UWB 信标串口，也不使用本地 LED 和蜂鸣器。

## 串口命令

USB 串口或 GPIO8/9 外接 CH340 均可，监视器需打开换行：

- `help`

GPIO12 和 GPIO13 目前未使用。

## ESP-NOW 配对

钥匙和门锁使用加密单播。只有来自 `ESPNOW_PEER_MAC` 的报文会被接受。

1. 先把当前程序烧进两块板。
2. 从串口读取 `Anchor ESP MAC` 和 `Beacon ESP MAC`。
3. 把钥匙 MAC 填进 `arduino-esp32s3-peripherals.ino` 的 `ESPNOW_PEER_MAC`。
4. 把门锁 MAC 填进本工程的 `ESPNOW_PEER_MAC`。
5. 重新烧录两端。

两端的 `ESPNOW_PMK`、`ESPNOW_LMK` 和 `ESPNOW_CHANNEL` 必须一致。

ESP-NOW 只能同步两块 ESP32 的 4 位业务 ID。如果 UWB 模块要求内部 ID 匹配后才输出距离和角度，还需要按 [docs/信标通信协议.md](../docs/信标通信协议.md) 配置信标和基站。
