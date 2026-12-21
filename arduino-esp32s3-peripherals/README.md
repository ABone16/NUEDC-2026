# 智能门锁固件

本工程运行在门锁端 ESP32-S3 上，负责读取 UWB 基站串口、接收数字钥匙的 ESP-NOW 身份帧，并驱动双屏、LED、蜂鸣器和语音模块。

目录名和 `.ino` 文件名保持 `arduino-esp32s3-peripherals`，这样 Arduino IDE 可以直接打开。

## 依赖库

在 Arduino 库管理器中安装：

- `LovyanGFX`
- `lvgl`

工程内已包含 `lv_conf.h`，其中 `LV_COLOR_DEPTH 16`，便于把 LVGL 缓冲区直接刷到 SPI 屏。`build_opt.h` 中的 `-DLV_CONF_INCLUDE_SIMPLE` 会让编译过程使用本目录下的 LVGL 配置。

## 接线

| 外设 | 信号 | ESP32-S3 GPIO | 说明 |
| --- | --- | ---: | --- |
| 主屏 ST7789 | SDA/MOSI | 40 | SPI 数据 |
| 主屏 ST7789 | SCL/SCLK | 41 | SPI 时钟 |
| 主屏 ST7789 | DC | 39 | 数据/命令 |
| 主屏 ST7789 | 背光 | 42 | 高电平点亮 |
| 主屏 ST7789 | CS | 10 | 片选 |
| 主屏 ST7789 | RESET | 11 | 复位 |
| 1.14 寸状态屏 ST7789 | SDA/MOSI | 40 | 与主屏共用 SPI 数据 |
| 1.14 寸状态屏 ST7789 | SCL/SCLK | 41 | 与主屏共用 SPI 时钟 |
| 1.14 寸状态屏 ST7789 | CS | 14 | 片选 |
| 1.14 寸状态屏 ST7789 | DC | 38 | 数据/命令 |
| 1.14 寸状态屏 ST7789 | RESET | 3 | 复位 |
| 1.14 寸状态屏 ST7789 | BL | 2 | 高电平点亮 |
| LED 1-4 | 输出 | 4, 5, 6, 7 | 需串联限流电阻 |
| 拨码开关 1-4 | 输入 | 15, 16, 17, 18 | 开关接到 GND，使用内部上拉 |
| 蜂鸣器 | 输出 | 21 | 低电平触发，空闲为高电平 |
| 基站 UART1 | RX | 12 | 接基站 TX |
| 基站 UART1 | TX | 13 | 接基站 RX |
| ASR 语音 UART | RX | 8 | 接语音模块 TX |
| ASR 语音 UART | TX | 9 | 接语音模块 RX |

人声播报模块目前已停售，公开资料已经找不到。下面只保留本作品实际使用的接线和播报帧。

## 运行行为

- 4 位拨码开关组成门锁要验证的目标 ID。开关闭合为低电平，表示该位为 1。
- 主屏用 LovyanGFX + LVGL 显示 `-45°` 到 `+45°` 的雷达图。
- 1.14 寸状态屏显示拨码 ID、匹配状态、距离、方位角和俯仰角。
- 基站串口按 `115200` 解析十六进制协议。
- 基站上报距离会先减去 30 cm 圆柱半径；小于 0 的结果按 0 处理。方位角会限制在 `-45°` 到 `+45°`。
- 检测到基站在线并读到基站 ID 后，会发送 `0x2086` 打开模块内部卡尔曼滤波。基站断开再连上后会再发一次。
- 应用层还会对距离和方位角做一维卡尔曼滤波。俯仰角不滤波。
- ESP-NOW 每 500 ms 向配对钥匙发送门锁 4 位 ID，并接收钥匙 ID。
- 只有身份匹配且位于正前方扇区内时，才执行迎宾和开锁。

## 区域动作

| 区域 | 校正后距离 |
| --- | --- |
| 开锁区 | 0～100 cm |
| 迎宾区 | 101～200 cm |
| 感应区 | 大于 200 cm |

身份匹配时：

- 进入迎宾区：ASR `AA 55 01 61 55 AA`
- 进入开锁区：ASR `AA 55 02 62 55 AA`
- 离开开锁区：ASR `AA 55 03 63 55 AA`
- 离开迎宾区：ASR `AA 55 04 64 55 AA`

身份不匹配但进入迎宾区或开锁区：

- ASR `AA 55 05 65 55 AA`

LED 和蜂鸣器：

- GPIO4、GPIO5 为低电平点亮，默认高阻关闭。
- 进入开锁区时 GPIO5 点亮 1 秒；离开开锁区时 GPIO4 点亮 1 秒。
- 身份匹配且距离不超过 200 cm 时，蜂鸣器保持鸣叫。
- GPIO6、GPIO7 跟随第 3、4 位拨码开关。

滤波参数在 `arduino-esp32s3-peripherals.ino` 顶部，名称以 `DISTANCE_FILTER_` 和 `AZIMUTH_FILTER_` 开头。

## ESP-NOW 配对

门锁和钥匙使用加密单播，不使用广播。

- 门锁角色：`ESPNOW_ROLE_ANCHOR`
- 钥匙角色：`ESPNOW_ROLE_TAG`
- 信道：`1`
- 报文：魔术字 `UWB1`、角色、4 位 ID、运行时间
- 只接受 `ESPNOW_PEER_MAC` 指定的对端
- 两端 PMK/LMK 必须一致

配对步骤：

1. 先把当前程序烧进两块板。
2. 从串口读取 `Anchor ESP MAC` 和 `Beacon ESP MAC`。
3. 把钥匙 MAC 填进本工程的 `ESPNOW_PEER_MAC`。
4. 把门锁 MAC 填进 `arduino-esp32s3-beacon.ino` 的 `ESPNOW_PEER_MAC`。
5. 重新烧录两端。

ESP-NOW 只同步两块 ESP32 的 4 位业务 ID，不能改 UWB 模块内部 ID。如果基站只有在内部 ID 匹配时才输出 `0x2001`，还需要单独配置 UWB 基站和信标。

## 基站串口命令

程序内已包含这些配置函数：

- `requestAnchorId()`
- `requestConfigMode()`
- `setConfigMode(enabled)`
- `requestKalmanFlag(anchorId)`
- `setKalmanFlag(anchorId, enabled)`
- `requestAnchorType(anchorId)`
- `requestAnchorVersion(anchorId)`

上电后会自动读取一次基站 ID。也可以在 USB 串口监视器中发送下列命令，并打开换行：

- `help`
- `aid`
- `cfg?`
- `cfg 0` 或 `cfg 1`
- `kal? 00000064`
- `kal 00000064 1`
- `type? 00000064`
- `ver? 00000064`

协议细节见 [docs/基站通信协议.md](../docs/基站通信协议.md)。

## 电脑端模拟基站

```powershell
pip install pyserial PyQt5
python arduino-esp32s3-peripherals\anchor_simulator.py
```

打开界面后选择串口，点击 `Open`，再选择 `heartbeat` 或 `position`。`Tag ID Bits` 必须是 4 个 `0/1`，例如 `0101`。

也可以直接用命令行：

```powershell
python arduino-esp32s3-peripherals\anchor_simulator.py COM7 --report heartbeat
python arduino-esp32s3-peripherals\anchor_simulator.py COM7 --report position --interval 0.5
```
