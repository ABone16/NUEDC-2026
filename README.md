![NUEDC 2026 C 题 · 数字钥匙实验系统与智能门锁定位示意图](docs/images/cover.webp)

<h1 align="center">基于无线通信的数字钥匙实验系统</h1>

<p align="center">
  2026 年全国大学生电子设计竞赛<br>
  <strong>湖南省赛区 C 题一等奖</strong>
  <br>
  我们将制作过程中的代码、模型和资料整理在这里，希望能对你有所帮助。祝你电赛顺利！
</p>
<p align="center">
  <a href="C题_基于无线通信的数字钥匙实验系统.pdf">C 题原文</a> ·
  <a href="#目录说明">目录</a> ·
  <a href="#快速开始">快速开始</a> ·
  <a href="#模拟调试">模拟调试</a> ·
  <a href="#模型与资料">资料</a>
</p>
<br>
<p align="center">
作品展示
</p>
<p align="center">
  <img src="docs/images/成品_智能门锁.jpg" width="39%" alt="智能门锁正面，外壳上装有 UWB 基站、指示灯和扬声器">
  &nbsp;
  <img src="docs/images/成品_门锁显示.jpg" width="39%" alt="门锁背面的扇形雷达主屏、状态屏和拨码开关">
  <br>
  <sub>门锁正面的 UWB 基站（左）与背面的双屏（右）</sub>
</p>
<p align="center">
  <img src="docs/images/成品_数字钥匙.jpg" width="39%" alt="数字钥匙正面，四位数码管、拨码开关和电源开关">
  &nbsp;
  <img src="docs/images/成品_钥匙侧面.jpg" width="39%" alt="数字钥匙侧面，电池接口和 UWB 信标">
  <br>
  <sub>数字钥匙正面的数码管与拨码（左）与侧面的接口和信标（右）</sub>
</p>

## 工作原理

数字钥匙和智能门锁各用一块 ESP32-S3。门锁通过两条独立的通信链路获取钥匙的身份和位置

- 钥匙通过 **ESP-NOW** 每 500 ms 发送一次 4 位拨码 ID，拨码改变时立即重发。门锁将收到的 ID 与本机拨码值比较
- **UWB** 定位使用爱蓝信 ALX-G100A 单基站和信标。信标装在钥匙上，基站装在门锁上。基站通过 UART 发送 `0x2001` 定位帧，上报距离、方位角和俯仰角。模块内部的 `TagID` 只用于基站与信标配对

![爱蓝信 ALX-G100A，单基站与信标](docs/images/uwb-alx-g100a.png)

### 区域判定

赛题以直径 60 cm 的圆柱体边界为测距零点。门锁先把基站上报的距离减去 **30 cm**，负值按 0 处理，再用卡尔曼滤波后的距离判断区域

带着身份匹配的数字钥匙从正前方走近，门锁会在 **2 m** 处迎宾，进入 **1 m** 范围时自动开锁。退到 1 m 以外，门锁重新闭锁。我们按赛题要求，用 LED 和屏幕状态模拟开锁与闭锁

| 区域 | 距离 (cm) | ID 匹配时 |
| --- | --- | --- |
| 感应区 | > 200 | 显示 ID 和位置 |
| 迎宾区 | 101～200 | 靠近时播报迎宾语音 |
| 开锁区 | 0～100 | 播报开锁语音 |

ID 匹配且距离不超过 200 cm 时，蜂鸣器持续鸣叫。进入开锁区时，状态屏显示 `OPEN`，GPIO5 的 LED 亮 1 秒。离开时，状态屏显示 `CLOSE`，GPIO4 的 LED 亮 1 秒

**ID 不匹配时**，门锁仍显示位置和 `MISMATCH`，不会迎宾或开锁

> **开发细节**\
1.赛题规定的测试扇区是门锁正前方 ±45°。由于该UWB模块在>±30°位置表现差劲，在±45°处甚至会出现大幅度漂移现象，于是为了减小误差，当前固件会将越界角度限制到 ±45°\
2.同理，该模块在200cm内距离精度表现良好，超过200cm后就会出现大幅度漂移，于是我们将固件测距上限设置在了320cm\
3.距离过远或角度过大的情况下，人体以及障碍会对UWB测距结果造成巨大偏差，在移动信标的过程中人体要远离信标，操作迅速\
4.这个模块真的很垃圾

### 门锁固件流程图

![门锁固件接收 ESP-NOW 身份帧和 UWB 定位帧，判断区域后控制双屏、语音、LED 与蜂鸣器](docs/images/代码功能实现图.png)

## 目录说明

### 固件与调试工具

| 工程名称 | 路径与用途 |
| --- | --- |
| 智能门锁 | [`arduino-esp32s3-peripherals/`](arduino-esp32s3-peripherals/)<br>解析 UWB 定位帧、核对身份，控制双屏、语音、LED 和蜂鸣器 |
| 数字钥匙 | [`arduino-esp32s3-beacon/`](arduino-esp32s3-beacon/)<br>读取拨码 ID，驱动数码管并通过 ESP-NOW 发送 ID |
| 显示测试 | [`arduino-esp32s3-74HC595_4Digit_Display/`](arduino-esp32s3-74HC595_4Digit_Display/)<br>独立检查四位数码管的 74HC595 接线、段码和位选 |
| 模拟基站 | [`esp32c3-anchor-simulator/`](esp32c3-anchor-simulator/)<br>在网页上设置距离和角度，由 ESP32-C3 通过串口发送定位帧 |
| 电脑调试 | [`anchor_simulator.py`](arduino-esp32s3-peripherals/anchor_simulator.py)<br>门锁工程内的 Python 模拟器，可发送心跳帧和定位帧 |

### 文档、模型与赛题

| 资料 | 路径与内容 |
| --- | --- |
| 技术文档 | [`docs/`](docs/)<br>C 题文字版、系统设计说明、基站与信标通信协议、设计报告信息采集清单 |
| 项目图片 | [`docs/images/`](docs/images/)<br>项目封面、门锁与钥匙成品照、UWB 模块图和门锁固件流程图 |
| C 题模型 | [`UWB_Models/`](UWB_Models/)<br>基站与钥匙外壳的 SolidWorks 零件和装配体 |
| 商家资料 | [`UWB商家资料.zip`](UWB商家资料.zip)<br>UWB 模块规格书、例程、驱动和演示资料 |
| C 题原文 | [`C题_基于无线通信的数字钥匙实验系统.pdf`](C题_基于无线通信的数字钥匙实验系统.pdf)<br>根目录下的官方赛题 PDF，`docs/` 内也有一份副本 |
| H 题模型 | [`赛前押题H题模型/`](赛前押题H题模型/)<br>赛前设计的结构模型及《车载平衡滚球运动控制系统》赛题 PDF |
| 全部赛题 | [`2026年全国大学生电子设计竞赛赛题（完整版）/`](2026年全国大学生电子设计竞赛赛题（完整版）/)<br>A～H 题官方赛题、题目列表及 D 题附图 |

## 快速开始

### 1. 准备开发环境与硬件

在 Arduino IDE 中安装 ESP32 开发板支持包，选择对应的 ESP32-S3 开发板。门锁工程还需要在库管理器中安装 `LovyanGFX` 和 `lvgl`，并保留工程自带的 `lv_conf.h` 和 `build_opt.h`

- **智能门锁**（[接线表](arduino-esp32s3-peripherals/README.md#接线) · [门锁固件](arduino-esp32s3-peripherals/arduino-esp32s3-peripherals.ino)）接入 UWB 基站、4 位拨码开关、4 路 LED、有源蜂鸣器和语音模块。两块 ST7789 屏分别显示雷达图（320 × 240）和门锁状态（1.14 英寸，240 × 135）
- **数字钥匙**（[接线表](arduino-esp32s3-beacon/README.md#接线) · [钥匙固件](arduino-esp32s3-beacon/arduino-esp32s3-beacon.ino)）用 4 位拨码开关设置 ID，通过 74HC595 驱动四位数码管显示 ID。UWB 信标独立工作

原作的 ASR 语音模块已停售。[门锁说明](arduino-esp32s3-peripherals/README.md#区域动作)保留了串口播报帧，换用其他模块时需按对应协议调整

### 2. 烧录固件并配对

1. 用 Arduino IDE 分别烧录门锁和钥匙固件。将串口监视器设为 `115200` 波特率，依次复位两块板，记下门锁的 `Anchor ESP MAC` 和钥匙的 `Beacon ESP MAC`
2. 将**钥匙的 MAC** 填到门锁固件的 `ESPNOW_PEER_MAC`，将**门锁的 MAC** 填到钥匙固件的同名字段
3. 确认两端的 `ESPNOW_CHANNEL`、`ESPNOW_PMK` 和 `ESPNOW_LMK` 一致，重新烧录两端
4. 将两端拨码设为 `0101`，确认状态屏显示 `MATCH`。拨动钥匙上的任意一位，状态应变为 `MISMATCH`

### 3. 验证定位

将两端拨码调回一致，接好已配对的 UWB 基站和信标。让钥匙从 2 m 外沿正前方靠近，观察雷达光点、距离和开闭锁状态。若显示 `MATCH` 但没有距离，检查基站 TX 是否接到门锁 GPIO12，以及基站是否输出 `0x2001` 定位帧

## 模拟调试

没有 UWB 基站时，可以用电脑或 ESP32-C3 模拟定位帧。**模拟器只提供位置**，测试迎宾和开锁仍需要已配对的 ESP32-S3 钥匙发送 ID

### 方式一 · 电脑串口模拟器

使用 3.3 V USB 转串口模块，将 TX 接门锁 GPIO12、RX 接 GPIO13，双方共地。在[门锁工程目录](arduino-esp32s3-peripherals/)下运行以下命令

```powershell
pip install pyserial PyQt5
python anchor_simulator.py
```

在[模拟器](arduino-esp32s3-peripherals/anchor_simulator.py)中选择转接模块的串口，点击 `Open`，将 `Auto report` 从 `heartbeat` 切换到 `position`。建议将 `Interval` 设为 0.2 秒。`Tag ID Bits` 只改变定位帧中的标签编号

### 方式二 · ESP32-C3 模拟基站

将 ESP32-C3 的 GPIO4 接门锁 GPIO12，双方共地。安装 PlatformIO 后，在[模拟基站工程目录](esp32c3-anchor-simulator/)下运行以下命令，再按[网页调试说明](esp32c3-anchor-simulator/README.md#网页调试)设置距离和角度

```powershell
pio run --target upload
```

### 跨区测试

确认 ID 匹配，将方位角设为 0°，按下表依次修改模拟器的原始距离（单位为 cm）。每次等读数稳定后再切换，观察跨过 1 m 边界时哪一盏 LED 亮起

| 输入 | 校正后 | 预期现象 |
| --- | --- | --- |
| 280 | 250 | 感应，蜂鸣器静音 |
| 180 | 150 | 迎宾，蜂鸣器响 |
| 110 | 80 | 开锁，GPIO5 灯亮 |
| 180 | 150 | 闭锁，GPIO4 灯亮 |
| 280 | 250 | 蜂鸣器停止鸣叫 |

## 模型与资料

| 内容 | 文件与说明 |
| --- | --- |
| C 题 | [赛题文字版](docs/赛题.md) · [系统设计说明](docs/系统设计说明.md) · [设计报告信息采集清单](docs/设计报告信息采集清单.md) |
| 结构 | [SolidWorks 零件与装配体](UWB_Models/) · [基站装配体](UWB_Models/基站装配体.SLDASM) · [钥匙外壳装配体](UWB_Models/钥匙外壳装配体.SLDASM) |
| UWB | [基站协议](docs/基站通信协议.md) · [信标协议](docs/信标通信协议.md) · [商家资料包](UWB商家资料.zip) |
| 测试 | [74HC595 数码管测试工程](arduino-esp32s3-74HC595_4Digit_Display/)使用 GPIO5/6/7，正式钥匙固件使用 GPIO10/11/14 |
| H 题 | [车载平衡滚球运动控制系统赛题](赛前押题H题模型/H题_车载平衡滚球运动控制系统.pdf) · [赛前押题结构模型](赛前押题H题模型/)（仅结构设计） |
| 赛题 | [2026 年 A～H 题及附件](2026年全国大学生电子设计竞赛赛题（完整版）/) |

## 许可证

本项目的源码和原创文档采用 [MIT License](LICENSE)。赛题和 UWB 商家资料的版权归各自权利人所有，使用和转载时请遵守原资料的授权条款
