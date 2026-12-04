# Electric_Game

2026 年全国电子设计竞赛 H 题全部工作内容。

本仓库用**多个分支**存放独立工程，每个分支的根目录就是一个完整工程：

| 分支 | 工程 | 技术要点 |
| --- | --- | --- |
| [`LinerCar`](https://github.com/7om-Balancist/Electric_Game/tree/LinerCar) | 循迹小车（MSPM0G3507） | 8 路灰度串行采样 · 加权质心定位 · 位置 PI · L 形直角状态机 · HC-05 蓝牙在线调参 · ILI9341 实时监控 |
| [`ZDT_Ball-Controller`](https://github.com/7om-Balancist/Electric_Game/tree/ZDT_Ball-Controller) | 钢球位置闭环（MSPM0G3507） | MaixCAM 视觉 · JY61P 加速度前馈 · 位置-速度 PD + 非线性补偿 · ZDT Emm V5 · 7 态状态机 + 8 个锁存故障 |
| **`F407_Controller_OTA_Remake`** | **钢球闭环 + 蓝牙 OTA（STM32F407）** | 视觉 14B 帧 · Q5 PD 控制 · ZDT 步进 · SSD1306 显示 · Bootloader 单槽 OTA + CRC 校验 · Python 上位机 |

## 取用

```bash
git clone -b F407_Controller_OTA_Remake https://github.com/7om-Balancist/Electric_Game.git
```

---

# F407_Controller_OTA_Remake

钢球位置闭环控制在 STM32F407VET6 上的移植版本，并加入**蓝牙 OTA 在线升级**。

## 硬件

| 部分 | 型号 / 接口 |
| --- | --- |
| MCU | STM32F407VET6，168MHz（HSI 16M → PLL） |
| 视觉 | MaixCAM2，UART1（PA9/PA10）115200 |
| 步进驱动 | ZDT Emm_V5 闭环步进，UART2（PA2/PA3）115200 |
| 蓝牙 | HC-05，UART4（PC10/PC11）38400 |
| 显示 | SSD1306 OLED，I2C1（PB6/PB7）100kHz |
| 编码器 | ZDT 绝对位置（3200 脉冲/圈） |

## Flash 分区

| 区域 | 地址 | 大小 | 说明 |
| --- | --- | --- | --- |
| Bootloader | `0x08000000` | 32KB | 校验 + 跳转 + OTA 接收 |
| 镜像头 | `0x08008000` | 128B | magic/version/length/crc32/generation |
| App | `0x08008080` | 95.8KB | 链接地址，`VECT_TAB_OFFSET=0x8080` |

## OTA 流程

```
PC ──蓝牙──> App（收到 START 帧）──写 RAM 标记──> NVIC_SystemReset
                                                      │
              Bootloader 启动 ──看到标记──> 擦除 App 区
                                                      │
              PC 逐包发送（128B/包，逐包 ACK）        │
                                                      ▼
              CRC 校验通过 ──写镜像头(magic 最后)──> 复位 ──> 跳新 App
```

- 传输中断 / 掉电 / CRC 错 → 镜像头不完整 → 下次上电停在 Bootloader，重新发即可（不会砖）
- 每次上电都会校验镜像 CRC，Flash 损坏也能发现

## 蓝牙命令（App 运行时，文本模式）

| 发送 | 回复 |
| --- | --- |
| `ping` | `PONG` |
| `info` | `BT-OK slot=A gen=N ver=M` |
| `stat` | `ST=RUN P=Q5 F=0 X=162 T=160 E=2 A=45ms R=4 N=1` |
| `pos` | `X= V= E= A=ms` |
| `start` / `stop` | `START OK` / `STOP OK` |
| `reset` | `RESET OK` |
| `tz 200` / `tz off` | 强制目标点 / 交还相机 |
| `reboot` | 软复位 |

详见 [Python串口命令手册.md](Python串口命令手册.md)。

## 构建

### App

```
Keil MDK 打开 MDK-ARM/App_A.uvprojx
F7 编译 → F8 下载（烧到 0x08008080）
```

`App_B.uvprojx` 为双槽 A/B 预留（链接在 `0x08020080`），单槽方案下用不到。

### Bootloader

```
Keil MDK 打开 MDK-ARM/Bootloader2.uvprojx
F7 编译 → F8 下载（烧到 0x08000000）
```

### 烧录顺序

```
① Bootloader2 → 0x08000000
② App_A       → 0x08008080
③ 上电
```

> 注意：用 Keil 烧 App 会**擦掉镜像头**，此时 Bootloader 走"向量表兜底"直接跳转；
> 走一次 OTA 之后才会有正式的镜像头。

## 上位机

```
pip install pyserial

python tools\ota_tool.py --list           # 找串口
python tools\ota_tool.py --port COM26 info
python tools\ota_tool.py --port COM26 send MDK-ARM\App_A\app_a.bin
```

## 目录

```
Core/          App 源码（控制、视觉、OTA、显示）
Drivers/       STM32F4 HAL + CMSIS
Bootloader2/   当前在用的 Bootloader 源码
Bootloader/    早期手写裸机 Bootloader（已弃用，仅留档）
MDK-ARM/       Keil 工程（App_A / App_B / Bootloader2）
tools/         Python OTA 上位机
docs/          OTA / Bootloader 学习复盘
```

## 已知限制

- 单槽方案：升级时先擦后写，中途断电只能重新发一次（Bootloader 不会坏）
- 未实现 A/B 双槽回滚（设计见 `docs/OTA_Bootloader_复盘.md`）
