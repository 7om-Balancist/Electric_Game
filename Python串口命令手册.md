# Python 串口命令手册

> 工程：`D:\stm32\F407 Hal\MCU_Design_BlueTooth_OTA_ZDT`
> 工具：`tools\ota_tool.py`（Python + pyserial，替代串口助手）
> 硬件：HC-05 蓝牙模块 → UART4（PC10/PC11），38400 8N1

---

## 零、准备

```powershell
cd "D:\stm32\F407 Hal\MCU_Design_BlueTooth_OTA_ZDT"
pip install pyserial
```

> **串口是独占的**：跑脚本前先关掉串口助手 / XCOM / SSCOM，否则会报"打不开"。

---

## 一、找串口

```powershell
python tools\ota_tool.py --list
```

输出示例：

```
COM25  蓝牙链接上的标准串行 (COM25)
COM26  蓝牙链接上的标准串行 (COM26)
```

**HC-05 会有两个口**：用**"传出"**那个（Windows 蓝牙设置 → COM 端口里看方向）。

自动扫描（谁应答就是谁）：

```powershell
python tools\ota_tool.py --scan
```

```
扫描 6 个串口（每个最多等 2.5 秒）...
  COM23    打不开（SerialException）
  COM26    <<< 有设备应答！  蓝牙链接上的标准串行
用这个命令继续： python tools\ota_tool.py --port COM26 info
```

---

## 二、查询状态

```powershell
python tools\ota_tool.py --port COM26 info
```

| 输出 | 含义 |
|---|---|
| `当前槽=A  generation=1  version=2` | 设备运行 A 槽，第 1 代 |
| `当前槽=A (无镜像头)  generation=0` | A 槽是用 Keil 烧的，没经过 OTA |
| `INFO 无应答` | 设备没跑 / 端口错 / 蓝牙没连上 |

---

## 三、发单条文本命令

```powershell
python tools\ota_tool.py --port COM26 cmd ping
python tools\ota_tool.py --port COM26 cmd stat
python tools\ota_tool.py --port COM26 cmd "tz 200"
```

> 注意：`cmd` 只是发一条就退出，串口会关掉；连续操作请用 `shell`。

---

## 四、交互模式（推荐）★

```powershell
python tools\ota_tool.py --port COM26 shell
```

进入后提示符是 `ota>`，**串口一直开着**，可连续执行：

```
ota> info
当前槽=A  generation=1  version=2

ota> ping
PONG

ota> stat
ST=RUN P=Q5 F=0 X=162 T=160 E=2 A=45ms R=4 N=1

ota> quit
```

### 全部命令

| 命令 | 作用 | 典型回复 |
|---|---|---|
| `info` | 槽位 / 代数 / 版本 | `当前槽=A generation=1 version=2` |
| `ping` | 链路测试 | `PONG` |
| `stat` | 完整状态 | `ST=RUN P=Q5 F=0 X=162 T=160 E=2 A=45ms R=4 N=1` |
| `pos` | 球位置/速度/误差 | `X=162 V=12 E=2 A=45ms` |
| `start` | 启动控制 | `START OK` / `START FAIL` |
| `stop` | 停止控制 | `STOP OK` |
| `reset` | 清故障 | `RESET OK` |
| `tz 200` | 强制目标点 200px（接管相机） | `TZ=200 (camera off)` |
| `tz off` | 目标点交还相机 | `TZ=camera` |
| `ota` | 请求升级 → 复位进 Bootloader | `ENTER OTA` |
| `rollback` | 回滚到另一个槽 | `ROLLBACK` |
| `reboot` | 软复位 | `REBOOT` |
| `send [bin]` | 升级固件 | 见下文 |
| `help` | 命令列表 | — |
| `quit` / `q` | 退出 | — |

### `stat` 字段含义

```
ST=RUN  P=Q5  F=0  X=162  T=160  E=2  A=45ms  R=4  N=1
│       │     │    │      │      │    │       │    └ 轮询到数据的次数
│       │     │    │      │      │    │       └ 收到字节总数
│       │     │    │      │      │    └ 样本帧龄(ms)，丢球时一直涨
│       │     │    │      │      └ 误差 X-T
│       │     │    │      └ 目标点(相机点选或 tz)
│       │     │    └ 球在画面里的 x(px)
│       │     └ 故障码 0=无
│       └ 档位
└ 状态 WAIT/ENABLE/ORIGIN/ARMED/RUN/STOP/FAULT
```

---

## 五、OTA 升级

### 5.1 单槽方式（直接指定 bin）

```powershell
python tools\ota_tool.py --port COM26 send MDK-ARM\App_A\app_a.bin
```

### 5.2 A/B 自动选槽（推荐）

```powershell
python tools\ota_tool.py --port COM26 send ^
    --bin-a MDK-ARM\App_A\app_a.bin ^
    --bin-b MDK-ARM\App_B\app_b.bin
```

它会先 `info` 问设备当前在哪个槽，然后**自动发另一个槽的固件**：

```
当前槽=A  generation=1  version=2
当前在 A 槽 -> 发送 MDK-ARM\App_B\app_b.bin
固件 MDK-ARM\App_B\app_b.bin：33360 字节，CRC32=0x1A2B3C4D
① 请求 App 进入升级模式...
   App 已应答，等待复位进 Bootloader...
② Bootloader 擦除目标槽，请稍候...
   擦除完成，目标槽 = B，开始传输（261 包）
   100%  33360/33360  12.5s
③ 提交校验...
升级完成，设备正在复位...
```

### 5.3 升级过程中屏幕显示

```
BOOTLOADER
RUN SLOT A
GEN 1
UPDATING
12000 B 36%
DO NOT POWER OFF
```

升级成功后复位，显示 `RUN SLOT B / GEN 2`。

---

## 六、回滚

```powershell
ota> rollback
ROLLBACK
```

设备复位 → Bootloader 把当前槽标记作废（`invalid` 字节写成 `0x00`）→ 自动启动另一个槽。

验证：

```powershell
ota> info
当前槽=B  generation=1  version=2     ← 已经回到旧槽
```

> **回滚是一次性的**：被作废的槽必须重新 OTA 或用 Keil 擦除扇区才能再用。

---

## 七、常见问题

| 现象 | 原因 | 解决 |
|---|---|---|
| `打开 COM26 失败：OS error 22 信号灯超时` | 蓝牙链路没建立 | 脚本会自动重试 6 次；仍失败就关掉串口助手再试 |
| `打不开：Access is denied` | 端口被占用 | 关闭串口助手 / 其他串口程序 |
| `INFO 无应答` | 设备没跑 / 端口错 | 看屏幕有没有显示；用 `--scan` 重新找口 |
| `timeout (1/5) ...` 连续 5 次 | 蓝牙断开或波特率不符 | 检查模块 LED 是否双闪；确认模块是 38400 |
| `第 N 包失败` | 传输中断 | 重新 `send` 一次即可（旧槽不受影响） |
| `Bootloader 无应答或擦除失败` | 擦除超时 | 再试一次；不行就断电重来 |
| 升级后黑屏 | 新固件本身有问题 | `rollback` 回滚 |

---

## 八、一步到位速查

```powershell
cd "D:\stm32\F407 Hal\MCU_Design_BlueTooth_OTA_ZDT"

# 找口
python tools\ota_tool.py --scan

# 看状态
python tools\ota_tool.py --port COM26 info

# 交互（日常都用这个）
python tools\ota_tool.py --port COM26 shell

# 升级（A/B 自动选槽）
python tools\ota_tool.py --port COM26 send --bin-a MDK-ARM\App_A\app_a.bin --bin-b MDK-ARM\App_B\app_b.bin
```

### 典型工作流

```
1. Keil 改代码 → 编译 App_A 和 App_B（两个工程各按一次 F7）
2. 连蓝牙 → python tools\ota_tool.py --port COM26 shell
3. ota> info             确认当前在哪个槽
4. ota> send             （启动时带了 --bin-a/--bin-b 就会自动选槽）
5. 设备复位 → ota> info  确认切到另一个槽、generation +1
6. 如果有问题 → ota> rollback 回滚
```
