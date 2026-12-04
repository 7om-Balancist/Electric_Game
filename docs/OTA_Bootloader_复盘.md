# OTA / Bootloader 学习复盘

> 项目：STM32F407 + HC-05 蓝牙 OTA（单槽 Bootloader）
> 记录时间：2026-12-03
> 内容：知识要点 + 本次踩过的所有坑

---

## 目录

- [零、工程现状速查](#零工程现状速查)
- [一、为什么需要 Bootloader](#一为什么需要-bootloader)
- [二、Flash 分区](#二flash-分区stm32f407ve512kb)
- [三、跳转的三件套](#三跳转的三件套最容易踩坑)
- [四、向量表重定位的坑](#四向量表重定位的坑这次的主要黑屏原因)
- [五、镜像头与掉电安全](#五镜像头与掉电安全)
- [六、单槽 vs A/B 双槽](#六单槽-vs-ab-双槽)
- [七、固件传输与协议](#七固件传输与协议)
- [八、pyserial 基础](#八pyserial-基础)
- [九、Windows 蓝牙虚拟串口](#九windows-蓝牙虚拟串口)
- [十、Python 脚本的健壮性](#十python-脚本的健壮性)
- [十一、Bug 清单](#十一bug-清单按类型)
- [十二、值得记住的经验](#十二值得记住的经验)

---

## 零、工程现状速查

### 分区

| 区域 | 地址 | 大小 | 说明 |
|---|---|---|---|
| Bootloader | `0x08000000` | 32KB | Keil 工程 `Bootloader2` |
| 镜像头 | `0x08008000` | 128B | magic/version/length/crc32/generation |
| App | `0x08008080` | 95.8KB | 链接地址，`VECT_TAB_OFFSET=0x8080` |

### 三个工程

| 工程 | 产物 | 地址 |
|---|---|---|
| `Bootloader2.uvprojx` | `Boot2\boot2.bin`（约 22KB） | `0x08000000` |
| `App_A.uvprojx` | `App_A\app_a.bin`（约 33KB） | `0x08008080` |
| `App_B.uvprojx` | `App_B\app_b.bin` | `0x08020080`（A/B 预留，暂未使用） |

### 升级流程

```
PC ──蓝牙──> App（收到 START 帧）──写 RAM 标记──> NVIC_SystemReset
                                                        │
                        Bootloader 启动 ──看到标记──> 擦除 App 区
                                                        │
                        PC 发固件包（128B/包，逐包 ACK）│
                                                        ▼
                        CRC 校验通过 ──写镜像头──> 复位 ──> 跳新 App
```

### 常用命令

```powershell
# 找串口（HC-05 的"传出"端口）
python tools\ota_tool.py --list

# 交互模式（推荐，串口只开一次）
python tools\ota_tool.py --port COM26 shell
ota> info
ota> send MDK-ARM\App_A\app_a.bin
ota> quit

# 单次操作
python tools\ota_tool.py --port COM26 info
python tools\ota_tool.py --port COM26 send MDK-ARM\App_A\app_a.bin --version 2
```

### 蓝牙控制台命令（App 运行时，串口助手文本模式）

| 发送 | 回复 |
|---|---|
| `ping` | `PONG` |
| `info` | `BT-OK slot=A gen=N ver=M` |
| `stat` | `ST=RUN P=Q5 F=0 X=162 T=160 E=2 A=45ms R=4 N=1` |
| `pos` | `X= V= E= A=ms` |
| `start` / `stop` | `START OK` / `STOP OK` |
| `reset` | `RESET OK` |
| `tz 200` / `tz off` | 改目标点 / 交还相机 |
| `reboot` | 复位 |
| `help` | 命令列表 |

---

## 一、为什么需要 Bootloader

1. **Bootloader 是上电后第一段运行的代码**，它决定"跳到哪里执行"，所以有权限改写 App 区
2. OTA 的本质：让设备自己把自己的 Flash 改掉，然后复位跑新代码
3. 升级数据必须有"搬运工"，两种分工：
   - App 收数据写暂存区，Bootloader 只搬运（最初方案）
   - **Bootloader 收数据直接写 App 区**（最终方案，App 只负责"举手"）
4. Bootloader 越小越安全——它不参与升级，就不会被升级搞坏
5. Bootloader 一旦损坏，只能靠 SWD（ST-Link）救砖

---

## 二、Flash 分区（STM32F407VE，512KB）

6. F4 的扇区**大小不均匀**，必须按扇区边界切：

   | 扇区 | 地址 | 大小 |
   |---|---|---|
   | S0/S1 | 0x08000000 | 16K + 16K |
   | S2/S3 | 0x08008000 | 16K + 16K |
   | S4 | 0x08010000 | 64K |
   | S5 | 0x08020000 | 128K |
   | S6/S7 | 0x08040000 | 128K + 128K |

7. 本工程分区：Boot 32KB / 镜像头 128B / App 起于 `0x08008080`
8. App 可用 **95.8KB**（96KB - 128B），实际用了 33KB
9. 擦除以**扇区**为单位，写入以**字(4B)/半字/字节**为单位，擦除比写入慢得多
10. F4 擦一个 64KB 扇区要几百毫秒~1 秒，96KB 三个扇区 1~2 秒

---

## 三、跳转的三件套（最容易踩坑）

11. ```c
    __disable_irq();
    SCB->VTOR = 目标地址;     // ① 向量表重定位
    __set_MSP(栈顶);          // ② 设置栈指针
    __enable_irq();           // ③ 重新开中断 ← 最容易被忘
    ((void(*)(void))复位地址)();
    ```

12. **漏了 ③ 会怎样**：PRIMASK 保持 1，App 里 SysTick 不中断 → `HAL_GetTick()` 不增加 → 第一个 `HAL_Delay()` 死等 → 黑屏，但 PC 看起来"在跑"

13. `__set_MSP()` 必须在跳转前设成**目标固件向量表的第 0 个字**（栈顶）

14. VTOR 的低 7 位是保留的 → **向量表必须 128 字节对齐**（`0x08008080` ✓，`0x08008040` ✗）

15. 跳转前要校验：SP 落在 RAM 范围内、PC 落在目标区范围内

---

## 四、向量表重定位的坑（这次的主要黑屏原因）

16. `system_stm32f4xx.c` 里这段被条件编译包着：

    ```c
    #if defined(USER_VECT_TAB_ADDRESS)
      SCB->VTOR = VECT_TAB_BASE_ADDRESS | VECT_TAB_OFFSET;
    #endif
    ```

17. **只定义 `VECT_TAB_OFFSET` 是没用的**，必须同时定义 `USER_VECT_TAB_ADDRESS`

18. 验证方法：反汇编看 `SystemInit` 里有没有 `STR ... [0xE000ED08]`（VTOR 寄存器地址）

19. 踩坑过程：App 链接在 `0x08000000` 却带着 `VECT_TAB_OFFSET=0x8080` → 既覆盖了 Bootloader，又让向量表指向空区 → 必黑屏

---

## 五、镜像头与掉电安全

20. 头部结构：`magic(4) version(4) length(4) crc32(4) generation(4) slot_id(1)`

21. **magic 最后写**——中途掉电时 magic 无效，Bootloader 就知道这个镜像不完整

22. `generation` 每次升级 +1，A/B 双槽时用它选"最新的有效槽"

23. CRC32 用标准 zlib 算法（poly `0xEDB88320`），C 端和 Python 端能对上

24. 每次上电校验 CRC 可以发现 Flash 位翻转

25. **但校验不能太严**：用 Keil 重烧 App 后旧头对不上新固件，会误判 → 改成"只提示不阻止"

---

## 六、单槽 vs A/B 双槽

26. 单槽：只有一个 App 区，升级时先擦后写 → **中途断电就只剩 Bootloader**（不死，但要重发）

27. A/B 双槽：两个槽交替写，旧固件永远完好 → 真正可回滚，但要**两份 bin**（不同链接地址）

28. 为什么必须要两份 bin：**Cortex-M4 没有 MMU**，代码里的绝对地址无法重定位

29. 回滚的三种实现：
    - A/B 切换（最干净）
    - 单槽 + 备份 + 看门狗（一个 bin，逻辑绕）
    - 不实现（靠 CRC 防止启动坏镜像）

---

## 七、固件传输与协议

30. 帧格式：`A5 5A | cmd | seq | len(2) | payload | crc16(2)`

31. **CRC16 防瞬时干扰，CRC32 防整包错误**，两者用途不同

32. 序号 `seq` 用来检测丢包/乱序，上位机靠它匹配 ACK

33. 128 字节一包是经验值：太大不利于重传，太小协议开销高

34. 38400 波特率 ≈ 3.8KB/s，33KB 固件理论 9 秒，带 ACK 实际 12~15 秒

35. 4 字节对齐：Flash 按字写，所以 payload 长度必须是 4 的倍数，尾部用 0xFF 补齐

36. 裸文件方案（串口助手发文件）没有长度/结束标记，只能靠**静默超时**判定结束

---

## 八、pyserial 基础

37. `pip install pyserial`，导入名是 `import serial`（不是 pyserial）

38. `serial.Serial(port, baud, timeout=..., write_timeout=...)`
    - `timeout`：**读超时**（秒），`None` 是永远阻塞，`0` 是非阻塞
    - `write_timeout`：写超时，不设的话写满缓冲会永久阻塞

39. `ser.read(n)` 读**最多** n 字节，可能返回更少（超时就返回空）

40. `ser.read(1)` + 自己维护缓冲区，是解析帧最稳的方式

41. `ser.flush()` 是**等待发送完成**，不是清缓冲（清缓冲是 `reset_input_buffer`）

42. 串口在 Windows 是**独占**的——一个程序打开，另一个就打不开

---

## 九、Windows 蓝牙虚拟串口

43. HC-05 是 **SPP（串口透传）** 协议，配对后 Windows 分配虚拟 COM 口

44. 每台设备会分配**两个**口："传出"（PC 主动连）和"传入"
    - 用**传出**那个；选错方向收不到数据

45. 蓝牙 COM 口第一次打开要**建立无线链路**，2~5 秒，期间容易抛 `OS error 22 信号灯超时`

46. 解决方法：**重试**（本工程做了 6 次 × 1.5 秒）

47. PC 端的**波特率设置对 SPP 不起作用**——真正要对齐的是"模块↔MCU"的 UART 波特率

48. HC-05 出厂默认 **9600**，二手模块可能被改过（遇到过 38400 和 9600 混用）

49. 模块 LED：快闪 = 未连接，双闪 = 已连接；**只配对不等于已连接**

---

## 十、Python 脚本的健壮性

50. 串口参数解析要容错：短应答、超长应答都不能崩

51. 每次 `open()` 都可能失败 → 用 `try/except` + 重试循环

52. `KeyboardInterrupt`（Ctrl+C）要捕获，否则串口不释放

53. **不要在类定义中间插入顶层函数**——这会把后面的方法变成嵌套函数

54. 长任务（擦除 1~2 秒）要给足超时，不要把 ACK 超时设成 2 秒

---

## 十一、Bug 清单（按类型）

### A. 配置类

| # | Bug | 现象 | 根因 | 修法 |
|---|---|---|---|---|
| A1 | App 的 IROM 改回 `0x08000000`，但 `VECT_TAB_OFFSET=0x8080` 还在 | 黑屏 | 覆盖 Bootloader + 向量表错位 | IROM 改回 `0x8008080` |
| A2 | 只定义 `VECT_TAB_OFFSET` | VTOR 没设置 | 少了 `USER_VECT_TAB_ADDRESS` 宏 | 两个宏都加 |
| A3 | 改了 `<IROM>` 但没改 `<OCR_RVCT4>` | 链接地址没变 | Keil 实际用 OCR_RVCT4 | 两处都改 |
| A4 | 烧写用了 Erase Full Chip | Bootloader 被擦 | 擦除方式选错 | 用 Erase Sectors |
| A5 | 按 F8（Download）没按 F7（Build） | 烧进去的是旧固件 | Keil 的 Download 不自动编译 | 先 F7 再 F8 |
| A6 | UART 引脚配错（PC10/11 vs PD8/9 vs PB10/11） | 收不到数据 | 固件和接线不在同一组脚 | 加宏切换 + 对齐接线 |

### B. Bootloader 逻辑类

| # | Bug | 现象 | 根因 | 修法 |
|---|---|---|---|---|
| B1 | 跳转前 `__disable_irq()` 后没 `__enable_irq()` | App 黑屏、HAL_Delay 死等 | PRIMASK 带进了 App | 跳转前 `__enable_irq()` |
| B2 | 手写裸机 Bootloader（自拼 startup/scatter） | PC=0，查不出 | 启动链是自己拼的 | 改用 CubeMX/HAL 工程骨架 |
| B3 | Bootloader 没写镜像头 | `info` 返回 `0xFFFFFFFF` | 只 ACK + 复位 | FINISH 时写头 |
| B4 | CRC 校验太严 | Keil 重烧后 Bootloader 拒绝启动 | 旧头对不上新固件 | 只提示不阻止 |

### C. 串口接收类（最耗时的一段）

| # | Bug | 现象 | 根因 | 修法 |
|---|---|---|---|---|
| C1 | 用 `ReceiveToIdle_DMA` 依赖 IDLE 中断 | `S=34(BUSY_RX)` 但 `N=0`，永远收不到 | IDLE 中断没触发 | 改**循环 DMA + 主循环轮询 NDTR** |
| C2 | 逐字节 `Receive_IT`，回调里阻塞发送 | 偶尔丢字节、之后永久收不到 | 回显时压住 RXNE → ORE 溢出 → HAL 停收 | 整块接收 + 错误回调里 Abort 重挂 |
| C3 | `HAL_UART_Receive_IT` 失败后不管 | 状态卡 BUSY | 没检查返回值 | Abort 后重挂 |
| C4 | 命令靠换行触发 | 手机 App 不发换行 → 只回显不回复 | 解析条件太窄 | 加**静默 50ms 判行** |
| C5 | 每字节回显 | 回复被淹没 | 调试用代码没收敛 | 去掉回显 |
| C6 | 收到字节就续期信标 | 每条命令后跟 5 秒信标 | 调试用代码没收敛 | 信标只在开机发 5 秒 |

### D. 控制逻辑类

| # | Bug | 现象 | 根因 | 修法 |
|---|---|---|---|---|
| D1 | 视觉丢失就进 FAULT 停机 | 球一丢就停、蓝牙像"断了" | 故障状态执行 STOP/DISABLE | 视觉丢失不停机，保持上一条命令 |
| D2 | 边缘/超速也进 FAULT | 球跑偏就停 | `motion_is_safe()` 里锁存故障 | 改成"这一拍不更新目标" |
| D3 | 启动要求"当前有球" | 球不在目标点就起不来 | `Start()` 条件太严 | 只要有链路就允许启动 |

### E. Python 工具类

| # | Bug | 现象 | 根因 | 修法 |
|---|---|---|---|---|
| E1 | `open_link` 插进类中间 | `'Link' object has no attribute 'request'` | 后面的方法变成了嵌套函数 | 重写整个文件 |
| E2 | `info` 要求 10 字节应答 | Bootloader 应答被判失败 → `send` 直接退出 | 协议版本不一致 | 兼容短应答 |
| E3 | 端口每次重开 | `OS error 22 信号灯超时` | 进程退出即关闭，蓝牙要重建链路 | 重试 + 交互 shell 模式 |
| E4 | 串口助手占用端口 | Python 打不开 | Windows COM 独占 | 先关助手 |

---

## 十二、值得记住的经验

55. **改动之前先备份**，调参调崩了能退回去

56. **先证明"硬件通"再查软件**：自回环、信标、电平探针，都是把问题二分的手段

57. **让设备自己报告状态**：OLED 上显示 `R/N/S/P` 比猜快 10 倍

58. **调试代码要能收敛**：回显、信标这类东西确认完就该删

59. **配置类 bug 最难查**：编译器不报错、代码逻辑正确，但地址/宏/引脚错一位就全盘皆输

---

## 附：调试探针速查（本工程实现过）

| 探针 | 实现 | 用途 |
|---|---|---|
| 开机信标 | 上电 5 秒，每 200ms 发 `A5 5A 01 FF` | 验证 MCU→模块→PC 发送链 |
| 收字节计数 `R` | OLED p0 右侧 | 判断 RX 有没有数据进来 |
| 轮询批次 `N` | OLED p7 右侧 | 判断轮询/中断是否在触发 |
| HAL 状态 `S` | OLED p7 右侧（34=BUSY_RX） | 判断接收是否挂上 |
| 引脚电平 `P` | OLED p0 右侧（PC11 电平） | 判断 RX 脚是否被驱动 |
| RAM 标记 | `0x2001FFE0 = 0x4F544121` | App → Bootloader 传递"请升级" |
