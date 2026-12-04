# A/B 双槽 OTA 说明

## 1. 分区

| 区域 | 地址 | 大小 | 说明 |
|---|---|---|---|
| Bootloader | `0x08000000` | 32KB | 只校验 + 跳转，**从不写 Flash** |
| Slot A | `0x08008000` | 96KB | 头部 128B + 镜像 |
| Slot B | `0x08020000` | 128KB | 头部 128B + 镜像 |
| 预留 | `0x08040000` | 256KB | 空闲 |

镜像头（128B）：`magic / version / length / crc32 / generation / slot_id`
App 代码从 `槽基址 + 0x80` 开始（128 字节对齐，满足 VTOR 要求）。

## 2. 三个产物

| 工程 | 输出 |
|---|---|
| `Bootloader/MDK-ARM/Bootloader.uvprojx` | `Boot/boot.bin`（约 1.9KB） |
| `MDK-ARM/App_A.uvprojx` | `App_A/app_a.bin`（链接 `0x08008080`） |
| `MDK-ARM/App_B.uvprojx` | `App_B/app_b.bin`（链接 `0x08020080`） |

每次改完代码 **A、B 两个工程都要各编译一次**（源码相同，只有链接地址和 `VECT_TAB_OFFSET` 不同）。

## 3. 第一次烧录（只需一次）

1. 打开 `Bootloader/MDK-ARM/Bootloader.uvprojx` → 编译 → **Download**（ST-Link，烧到 `0x08000000`）
2. 打开 `MDK-ARM/App_A.uvprojx` → 编译 → **Download**（烧到 `0x08008080`）
3. 上电：Bootloader 发现 A 槽没有镜像头，但向量表正常 → 跳过去
4. App 首次运行自动调用 `Ota_ProvisionSelf()` 补写 A 槽镜像头（gen=1）
5. 之后再上电就按正常 A/B 流程走

## 4. 升级

```bash
pip install pyserial
python tools/ota_tool.py --list                    # 找到蓝牙串口
python tools/ota_tool.py --port COM5 info          # 看当前在哪个槽、gen 多少
python tools/ota_tool.py --port COM5 send MDK-ARM\App_B\app_b.bin --version 2
```

要点：

- 设备当前在 A → 脚本自动写 B；在 B → 自动写 A（`START` 会返回目标槽）
- 每包 128 字节，逐包 ACK，超时重传 3 次
- 完成后设备复位，Bootloader 选 generation 大的槽启动
- 38400 波特率下 33KB 大约 20~30 秒

## 5. 失败会怎样

| 失败点 | 结果 |
|---|---|
| 传输中断 / 超时 | 目标槽没有 magic，Bootloader 继续用旧槽 |
| CRC 不符 | 同上，**旧固件不受影响** |
| 写入中途掉电 | 同上 |
| 新固件启动即崩 | Bootloader 会一直跳新槽（当前**没有**自动回滚，需要手动重新 OTA） |

## 6. 注意

- bin 必须小于槽容量：A 槽 95.8KB、B 槽 127.8KB
- `--version` 只是显示用，选槽靠 `generation`（每次升级 +1）
- 两个 App 工程的 `VECT_TAB_OFFSET` 通过 Keil 宏定义区分：
  `0x8080`（A）/ `0x20080`（B），不要手改源码
- 机械/控制代码改完后，记得**同时**重编 App_A 和 App_B
