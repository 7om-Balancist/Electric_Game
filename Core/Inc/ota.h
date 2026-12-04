#ifndef OTA_H
#define OTA_H

#include <stdbool.h>
#include <stdint.h>

/*
 * ota.h —— 通过蓝牙串口（USART3）升级的 A/B 双槽在线升级模块。
 *
 * 帧格式（全部小端）：
 *
 *   A5 5A | cmd(1) | seq(1) | len(2) | payload(len) | crc16(2)
 *
 *   crc16 覆盖 cmd..payload（从下标 2 到 5+len），CRC-16/CCITT-FALSE。
 *
 * 命令：
 *   0x01 START  : 进入 OTA，擦除非活动槽；回 ACK，payload=[目标槽ID]
 *   0x02 DATA   : 写一包数据（≤128 字节，4 字节对齐）；回 ACK seq
 *   0x03 FINISH : payload=[len u32][crc u32][version u32]
 *                 校验通过后写镜像头并复位
 *   0x04 ABORT  : 放弃本次升级
 *   0x05 INFO   : 查询当前槽位/代数/版本
 *
 * ACK 帧：cmd = 0x80 | 原cmd，payload = [seq] 或 [seq][错误码]
 */

void Ota_Init(void);
/*
 * 第一次用 ST-Link 烧"裸 App"（没有镜像头）时，由 App 自己算出
 * 长度和 CRC32 并补写镜像头，避免还要额外的烧录工具。
 */
void Ota_ProvisionSelf(void);
void Ota_OnRxEvent(uint16_t size);   /* USART3 空闲中断：一次交上来 N 个字节 */
void Ota_ReArm(void);
void Ota_Poll(void);       /* 主循环调用：解析缓冲、执行动作 */
bool Ota_IsActive(void);   /* 处于升级模式时主循环应停止控制 */

/* ---- 给屏幕显示用 ---- */
char Ota_SlotChar(void);        /* 当前运行槽 'A' / 'B' */
char Ota_TargetChar(void);      /* 正在写入的目标槽 */
uint32_t Ota_Generation(void);  /* 当前槽的 generation */
uint32_t Ota_Written(void);     /* 本次升级已写入字节数 */
bool Ota_TargetOverridden(void);
uint32_t Ota_RxCount(void);     /* 蓝牙收到的字节总数（调试用） */
uint32_t Ota_EventCount(void);  /* 空闲中断回调次数（调试用） */
uint32_t Ota_RxState(void);     /* HAL 接收状态：32=BUSY_RX 已挂上，0=未挂上 */

#endif /* OTA_H */
