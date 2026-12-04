#ifndef SLOT_LAYOUT_H
#define SLOT_LAYOUT_H

/*
 * slot_layout.h —— A/B 双槽 OTA 的 Flash 布局与镜像头定义。
 *
 * 这个文件必须**同时**被两个工程使用，内容必须完全一致：
 *   - Bootloader : 读头、校验、选槽、跳转、写目标槽
 *   - App        : 上报自己所在槽、触发升级/回滚
 *
 * F407VE 512KB，扇区大小不均，布局按扇区边界切：
 *
 *   0x08000000  S0+S1    32KB   Bootloader
 *   0x08008000  S2+S3+S4 96KB   Slot A（S2 16K + S3 16K + S4 64K）
 *   0x08020000  S5      128KB   Slot B
 *   0x08040000  S6+S7   256KB   预留
 *
 * 每个槽开头 128 字节是镜像头，App 代码从 槽基址+128 开始（128 字节对齐，
 * 满足 Cortex-M4 向量表对齐要求）。
 */

#include <stdint.h>

#define SLOT_HDR_SIZE       128u
#define SLOT_MAGIC          0x4F544142u   /* 'O''T''A''B' */

#define SLOT_A_BASE         0x08008000u
#define SLOT_A_SIZE         (96u * 1024u)
#define SLOT_A_IMAGE        (SLOT_A_BASE + SLOT_HDR_SIZE)   /* 0x08008080 */
#define SLOT_A_CAP          (SLOT_A_SIZE - SLOT_HDR_SIZE)   /* 98176 B */

#define SLOT_B_BASE         0x08020000u
#define SLOT_B_SIZE         (128u * 1024u)
#define SLOT_B_IMAGE        (SLOT_B_BASE + SLOT_HDR_SIZE)   /* 0x08020080 */
#define SLOT_B_CAP          (SLOT_B_SIZE - SLOT_HDR_SIZE)   /* 131072 B */

#define SLOT_ID_A           0xA1u
#define SLOT_ID_B           0xB1u

/* 标志字节：Flash 只能把 1 写成 0，所以用 0xFF 表示"未设置" */
#define SLOT_FLAG_CLEAR     0xFFu   /* 擦除态：未确认 / 未作废 */
#define SLOT_FLAG_SET       0x00u   /* 已确认 / 已作废 */

typedef struct {
    uint32_t magic;          /* 0x00 SLOT_MAGIC 表示这个槽内容有效 */
    uint32_t version;        /* 0x04 版本号，仅用于显示 */
    uint32_t length;         /* 0x08 镜像字节数 */
    uint32_t crc32;          /* 0x0C 镜像的 CRC-32（zlib 一致） */
    uint32_t generation;     /* 0x10 每升级一次 +1，Bootloader 用它选槽 */
    uint8_t  slot_id;        /* 0x14 SLOT_ID_A / SLOT_ID_B */
    uint8_t  confirmed;      /* 0x15 0xFF 未确认，0x00 App 跑稳后确认 */
    uint8_t  invalid;        /* 0x16 0xFF 可用，0x00 回滚时作废 */
    uint8_t  rsv;            /* 0x17 */
    uint32_t pad[26];        /* 0x18 ~ 0x7F，凑满 128 字节 */
} SlotHeader_t;

#endif /* SLOT_LAYOUT_H */
