#include "ota.h"

#include "main.h"
#include "usart.h"
#include "ball_stepper_control.h"
#include "slot_layout.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* 帧: A5 5A | cmd | seq | len(2) | payload | crc16(2) */
#define OTA_CMD_START    0x01u
#define OTA_CMD_DATA     0x02u
#define OTA_CMD_FINISH   0x03u
#define OTA_CMD_ABORT    0x04u
#define OTA_CMD_INFO     0x05u

#define OTA_ACK_FLAG     0x80u
#define OTA_DATA_MAX     128u
#define OTA_RX_MAX       200u

static uint8_t  s_rx[OTA_RX_MAX];
static uint16_t s_rx_len;
static uint8_t  s_chunk[256];   /* DMA 循环接收缓冲 */
static uint16_t s_dma_pos;      /* 已处理到的位置 */
static void bt_start_dma(void);
static volatile uint8_t s_rearm_req;   /* 中断只置标记，重挂由主循环做 */
static bool     s_tz_override;   /* tz 命令覆盖相机目标 */
static volatile uint32_t s_bt_rx_count;
static volatile uint32_t s_bt_event_count;static uint32_t s_bt_beacon_until;
static uint32_t s_bt_beacon_ms;

static bool     s_active;
static uint32_t s_tgt_base;
static uint32_t s_tgt_image;
static uint32_t s_tgt_cap;
static uint32_t s_written;
static uint32_t s_crc_running;
static uint16_t s_expect_seq;

static uint32_t s_crc32_tab[256];

/* Keil/armlink 自动生成的链接器符号：ER_IROM1 区域结束地址。
 * 用它算出本镜像的长度，供第一次烧录时自己补写镜像头。 */
extern uint32_t Image$$ER_IROM1$$Limit;

static uint16_t crc16_ccitt(const uint8_t *d, uint16_t n)
{
    uint16_t crc = 0xFFFFu;
    uint16_t i;
    uint8_t b;

    for (i = 0u; i < n; i++) {
        crc ^= (uint16_t)d[i] << 8;
        for (b = 0u; b < 8u; b++) {
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u)
                                  : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static void crc32_init(void)
{
    uint32_t i;
    uint32_t j;
    uint32_t c;

    for (i = 0u; i < 256u; i++) {
        c = i;
        for (j = 0u; j < 8u; j++) {
            c = (c & 1u) ? ((c >> 1) ^ 0xEDB88320u) : (c >> 1);
        }
        s_crc32_tab[i] = c;
    }
}

static uint32_t crc32_update(uint32_t crc, const uint8_t *p, uint32_t n)
{
    while (n-- > 0u) {
        crc = (crc >> 8) ^ s_crc32_tab[(crc ^ *p) & 0xFFu];
        p++;
    }
    return crc;
}

static uint32_t vtor_base(void)
{
    return SCB->VTOR & 0xFFFFFE00u;   /* 128 字节对齐后的基址 */
}

/* 当前运行在哪个槽：A / B
 * 注意 VTOR = 槽基址 + 0x80，掩到 512 字节后正好等于 SLOT_x_BASE。 */
static void own_slot(uint32_t *base, uint32_t *image, uint32_t *cap, uint8_t *id)
{
    if (vtor_base() == SLOT_A_BASE) {
        *base = SLOT_A_BASE;
        *image = SLOT_A_IMAGE;
        *cap = SLOT_A_CAP;
        *id = SLOT_ID_A;
    } else {
        *base = SLOT_B_BASE;
        *image = SLOT_B_IMAGE;
        *cap = SLOT_B_CAP;
        *id = SLOT_ID_B;
    }
}

static void tx_frame(uint8_t cmd, uint8_t seq, const uint8_t *pl, uint16_t len)
{
    uint8_t out[8u + OTA_DATA_MAX];
    uint16_t n = 0u;
    uint16_t crc;

    out[n++] = 0xA5u;
    out[n++] = 0x5Au;
    out[n++] = cmd;
    out[n++] = seq;
    out[n++] = (uint8_t)(len & 0xFFu);
    out[n++] = (uint8_t)((len >> 8) & 0xFFu);
    if ((pl != NULL) && (len > 0u)) {
        memcpy(&out[n], pl, len);
        n = (uint16_t)(n + len);
    }
    crc = crc16_ccitt(&out[2], (uint16_t)(n - 2u));
    out[n++] = (uint8_t)(crc & 0xFFu);
    out[n++] = (uint8_t)((crc >> 8) & 0xFFu);

    (void)HAL_UART_Transmit(&huart4, out, n, 200u);
}

static void ack(uint8_t cmd, uint8_t seq, uint8_t err)
{
    uint8_t pl[1];

    pl[0] = err;
    tx_frame((uint8_t)(cmd | OTA_ACK_FLAG), seq, pl, 1u);
}

static void ack_start_ok(uint8_t seq, uint8_t slot_id)
{
    uint8_t pl[2];

    pl[0] = 0u;                 /* err = 0 */
    pl[1] = slot_id;            /* 本次写入的目标槽 */
    tx_frame((uint8_t)(OTA_CMD_START | OTA_ACK_FLAG), seq, pl, 2u);
}

static bool flash_erase_slot(uint32_t base)
{
    FLASH_EraseInitTypeDef init;
    uint32_t err = 0u;
    uint32_t sector;
    uint32_t nb;

    if (base == SLOT_A_BASE) {
        sector = FLASH_SECTOR_2;
        nb = 3u;                      /* S2+S3+S4 = 16+16+64KB */
    } else {
        sector = FLASH_SECTOR_5;
        nb = 1u;                      /* S5 = 128KB */
    }

    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR |
                           FLASH_FLAG_WRPERR | FLASH_FLAG_PGAERR |
                           FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
    init.TypeErase = FLASH_TYPEERASE_SECTORS;
    init.Sector = sector;
    init.NbSectors = nb;
    init.VoltageRange = FLASH_VOLTAGE_RANGE_3;
    if (HAL_FLASHEx_Erase(&init, &err) != HAL_OK) {
        HAL_FLASH_Lock();
        return false;
    }
    HAL_FLASH_Lock();
    return true;
}

static bool flash_write(uint32_t addr, const uint8_t *data, uint32_t len)
{
    uint32_t i;
    uint32_t word;

    HAL_FLASH_Unlock();
    for (i = 0u; i < len; i += 4u) {
        memcpy(&word, &data[i], 4u);
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr + i, word) != HAL_OK) {
            HAL_FLASH_Lock();
            return false;
        }
    }
    HAL_FLASH_Lock();
    return true;
}

static uint32_t own_generation(void)
{
    uint32_t base;
    uint32_t image;
    uint32_t cap;
    uint8_t id;
    const SlotHeader_t *h;

    own_slot(&base, &image, &cap, &id);
    h = (const SlotHeader_t *)base;
    if (h->magic == SLOT_MAGIC) {
        return h->generation;
    }
    return 0u;
}

static void session_reset(void)
{
    s_active = false;
    s_written = 0u;
    s_expect_seq = 0u;
    s_crc_running = 0xFFFFFFFFu;
}

static void handle_start(uint8_t seq)
{
    uint32_t own_base;
    uint32_t own_image;
    uint32_t own_cap;
    uint8_t own_id;

    /*
     * V2 方案：App 不再自己擦写 Flash，只写一个 RAM 标记然后复位，
     * 由 Bootloader 负责收固件和写 Flash（见 Bootloader2/Src/boot_main.c）。
     * 这个标记在复位后仍然保留（RAM 不掉电），所以能可靠地传给 Bootloader。
     *
     * 注意：own_slot() 这一步以前被 (void) 掉了，导致 own_id 是未初始化的
     * 局部变量；虽然编译器恰好放在寄存器里看着"能用"，但这是未定义行为，
     * 而且 s_tgt_base 会随机指向 A 或 B，OTA 目标槽也就不确定了。
     */
    own_slot(&own_base, &own_image, &own_cap, &own_id);
    (void)own_base;
    (void)own_image;
    (void)own_cap;

    /* 目标 = 另一个槽 */
    if (own_id == SLOT_ID_A) {
        s_tgt_base = SLOT_B_BASE;
        s_tgt_image = SLOT_B_IMAGE;
        s_tgt_cap = SLOT_B_CAP;
    } else {
        s_tgt_base = SLOT_A_BASE;
        s_tgt_image = SLOT_A_IMAGE;
        s_tgt_cap = SLOT_A_CAP;
    }

    ack_start_ok(seq, (uint8_t)((own_id == SLOT_ID_A) ? SLOT_ID_B : SLOT_ID_A));
    HAL_Delay(30u);
    *(volatile uint32_t *)0x2001FFE0u = 0x4F544121u;   /* "OTA!" 交给 Bootloader */
    NVIC_SystemReset();
}

static void handle_data(uint8_t seq, const uint8_t *pl, uint16_t len)
{
    if (!s_active) {
        ack(OTA_CMD_DATA, seq, 3u);
        return;
    }
    if (seq != (uint8_t)s_expect_seq) {
        ack(OTA_CMD_DATA, seq, 4u);      /* 序号错，让上位机重发 */
        return;
    }
    if ((len == 0u) || (len > OTA_DATA_MAX) || ((len & 3u) != 0u)) {
        ack(OTA_CMD_DATA, seq, 5u);
        return;
    }
    if ((s_written + len) > s_tgt_cap) {
        ack(OTA_CMD_DATA, seq, 6u);
        session_reset();
        return;
    }
    if (!flash_write(s_tgt_image + s_written, pl, len)) {
        ack(OTA_CMD_DATA, seq, 7u);
        session_reset();
        return;
    }

    s_crc_running = crc32_update(s_crc_running, pl, len);
    s_written += len;
    s_expect_seq++;
    ack(OTA_CMD_DATA, seq, 0u);
}

static void handle_finish(uint8_t seq, const uint8_t *pl, uint16_t len)
{
    uint32_t req_len;
    uint32_t req_crc;
    uint32_t req_ver;
    uint32_t crc;
    SlotHeader_t h;
    uint32_t i;

    if ((!s_active) || (len != 12u)) {
        ack(OTA_CMD_FINISH, seq, 3u);
        return;
    }

    memcpy(&req_len, &pl[0], 4u);
    memcpy(&req_crc, &pl[4], 4u);
    memcpy(&req_ver, &pl[8], 4u);
    crc = s_crc_running ^ 0xFFFFFFFFu;

    if ((req_len != s_written) || (req_crc != crc)) {
        ack(OTA_CMD_FINISH, seq, 8u);    /* 长度或 CRC 不符 */
        session_reset();
        return;
    }

    /* 写镜像头：magic 最后写，保证中途掉电时该槽仍然"无效" */
    memset(&h, 0, sizeof(h));
    h.version = req_ver;
    h.length = req_len;
    h.crc32 = crc;
    h.generation = own_generation() + 1u;
    h.slot_id = (s_tgt_base == SLOT_A_BASE) ? SLOT_ID_A : SLOT_ID_B;

    HAL_FLASH_Unlock();
    for (i = 4u; i < sizeof(h); i += 4u) {
        uint32_t w;
        memcpy(&w, ((const uint8_t *)&h) + i, 4u);
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, s_tgt_base + i, w) != HAL_OK) {
            HAL_FLASH_Lock();
            ack(OTA_CMD_FINISH, seq, 9u);
            session_reset();
            return;
        }
    }
    {
        uint32_t w = SLOT_MAGIC;
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, s_tgt_base, w) != HAL_OK) {
            HAL_FLASH_Lock();
            ack(OTA_CMD_FINISH, seq, 9u);
            session_reset();
            return;
        }
    }
    HAL_FLASH_Lock();

    ack(OTA_CMD_FINISH, seq, 0u);
    session_reset();

    /* 让 ACK 发完再复位 */
    HAL_Delay(20u);
    NVIC_SystemReset();
}

static void handle_info(uint8_t seq)
{
    uint32_t base;
    uint32_t image;
    uint32_t cap;
    uint8_t id;
    const SlotHeader_t *h;
    uint8_t pl[10];

    own_slot(&base, &image, &cap, &id);
    h = (const SlotHeader_t *)base;

    pl[0] = 0u;                                   /* err */
    pl[1] = id;
    if (h->magic != SLOT_MAGIC) {
        /*
         * 单槽方案没有镜像头（0x08008000 是擦除态 0xFF），
         * 这里不再原样回 0xFFFFFFFF，而是回 0，避免误以为出错。
         */
        pl[1] = (uint8_t)(id | 0x80u);            /* bit7 = 没有镜像头 */
        pl[2] = 0u; pl[3] = 0u; pl[4] = 0u; pl[5] = 0u;
        pl[6] = 0u; pl[7] = 0u; pl[8] = 0u; pl[9] = 0u;
    } else {
        memcpy(&pl[2], &h->generation, 4u);
        memcpy(&pl[6], &h->version, 4u);
    }
    tx_frame(OTA_CMD_INFO | OTA_ACK_FLAG, seq, pl, 10u);
}

static void dispatch_frame(uint8_t cmd, uint8_t seq,
                           const uint8_t *pl, uint16_t len)
{
    switch (cmd) {
    case OTA_CMD_START:  handle_start(seq); break;
    case OTA_CMD_DATA:   handle_data(seq, pl, len); break;
    case OTA_CMD_FINISH: handle_finish(seq, pl, len); break;
    case OTA_CMD_INFO:   handle_info(seq); break;
    case OTA_CMD_ABORT:  session_reset(); ack(OTA_CMD_ABORT, seq, 0u); break;
    default: break;
    }
}

/* 返回 true 表示消费掉一帧完整数据（用于切换"帧模式/文本模式"） */
static bool feed(uint8_t b)
{
    uint16_t len;
    uint16_t crc_rx;
    uint16_t crc_calc;

    if (s_rx_len >= OTA_RX_MAX) {
        s_rx_len = 0u;
    }
    s_rx[s_rx_len++] = b;

    /* 找帧头 */
    while ((s_rx_len >= 2u) &&
           !((s_rx[0] == 0xA5u) && (s_rx[1] == 0x5Au))) {
        memmove(&s_rx[0], &s_rx[1], (size_t)(s_rx_len - 1u));
        s_rx_len--;
    }

    if (s_rx_len < 6u) {
        return false;
    }
    len = (uint16_t)s_rx[4] | ((uint16_t)s_rx[5] << 8);
    if ((len > OTA_DATA_MAX) || (len > (OTA_RX_MAX - 8u))) {
        /* 长度字段明显是垃圾：丢掉帧头的第一个字节，重新同步 */
        memmove(&s_rx[0], &s_rx[1], (size_t)(s_rx_len - 1u));
        s_rx_len--;
        return false;
    }
    if (s_rx_len < (uint16_t)(6u + len + 2u)) {
        return false;
    }

    crc_rx = (uint16_t)s_rx[6u + len] | ((uint16_t)s_rx[7u + len] << 8);
    crc_calc = crc16_ccitt(&s_rx[2], (uint16_t)(4u + len));
    if (crc_rx == crc_calc) {
        uint8_t cmd = s_rx[2];
        uint8_t seq = s_rx[3];
        uint8_t pl[OTA_DATA_MAX];

        /*
         * 先把载荷拷出来再清 s_rx_len：dispatch_frame() 里面的 handle_data()
         * 会把载荷拿去写 Flash，拷一份之后这条路径就完全不依赖接收缓冲了，
         * 后面再改接收逻辑也不用担心别名。
         */
        if (len > 0u) {
            memcpy(pl, &s_rx[6], len);
        }
        s_rx_len = 0u;
        dispatch_frame(cmd, seq, pl, len);
        return true;
    }
    /* CRC 错：丢掉一个字节继续找帧头 */
    memmove(&s_rx[0], &s_rx[1], (size_t)(s_rx_len - 1u));
    s_rx_len--;
    return false;
}

void Ota_ProvisionSelf(void)
{
    uint32_t base;
    uint32_t image;
    uint32_t cap;
    uint8_t id;
    const SlotHeader_t *h;
    uint32_t end;
    uint32_t len;
    uint32_t crc;
    SlotHeader_t nh;
    uint32_t i;

    /* 不是从 A/B 槽启动的（比如直接烧在 0x08000000 调试），不做补写 */
    if ((vtor_base() != SLOT_A_BASE) && (vtor_base() != SLOT_B_BASE)) {
        return;
    }

    own_slot(&base, &image, &cap, &id);
    h = (const SlotHeader_t *)base;

    if (h->magic == SLOT_MAGIC) {
        return;                       /* 已经有有效镜像头 */
    }
    if (*(const volatile uint32_t *)base != 0xFFFFFFFFu) {
        return;                       /* 头区不是空的，不在现场冒险写 */
    }

    end = (uint32_t)&Image$$ER_IROM1$$Limit;
    if ((end <= image) || ((end - image) > cap)) {
        return;
    }
    len = end - image;
    crc = crc32_update(0xFFFFFFFFu, (const uint8_t *)image, len) ^ 0xFFFFFFFFu;

    memset(&nh, 0, sizeof(nh));
    nh.version = 1u;
    nh.length = len;
    nh.crc32 = crc;
    nh.generation = 1u;
    nh.slot_id = id;

    HAL_FLASH_Unlock();
    for (i = 4u; i < sizeof(nh); i += 4u) {
        uint32_t w;
        memcpy(&w, ((const uint8_t *)&nh) + i, 4u);
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, base + i, w) != HAL_OK) {
            HAL_FLASH_Lock();
            return;
        }
    }
    /* magic 最后写：中途掉电时这个槽仍然无效 */
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, base, SLOT_MAGIC) != HAL_OK) {
        HAL_FLASH_Lock();
        return;
    }
    HAL_FLASH_Lock();
}

void Ota_Init(void)
{
    crc32_init();
    s_rx_len = 0u;
    session_reset();
    __HAL_UART_CLEAR_OREFLAG(&huart4);
    /*
     * 用 DMA 循环接收 + 主循环轮询，不再依赖空闲中断。
     * 只要 DMA 在搬运数据，Ota_Poll() 就一定能读到；
     * 也不存在"中断没触发就永远收不到"这种状态机问题。
     */
    bt_start_dma();

    /* 上电后 20 秒内，每 200ms 发一次 A5 5A 01 FF，
     * 不需要 PC 发任何数据就能验证"MCU -> 模块 -> PC"这条发送链。 */
    s_bt_beacon_until = HAL_GetTick() + 5000u;
    s_bt_beacon_ms = HAL_GetTick();
}

/* ================= 蓝牙链路自检 =================
 *
 * 两种用法：
 *
 * 1) 文本控制台（串口助手，文本模式，勾"发送新行"）
 *      ping   -> PONG
 *      info   -> BT-OK slot=A gen=0 ver=0
 *      help   -> 命令列表
 *      reboot -> REBOOT 后复位
 *      其它   -> ERR:unknown "xxx"
 *
 * 2) HEX 信标（推荐先用这个判断波特率）
 *      发任意一个字节（比如 55），设备立刻：
 *        a. 原样回显该字节
 *        b. 接下来 5 秒，每 200ms 发一次固定 4 字节：A5 5A 01 FF
 *      串口助手切 HEX 显示，看这 4 个字节是不是 A5 5A 01 FF：
 *        对  -> 链路和波特率都正常
 *        错  -> 波特率不匹配（把 usart.c 里的 BT_UART_BAUD 改成 9600 再试）
 *
 * 以 0xA5 开头的二进制帧仍然走 OTA 协议，两种模式自动切换。
 */
#define BT_MODE_IDLE   0u
#define BT_MODE_FRAME  2u

#define BT_BEACON_MS   5000u
#define BT_BEACON_PER  200u

static uint8_t  s_bt_mode;
static char     s_bt_line[48];
static uint8_t  s_bt_len;
static uint32_t s_bt_last_ms;

static void bt_send_str(const char *s)
{
    (void)HAL_UART_Transmit(&huart4, (uint8_t *)s, (uint16_t)strlen(s), 200u);
}

static void bt_cmd(const char *line)
{
    char buf[80];

    if (strcmp(line, "ping") == 0) {
        bt_send_str("PONG\r\n");
    } else if (strcmp(line, "info") == 0) {
        sprintf(buf, "BT-OK slot=%c gen=%lu ver=%lu\r\n",
                Ota_SlotChar(), (unsigned long)Ota_Generation(), 0ul);
        bt_send_str(buf);
    } else if (strcmp(line, "stat") == 0) {
        sprintf(buf, "ST=%s P=%s F=%d X=%d T=%d E=%d A=%lums R=%lu N=%lu\r\n",
                BallControl_GetStateName(),
                BallControl_GetProfileName(),
                (int)BallControl_GetFault(),
                (int)BallControl_GetBallX(),
                (int)BallControl_GetTargetX(),
                (int)(BallControl_GetBallX() - BallControl_GetTargetX()),
                (unsigned long)BallControl_GetSampleAgeMs(),
                (unsigned long)s_bt_rx_count,
                (unsigned long)s_bt_event_count);
        bt_send_str(buf);
    } else if (strcmp(line, "pos") == 0) {
        sprintf(buf, "X=%d V=%d E=%d A=%lums\r\n",
                (int)BallControl_GetBallX(),
                (int)BallControl_GetBallVelocity(),
                (int)(BallControl_GetBallX() - BallControl_GetTargetX()),
                (unsigned long)BallControl_GetSampleAgeMs());
        bt_send_str(buf);
    } else if (strcmp(line, "start") == 0) {
        bt_send_str(BallControl_Start(HAL_GetTick()) ? "START OK\r\n" : "START FAIL\r\n");
    } else if (strcmp(line, "stop") == 0) {
        BallControl_Stop(HAL_GetTick());
        bt_send_str("STOP OK\r\n");
    } else if (strcmp(line, "reset") == 0) {
        BallControl_ResetFault(HAL_GetTick());
        bt_send_str("RESET OK\r\n");
    } else if (strncmp(line, "tz ", 3) == 0) {
        if (strcmp(&line[3], "off") == 0) {
            s_tz_override = false;
            bt_send_str("TZ=camera\r\n");
        } else {
            int v = atoi(&line[3]);
            if ((v < 0) || (v > 319)) {
                bt_send_str("ERR:tz 0..319 | tz off\r\n");
            } else {
                s_tz_override = true;
                BallControl_SetTargetX((float)v);
                sprintf(buf, "TZ=%d (camera off)\r\n", v);
                bt_send_str(buf);
            }
        }
    } else if (strcmp(line, "help") == 0) {
        bt_send_str("ping|info|stat|pos|start|stop|reset|tz <n>|reboot|help\r\n");
    } else if (strcmp(line, "reboot") == 0) {
        bt_send_str("REBOOT\r\n");
        HAL_Delay(50u);
        NVIC_SystemReset();
    } else {
        sprintf(buf, "ERR:unknown \"%s\"\r\n", line);
        bt_send_str(buf);
    }
}

static void bt_rx_byte(uint8_t b)
{
    uint32_t now = HAL_GetTick();

    s_bt_rx_count++;      /* 屏幕上的 R<xx> 就是它，之前一直是 0 是因为没人加 */

    if ((s_bt_mode == BT_MODE_FRAME) && ((now - s_bt_last_ms) > 50u)) {
        /*
         * 帧没收完整就断了。这里必须把半帧扔掉：
         *
         * 旧版只是切回 IDLE，残留的 s_rx_len 还留着。下一个正常帧的
         * A5 5A 会被当成上一帧的载荷收进去，于是要连续错好几次才能重新同步，
         * 表现就是"扰动一下之后怎么发都不回"。
         *
         * 真正的丢字节原因多半是主循环被别的东西（以前是阻塞 I2C）拖慢，
         * 循环 DMA 缓冲被新数据覆盖。这里做兜底：只要断了就从头再来。
         */
        s_bt_mode = BT_MODE_IDLE;
        s_rx_len = 0u;
    }
    s_bt_last_ms = now;

    if (s_bt_mode == BT_MODE_IDLE) {
        if (b == 0xA5u) {
            s_bt_mode = BT_MODE_FRAME;
            (void)feed(b);
            return;
        }
        /* 不再回显：只解析命令并回复，避免把回复淹没 */

        if ((b == '\r') || (b == '\n')) {
            if (s_bt_len > 0u) {
                s_bt_line[s_bt_len] = 0;
                bt_cmd(s_bt_line);
                s_bt_len = 0u;
            }
            return;
        }
        if ((b >= 0x20u) && (b <= 0x7Eu) &&
            (s_bt_len < (sizeof(s_bt_line) - 1u))) {
            s_bt_line[s_bt_len++] = (char)b;
        }
        return;
    }

    if (s_bt_mode == BT_MODE_FRAME) {
        /* 帧模式里遇到超时 / 收满整帧，由 bt_rx_byte() 的入口逻辑统一处理 */
        if (feed(b)) {
            s_bt_mode = BT_MODE_IDLE;
        }
        return;
    }
}

/* 空闲中断回调：一次把整段数据交上来，逐字节喂给解析器，然后重新挂接收 */
void Ota_OnRxEvent(uint16_t size)
{
    uint16_t i;

    s_bt_event_count++;

    if ((size > 0u) && (size <= (uint16_t)sizeof(s_chunk))) {
        for (i = 0u; i < size; i++) {
            bt_rx_byte(s_chunk[i]);
        }
    }

    /*
     * 这里绝对不能再调 Ota_ReArm() / HAL_UART_AbortReceive()。
     *
     * Ota_Init() 用的是 HAL_UART_Receive_DMA() 的循环模式，
     * 正常情况下 HAL 根本不会进这个回调（循环 DMA 一圈接一圈自己转），
     * 一旦进来了，说明 HAL 已经把这一轮接收关掉，而 HAL_UART_AbortReceive()
     * 内部会 HAL_DMA_Abort() 并等 DMA 的 EN 位清零（最长 5ms 忙等）——
     * 这是中断上下文，会直接堵住 TIM6 控制节拍和 USART1 相机接收。
     *
     * 改成交给主循环去重挂：中断只置个标记就返回。
     */
    s_rearm_req = 1u;
}

/*
 * 重新挂接收。
 * UART4_RX 的 DMA 是 CIRCULAR，但 HAL 在空闲中断里会 Abort 掉这一轮传输，
 * 所以每次回调后必须重挂；重挂后缓冲区从头部重新开始，size 就是本轮收到的字节数。
 * 若 HAL 状态卡在 BUSY（溢出/帧错后常见），先 Abort 再挂，否则永远收不到。
 */
/* 启动/重启循环 DMA 接收（只能从主循环或初始化调用，不能从中断里调） */
static void bt_start_dma(void)
{
    (void)HAL_UART_AbortReceive(&huart4);
    __HAL_UART_CLEAR_OREFLAG(&huart4);
    s_dma_pos = 0u;
    (void)HAL_UART_Receive_DMA(&huart4, s_chunk, (uint16_t)sizeof(s_chunk));
}

void Ota_ReArm(void)
{
    /*
     * 只置标记。HAL_UART_AbortReceive() 里面有最长 5ms 的忙等，
     * 如果在 UART4 错误中断里直接调用，会把这 5ms 全堵在中断里，
     * 期间的 TIM6 控制节拍、USART1 相机帧全乱套。
     */
    s_rearm_req = 1u;
}

/* 主循环里执行真正的重挂 */
static void bt_service_rearm(void)
{
    if (s_rearm_req)
    {
        s_rearm_req = 0u;
        bt_start_dma();
    }
}

void Ota_Poll(void)
{
    static const uint8_t beacon[4] = {0xA5u, 0x5Au, 0x01u, 0xFFu};
    uint32_t now = HAL_GetTick();
    uint16_t pos;

    /* 中断里只置了标记，真正的重挂在这里做（AbortReceive 不能进中断） */
    bt_service_rearm();

    /*
     * 轮询 DMA 计数器拿新数据。
     * NDTR 从 sizeof(s_chunk) 递减到 0 再回卷，所以：
     *     已收到位置 = 缓冲区大小 - NDTR
     * 和上次处理的位置比较，差值就是新来的字节，逐个喂给解析器。
     * 完全不需要空闲中断，也就不存在"中断没触发就收不到"的问题。
     */
    if (huart4.hdmarx != NULL) {
        pos = (uint16_t)(sizeof(s_chunk) -
                         __HAL_DMA_GET_COUNTER(huart4.hdmarx));
        if (pos >= (uint16_t)sizeof(s_chunk)) {
            pos = 0u;
        }
        if (pos != s_dma_pos) {
            s_bt_event_count++;
            while (s_dma_pos != pos) {
                bt_rx_byte(s_chunk[s_dma_pos]);
                s_dma_pos++;
                if (s_dma_pos >= (uint16_t)sizeof(s_chunk)) {
                    s_dma_pos = 0u;
                }
            }
        }
    }

    /*
     * 行结束判定：除了 \r \n，再加一条"静默 50ms"。
     * 很多手机/串口工具发命令时不带换行，只按换行触发的话命令永远执行不到，
     * 现象就是"回显正常但没有任何回复"。
     */
    if ((s_bt_mode == BT_MODE_IDLE) && (s_bt_len > 0u) &&
        ((now - s_bt_last_ms) > 50u)) {
        s_bt_line[s_bt_len] = 0;
        bt_cmd(s_bt_line);
        s_bt_len = 0u;
    }

    if (s_bt_beacon_until == 0u) return;
    if ((int32_t)(now - s_bt_beacon_until) > 0) {
        s_bt_beacon_until = 0u;
        return;
    }
    if ((now - s_bt_beacon_ms) < BT_BEACON_PER) return;
    s_bt_beacon_ms = now;
    (void)HAL_UART_Transmit(&huart4, (uint8_t *)beacon, 4u, 50u);
}

bool Ota_IsActive(void)
{
    return s_active;
}

char Ota_SlotChar(void)
{
    uint32_t base;
    uint32_t image;
    uint32_t cap;
    uint8_t id;

    own_slot(&base, &image, &cap, &id);
    return (id == SLOT_ID_A) ? 'A' : 'B';
}

char Ota_TargetChar(void)
{
    return (s_tgt_base == SLOT_A_BASE) ? 'A' : 'B';
}

uint32_t Ota_Generation(void)
{
    return own_generation();
}

uint32_t Ota_EventCount(void)
{
    return s_bt_event_count;
}

uint32_t Ota_RxState(void)
{
    return (uint32_t)huart4.RxState;
}

bool Ota_TargetOverridden(void)
{
    return s_tz_override;
}

uint32_t Ota_RxCount(void)
{
    return s_bt_rx_count;
}

uint32_t Ota_Written(void)
{
    return s_written;
}
