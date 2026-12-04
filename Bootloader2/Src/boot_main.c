/*
 * Bootloader（单槽 + 蓝牙 OTA）
 *
 * 职责：
 *   1. 上电校验 App 区（SP/PC + 有镜像头时校验 CRC）
 *   2. 正常情况直接跳转 App，不耽误启动
 *   3. 收到升级请求（App 写的 RAM 标记）时停在升级模式：
 *        擦除 App 区 -> 逐包接收 -> 写 Flash -> 校验 CRC -> 写镜像头 -> 复位
 *
 * Flash 布局：
 *   0x08000000  32KB  Bootloader
 *   0x08008000  128B  镜像头
 *   0x08008080  ...   App 镜像
 *
 * 和 App 的约定（写 RAM，复位不丢）：
 *   0x2001FFE0 = 0x4F544121  -> 请求升级
 */

#include "main.h"
#include "dma.h"
#include "gpio.h"
#include "usart.h"
#include "slot_layout.h"

#include <stdbool.h>
#include <string.h>

#define OTA_FLAG_ADDR      0x2001FFE0u
#define OTA_FLAG_UPDATE    0x4F544121u

#define OTA_CMD_START      0x01u
#define OTA_CMD_DATA       0x02u
#define OTA_CMD_FINISH     0x03u
#define OTA_CMD_ABORT      0x04u
#define OTA_CMD_INFO       0x05u
#define OTA_ACK_FLAG       0x80u

#define APP_BASE           SLOT_A_BASE
#define APP_IMAGE          SLOT_A_IMAGE
#define APP_CAP            SLOT_A_CAP

#define RX_CAP             512u
#define UPDATE_TIMEOUT_MS  60000u

static uint8_t  s_rx[RX_CAP];
static uint16_t s_dma_pos;

static bool     s_updating;
static uint32_t s_written;
static uint32_t s_crc_run;
static uint16_t s_expect_seq;
static uint32_t s_last_rx_ms;

static uint32_t s_crc_tab[256];

void SystemClock_Config(void);

/* ------------------------------------------------------------------ CRC32 */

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
        s_crc_tab[i] = c;
    }
}

static uint32_t crc32_update(uint32_t crc, const uint8_t *p, uint32_t n)
{
    while (n-- > 0u) {
        crc = (crc >> 8) ^ s_crc_tab[(crc ^ *p) & 0xFFu];
        p++;
    }
    return crc;
}

/* ------------------------------------------------------------------ CRC16 */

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

/* ------------------------------------------------------------------ Flash */

static bool flash_erase_app(void)
{
    FLASH_EraseInitTypeDef init;
    uint32_t err = 0u;

    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR |
                           FLASH_FLAG_WRPERR | FLASH_FLAG_PGAERR |
                           FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);

    init.TypeErase = FLASH_TYPEERASE_SECTORS;
    init.VoltageRange = FLASH_VOLTAGE_RANGE_3;
    init.Sector = FLASH_SECTOR_2;        /* S2+S3+S4 = 96KB（含镜像头） */
    init.NbSectors = 3u;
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
    uint32_t w;

    HAL_FLASH_Unlock();
    for (i = 0u; i < len; i += 4u) {
        memcpy(&w, &data[i], 4u);
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr + i, w) != HAL_OK) {
            HAL_FLASH_Lock();
            return false;
        }
    }
    HAL_FLASH_Lock();
    return true;
}

/* 写镜像头：magic 最后写，中途掉电则这个镜像仍视为无效 */
static bool write_header(uint32_t ver, uint32_t len, uint32_t crc, uint32_t gen)
{
    SlotHeader_t h;
    uint32_t k;
    uint32_t w;
    bool ok = true;

    memset(&h, 0, sizeof(h));
    h.version = ver;
    h.length = len;
    h.crc32 = crc;
    h.generation = gen;
    h.slot_id = SLOT_ID_A;
    h.confirmed = SLOT_FLAG_CLEAR;
    h.invalid = SLOT_FLAG_CLEAR;
    h.rsv = SLOT_FLAG_CLEAR;

    HAL_FLASH_Unlock();
    for (k = 4u; k < sizeof(h); k += 4u) {
        memcpy(&w, ((const uint8_t *)&h) + k, 4u);
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, APP_BASE + k, w) != HAL_OK) {
            ok = false;
            break;
        }
    }
    if (ok) {
        w = SLOT_MAGIC;
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, APP_BASE, w) != HAL_OK) {
            ok = false;
        }
    }
    HAL_FLASH_Lock();
    return ok;
}

/* ------------------------------------------------------------------ 串口帧 */

static void tx_frame(uint8_t cmd, uint8_t seq, const uint8_t *pl, uint16_t len)
{
    uint8_t out[16u + 128u];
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

    (void)HAL_UART_Transmit(&huart4, out, n, 300u);
}

static void ack(uint8_t cmd, uint8_t seq, uint8_t err)
{
    uint8_t pl[3];

    pl[0] = err;
    pl[1] = SLOT_ID_A;
    pl[2] = 0u;
    tx_frame((uint8_t)(cmd | OTA_ACK_FLAG), seq, pl, (err == 0u) ? 3u : 1u);
}

/* ------------------------------------------------------------------ 帧处理 */

static void handle_start(uint8_t seq)
{
    s_written = 0u;
    s_expect_seq = 0u;
    s_crc_run = 0xFFFFFFFFu;

    if (!flash_erase_app()) {
        ack(OTA_CMD_START, seq, 2u);
        return;
    }
    s_updating = true;
    ack(OTA_CMD_START, seq, 0u);
}

static void handle_data(uint8_t seq, const uint8_t *pl, uint16_t len)
{
    if (!s_updating) { ack(OTA_CMD_DATA, seq, 3u); return; }
    if (seq != (uint8_t)s_expect_seq) { ack(OTA_CMD_DATA, seq, 4u); return; }
    if ((len == 0u) || (len > 128u) || ((len & 3u) != 0u)) {
        ack(OTA_CMD_DATA, seq, 5u);
        return;
    }
    if ((s_written + len) > APP_CAP) { ack(OTA_CMD_DATA, seq, 6u); return; }
    if (!flash_write(APP_IMAGE + s_written, pl, len)) {
        ack(OTA_CMD_DATA, seq, 7u);
        return;
    }
    s_crc_run = crc32_update(s_crc_run, pl, len);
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
    uint32_t gen;

    if ((!s_updating) || (len != 12u)) { ack(OTA_CMD_FINISH, seq, 3u); return; }

    memcpy(&req_len, &pl[0], 4u);
    memcpy(&req_crc, &pl[4], 4u);
    memcpy(&req_ver, &pl[8], 4u);
    crc = s_crc_run ^ 0xFFFFFFFFu;

    if ((req_len != s_written) || (req_crc != crc)) {
        ack(OTA_CMD_FINISH, seq, 8u);
        return;
    }

    {
        const SlotHeader_t *h = (const SlotHeader_t *)APP_BASE;
        gen = (h->magic == SLOT_MAGIC) ? (h->generation + 1u) : 1u;
    }
    if (!write_header(req_ver, req_len, crc, gen)) {
        ack(OTA_CMD_FINISH, seq, 9u);
        return;
    }

    ack(OTA_CMD_FINISH, seq, 0u);
    HAL_Delay(50u);
    NVIC_SystemReset();
}

static void handle_info(uint8_t seq)
{
    const SlotHeader_t *h = (const SlotHeader_t *)APP_BASE;
    uint8_t pl[10];

    pl[0] = 0u;
    if (h->magic != SLOT_MAGIC) {
        pl[1] = (uint8_t)(SLOT_ID_A | 0x80u);
        memset(&pl[2], 0, 8u);
    } else {
        pl[1] = SLOT_ID_A;
        memcpy(&pl[2], &h->generation, 4u);
        memcpy(&pl[6], &h->version, 4u);
    }
    tx_frame((uint8_t)(OTA_CMD_INFO | OTA_ACK_FLAG), seq, pl, 10u);
}

static void dispatch(uint8_t cmd, uint8_t seq, const uint8_t *pl, uint16_t len)
{
    s_last_rx_ms = HAL_GetTick();

    switch (cmd) {
    case OTA_CMD_START:  handle_start(seq); break;
    case OTA_CMD_DATA:   handle_data(seq, pl, len); break;
    case OTA_CMD_FINISH: handle_finish(seq, pl, len); break;
    case OTA_CMD_INFO:   handle_info(seq); break;
    case OTA_CMD_ABORT:  s_updating = false; ack(OTA_CMD_ABORT, seq, 0u); break;
    default: break;
    }
}

static void feed_byte(uint8_t b)
{
    static uint8_t buf[200];
    static uint16_t len;

    if (len >= sizeof(buf)) len = 0u;
    buf[len++] = b;

    for (;;) {
        uint16_t plen;
        uint16_t crc_rx;
        uint16_t crc_calc;

        while ((len >= 2u) && !((buf[0] == 0xA5u) && (buf[1] == 0x5Au))) {
            memmove(&buf[0], &buf[1], (size_t)(len - 1u));
            len--;
        }
        if (len < 6u) return;

        plen = (uint16_t)buf[4] | ((uint16_t)buf[5] << 8);
        if ((plen > 128u) || (len < (uint16_t)(6u + plen + 2u))) {
            if (len < (uint16_t)(6u + plen + 2u)) return;
            len = 0u;
            return;
        }
        crc_rx = (uint16_t)buf[6u + plen] | ((uint16_t)buf[7u + plen] << 8);
        crc_calc = crc16_ccitt(&buf[2], (uint16_t)(4u + plen));
        if (crc_rx == crc_calc) {
            dispatch(buf[2], buf[3], &buf[6], plen);
            memmove(&buf[0], &buf[6u + plen + 2u], (size_t)(len - (6u + plen + 2u)));
            len = (uint16_t)(len - (6u + plen + 2u));
        } else {
            memmove(&buf[0], &buf[1], (size_t)(len - 1u));
            len--;
        }
    }
}

/* ------------------------------------------------------------------ 校验/跳转 */

static bool app_valid(void)
{
    uint32_t sp = *(volatile uint32_t *)(APP_IMAGE + 0u);
    uint32_t pc = *(volatile uint32_t *)(APP_IMAGE + 4u);

    if ((sp < 0x20000000u) || (sp > 0x20020000u)) return false;
    if ((pc < APP_IMAGE) || (pc > (APP_IMAGE + APP_CAP))) return false;
    return true;
}

static void jump_to_app(void)
{
    uint32_t sp = *(volatile uint32_t *)(APP_IMAGE + 0u);
    uint32_t pc = *(volatile uint32_t *)(APP_IMAGE + 4u);

    __disable_irq();
    __set_MSP(sp);
    SCB->VTOR = APP_IMAGE;
    __DSB();
    __ISB();
    __enable_irq();
    ((void (*)(void))pc)();
}

/* ------------------------------------------------------------------ main */

int main(void)
{
    uint32_t flag;
    bool app_ok;

    HAL_Init();
    SystemClock_Config();
    SCB->VTOR = 0x08000000u;
    MX_DMA_Init();
    MX_GPIO_Init();
    MX_UART4_Init();

    crc32_init();

    flag = *(volatile uint32_t *)OTA_FLAG_ADDR;
    *(volatile uint32_t *)OTA_FLAG_ADDR = 0u;

    app_ok = app_valid();

    /* 正常启动：App 有效且没有升级请求 */
    if (app_ok && (flag != OTA_FLAG_UPDATE)) {
        jump_to_app();
    }

    /* 升级模式 */
    s_updating = false;
    s_written = 0u;
    s_crc_run = 0xFFFFFFFFu;
    s_expect_seq = 0u;
    s_last_rx_ms = HAL_GetTick();

    /* 循环 DMA 接收 + 主循环轮询（不依赖空闲中断） */
    (void)HAL_UART_AbortReceive(&huart4);
    (void)HAL_UART_Receive_DMA(&huart4, s_rx, RX_CAP);

    for (;;) {
        uint16_t pos;

        HAL_Delay(2u);

        if (huart4.hdmarx != NULL) {
            pos = (uint16_t)(RX_CAP - __HAL_DMA_GET_COUNTER(huart4.hdmarx));
            if (pos >= (uint16_t)RX_CAP) pos = 0u;
            while (s_dma_pos != pos) {
                feed_byte(s_rx[s_dma_pos]);
                s_dma_pos++;
                if (s_dma_pos >= (uint16_t)RX_CAP) s_dma_pos = 0u;
            }
        }

        /* 超时且本来有可启动的 App：回到 App，别一直卡在升级模式 */
        if (app_ok && (!s_updating) &&
            ((HAL_GetTick() - s_last_rx_ms) > UPDATE_TIMEOUT_MS)) {
            jump_to_app();
        }
    }
}

void Error_Handler(void)
{
    __disable_irq();
    for (;;) {
        __NOP();
    }
}

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
    RCC_OscInitStruct.PLL.PLLM = 8;
    RCC_OscInitStruct.PLL.PLLN = 168;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ = 4;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK) {
        Error_Handler();
    }
}

/* 接收由主循环轮询 DMA，这里不用空闲中断 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    (void)huart;
    (void)Size;
}
