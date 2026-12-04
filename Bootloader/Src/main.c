/*
 * Bootloader：A/B 双槽启动选择器（裸机，不依赖 HAL）。
 *
 * 职责只有三件事：
 *   1. 读 Slot A / Slot B 的镜像头；
 *   2. 校验（magic / 长度 / CRC32）；
 *   3. 选中 generation 最大的有效槽，设置 VTOR 并跳过去。
 *
 * 它**从不写 Flash**，所以升级过程永远不会破坏启动路径——
 * 这是双槽方案最核心的安全属性。
 */

#include "stm32f407xx.h"
#include "slot_layout.h"

/* startup_stm32f407xx.s 会调用 SystemInit()，这里用默认 HSI 16MHz 即可。
 * CRC 用查表法，40KB 大约十几毫秒，够快，不必升频。 */
void SystemInit(void)
{
    /* 保持复位后的默认时钟；FPU 不启用（bootloader 不用浮点） */
}

/*
 * 调试标记：写在 SRAM 顶端（0x2001FFF0，App 不使用这块）。
 * 复位不会清 RAM，所以上电后在调试器里读这个地址就知道 Bootloader 走到哪一步：
 *   0xB0070000 = 已进入 main
 *   0xB0070001 = 决定跳 Slot A
 *   0xB0070002 = 决定跳 Slot B
 *   0xB0070003 = 无镜像头，按向量表兜底跳 A
 *   0xB00700FF = 两个槽都无效，停机
 */
#define DBG_ADDR 0x2001FFF0u

static void dbg_mark(uint32_t v)
{
    *(volatile uint32_t *)DBG_ADDR = v;
}

static uint32_t s_crc_table[256];

static void crc32_table_init(void)
{
    uint32_t i;
    uint32_t j;
    uint32_t c;

    for (i = 0u; i < 256u; i++) {
        c = i;
        for (j = 0u; j < 8u; j++) {
            c = (c & 1u) ? ((c >> 1) ^ 0xEDB88320u) : (c >> 1);
        }
        s_crc_table[i] = c;
    }
}

static uint32_t crc32_image(uint32_t addr, uint32_t len)
{
    uint32_t crc = 0xFFFFFFFFu;
    const uint8_t *p = (const uint8_t *)addr;

    while (len-- > 0u) {
        crc = (crc >> 8) ^ s_crc_table[(crc ^ *p) & 0xFFu];
        p++;
    }
    return crc ^ 0xFFFFFFFFu;
}

/*
 * 校验一个槽。成功返回 1 并填充 hdr，失败返回 0。
 * 只有 magic、长度、CRC 全对才认为这个槽可以启动。
 */
static int slot_check(uint32_t base, uint32_t cap, SlotHeader_t *hdr)
{
    const SlotHeader_t *p = (const SlotHeader_t *)base;

    if (p->magic != SLOT_MAGIC) {
        return 0;
    }
    if ((p->length == 0u) || (p->length > cap)) {
        return 0;
    }
    if (p->crc32 != crc32_image(base + SLOT_HDR_SIZE, p->length)) {
        return 0;
    }

    *hdr = *p;
    return 1;
}

static void boot_halt(void)
{
    dbg_mark(0xB00700FFu);
    /* 两个槽都无效：停在 Bootloader，等待用 ST-Link 救砖。
     * 正常使用不会走到这里（升级失败时旧槽仍然有效）。 */
    for (;;) {
        __NOP();
    }
}

static void jump_to_image(uint32_t image)
{
    uint32_t sp = *(volatile uint32_t *)(image + 0u);
    uint32_t pc = *(volatile uint32_t *)(image + 4u);

    /* 粗检查：栈顶必须在 SRAM，入口必须落在本槽的镜像范围内 */
    if ((sp < 0x20000000u) || (sp > 0x20020000u)) {
        boot_halt();
    }
    if ((pc < image) || (pc > (image + 0x20000u))) {
        boot_halt();
    }

    __disable_irq();
    SCB->VTOR = image;
    __DSB();
    __ISB();
    __set_MSP(sp);
    /*
     * 关键：这里必须重新打开中断。
     * bootloader 里 __disable_irq() 会把 PRIMASK 置 1，如果带着 PRIMASK=1
     * 跳进 App，SysTick 永远不中断，HAL_GetTick() 不增加，App 里第一个
     * HAL_Delay() 就会死等——表现为屏幕全黑、什么都不跑。
     */
    __enable_irq();
    ((void (*)(void))pc)();
}

int main(void)
{
    SlotHeader_t ha;
    SlotHeader_t hb;
    int va;
    int vb;

    crc32_table_init();
    dbg_mark(0xB0070000u);

    va = slot_check(SLOT_A_BASE, SLOT_A_CAP, &ha);
    vb = slot_check(SLOT_B_BASE, SLOT_B_CAP, &hb);

    /* 两个都有效选 generation 大的；只有一边有效选那一边；都无效停机 */
    if (va && vb) {
        if (hb.generation > ha.generation) {
            dbg_mark(0xB0070002u);
            jump_to_image(SLOT_B_IMAGE);
        } else {
            dbg_mark(0xB0070001u);
            jump_to_image(SLOT_A_IMAGE);
        }
    } else if (va) {
        dbg_mark(0xB0070001u);
        jump_to_image(SLOT_A_IMAGE);
    } else if (vb) {
        dbg_mark(0xB0070002u);
        jump_to_image(SLOT_B_IMAGE);
    }

    /*
     * 两个槽都没有有效镜像头：可能是第一次用 ST-Link 烧了"裸 App"
     * （只有代码、没有头）。这时如果 A 槽的向量表看起来正常，
     * 先跳过去，让 App 里的 Ota_ProvisionSelf() 自己补写镜像头。
     * 正常量产后不会走到这里（升级失败时旧槽一定仍然有效）。
     */
    {
        uint32_t sp = *(volatile uint32_t *)SLOT_A_IMAGE;
        uint32_t pc = *(volatile uint32_t *)(SLOT_A_IMAGE + 4u);
        if ((sp >= 0x20000000u) && (sp <= 0x20020000u) &&
            (pc >= SLOT_A_IMAGE) && (pc < (SLOT_A_IMAGE + SLOT_A_CAP))) {
            dbg_mark(0xB0070003u);
            jump_to_image(SLOT_A_IMAGE);
        }
    }

    boot_halt();
    return 0;
}
