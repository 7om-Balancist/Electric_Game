/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : ZDT 步进电机小球闭环（相机视觉 / ADC 测距两套方案）
  ******************************************************************************
  *  移植自 TI MSPM0G3507 的 BUJIN 工程：
  *    USART1 + DMA2_Stream2 : 相机 12 字节帧（A5 5A ... CRC16）
  *    USART2                : ZDT Emm_V5 步进驱动器（115200，ACK 驱动）
  *    USART3                : 蓝牙 HC-05，38400 8N1，OTA 升级 + 链路自检
  *    I2C1                  : SSD1306 128x64
  *    ADC1 + DMA2_Stream0   : 红外测距（方案B 才用）
  *    TIM6                  : 5ms 控制节拍
  *
  *  方案A（当前）：相机帧 -> vision_link -> ball_stepper_control -> ZDT
  *  方案B（注释）：ADC 电压 -> 距离 -> 简易 PID -> ZDT
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "ball_stepper_control.h"
#include "ota.h"
#include "ssd1306.h"
#include "timebase.h"
#include "vision_link.h"
#include "zdt_stepper.h"

#include <stdio.h>
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* 1 = 方案A 相机视觉闭环（当前使用）
 * 0 = 方案B ADC 测距闭环（代码在下面 #if !USE_VISION_SCHEME 里） */
#define USE_VISION_SCHEME   1

/* 1 = 没有相机时用软件仿真球位置，走同一条解析/控制链路做台架验证。
 *     接真实相机时必须置 0，否则会和真实帧混在一起。 */
#define VISION_SIM          0

#define OLED_PERIOD_MS      100u    /* 屏幕刷新 0.1s */
/* 像素 -> 厘米的近似标定，来自相机侧 q3 标定（x=108→+5cm, 160→0, 213→-5cm）。
 * 只用于屏幕上给人看，控制律仍然用像素。换机位/换相机后改这两个数。 */
#define UI_PX_ZERO          160.0f
#define UI_PX_PER_CM        10.5f
#define UI_FRESH_MS         150u    /* 超过这个时间没新样本就显示 --- */
/* ADC 循环 DMA 缓冲长度：只影响方案B。
 * 采样率 = 21MHz / (144+12) ≈ 135kS/s，DMA 每次半满/全满各中断一次，
 * 取 64 点可以把中断频率压到约 2kHz，别用 8（会到 34kHz，白吃 CPU）。 */
#define ADC_DMA_LEN         64u

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

static volatile uint32_t g_tick_pending;    /* 5ms 节拍邮箱，上限 4 */
static volatile uint32_t g_loop_count;      /* 主循环心跳计数 */

static uint32_t g_oled_ms;
#if USE_VISION_SCHEME
static uint8_t  g_auto_started;
static uint32_t g_fault_since_ms;           /* 软故障开始时刻，用于自动恢复 */
static uint8_t  g_ota_stopped;              /* 进入 OTA 时已发送过 STOP */
#endif

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* ---------------------------------------------------------------------------
 * 屏幕：每 100ms 重画一遍显存，再由 SSD1306_UpdateDiff() 只把变化的
 * 字节段发出去（不会整屏刷 1024 字节）。
 * ------------------------------------------------------------------------- */
#if USE_VISION_SCHEME
static void ui_refresh(uint32_t now_ms)
{
  char buf[32];
  int16_t x_px;
  int v_px;
  int err_px;
  int cm10;
  int cm_abs;
  uint32_t age;
  int fresh;

  if ((now_ms - g_oled_ms) < OLED_PERIOD_MS) return;
  g_oled_ms = now_ms;

  /* 升级模式：整屏显示 OTA 状态 */
  if (Ota_IsActive())
  {
    SSD1306_Clear();
    SSD1306_DrawString(0, 0, "OTA UPDATING");
    sprintf(buf, "%c>%c", Ota_SlotChar(), Ota_TargetChar());
    SSD1306_DrawStringScaled(1, 0, buf, 2);
    sprintf(buf, "WR %lu B", (unsigned long)Ota_Written());
    SSD1306_DrawString(4, 0, buf);
    SSD1306_DrawString(6, 0, "DO NOT POWER OFF");
    SSD1306_UpdateDiff();
    return;
  }

  x_px = BallControl_GetBallX();
  v_px = (int)BallControl_GetBallVelocity();
  /* E = 球位置 - 相机端点选的原点（这就是 PID 真正用的误差） */
  err_px = (int)x_px - (int)BallControl_GetTargetX();
  age = BallControl_GetSampleAgeMs();
  fresh = (age <= UI_FRESH_MS) ? 1 : 0;

  cm10 = (int)(((UI_PX_ZERO - (float)x_px) / UI_PX_PER_CM) * 10.0f +
               (((UI_PX_ZERO - (float)x_px) >= 0.0f) ? 0.5f : -0.5f));
  cm_abs = (cm10 < 0) ? -cm10 : cm10;

  SSD1306_Clear();

  /* p0: 状态 + 档位 + 故障码 */
  sprintf(buf, "%s %s F%d", BallControl_GetStateName(),
          BallControl_GetProfileName(), (int)BallControl_GetFault());
  SSD1306_DrawString(0, 0, buf);
  sprintf(buf, "R%lu", (unsigned long)Ota_RxCount());
  SSD1306_DrawString(0, 72, buf);
  sprintf(buf, "P%d", ((GPIOC->IDR & GPIO_PIN_11) != 0u) ? 1 : 0);
  SSD1306_DrawString(0, 104, buf);

  /* p1-2: 球的位置（大字号像素 + 右侧厘米估计） */
  if (fresh)
  {
    sprintf(buf, "X%d", (int)x_px);
    SSD1306_DrawStringScaled(1, 0, buf, 2);

    sprintf(buf, "%s%d.%dCM", (cm10 < 0) ? "-" : "+", cm_abs / 10, cm_abs % 10);
    SSD1306_DrawString(1, 62, buf);
  }
  else
  {
    SSD1306_DrawStringScaled(1, 0, "X---", 2);
    SSD1306_DrawString(1, 62, "--.-CM");
  }

  /* p3: 速度(px/s) + 距中心误差(px) */
  sprintf(buf, "V%+05d E%+05d", v_px, err_px);
  SSD1306_DrawString(3, 0, buf);

  /* p4: 反馈角 / 前馈角（0.1 度） */
  sprintf(buf, "B%+05d F%+05d",
          (int)(BallControl_GetFeedbackDeg() * 10.0f),
          (int)(BallControl_GetFeedforwardDeg() * 10.0f));
  SSD1306_DrawString(4, 0, buf);

  /* p5: 指令角（0.1 度） + 绝对脉冲 */
  sprintf(buf, "M%+05d P%+07ld",
          (int)(BallControl_GetCommandDeg() * 10.0f),
          (long)BallControl_GetCommandPulse());
  SSD1306_DrawString(5, 0, buf);

  /* p6: 链路 + 原点。CAM=收到CRC正确帧，BAL=帧里有有效球位置（F8 时是 b--） */
  SSD1306_DrawString(6, 0,  Vision_IsOnline(100u) ? "CAM" : "C--");
  SSD1306_DrawString(6, 24, Vision_PayloadIsOnline(200u) ? "BAL" : "b--");
  SSD1306_DrawString(6, 48,
                     (Zdt_GetState() == ZDT_STATE_FAULT) ? "ZERR" : "ZDT");
  sprintf(buf, "T%d", (int)BallControl_GetTargetX());
  SSD1306_DrawString(6, 78, buf);

  /* 当前槽 + generation，例如 "A3" */
  sprintf(buf, "%c%d", Ota_SlotChar(), (int)Ota_Generation());
  SSD1306_DrawString(6, 104, buf);

  /* p7: 相机链路诊断 F=有效帧 E=CRC错 A=帧龄(ms) */
  {
    VisionStats_t vs;
    Vision_GetStats(&vs);
    sprintf(buf, "F%lu E%lu A%lums",
            (unsigned long)vs.payload_ok_frames,
            (unsigned long)vs.crc_errors,
            (unsigned long)age);
    SSD1306_DrawString(7, 0, buf);
  }

  /*
   * p7 右侧：UART4 接收状态机诊断
   *   S<huart4.RxState>  HAL 状态：32(BUSY_RX) 表示"已挂上接收"，0(READY) 表示没挂上
   *   E<count>           空闲中断回调次数（收到任何字节都会 +1）
   */
  sprintf(buf, "N%lu S%d", (unsigned long)Ota_EventCount(), (int)Ota_RxState());
  SSD1306_DrawString(7, 68, buf);

  SSD1306_UpdateDiff();
}
#endif /* USE_VISION_SCHEME */

#if VISION_SIM
/* ---------------------------------------------------------------------------
 * 没有相机时的仿真：按 60fps 生成正弦移动的假球位置，走 Vision_InjectBytes()
 * 进入和真实串口完全相同的解析/控制链，用来台架验证 PID 和 ZDT 通信。
 * ------------------------------------------------------------------------- */
static uint16_t sim_crc16(const uint8_t *data, uint16_t len)
{
  uint16_t crc = 0xFFFFu;
  uint16_t i;
  uint8_t b;

  for (i = 0u; i < len; i++)
  {
    crc ^= (uint16_t)data[i] << 8;
    for (b = 0u; b < 8u; b++)
    {
      crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u)
                            : (uint16_t)(crc << 1);
    }
  }
  return crc;
}

static void vision_sim_tick(uint32_t now_ms)
{
  static uint32_t last_ms;
  static uint8_t seq;
  static float phase;
  uint8_t frame[VISION_FRAME_SIZE];
  uint16_t crc;
  int16_t x;
  int16_t target = (int16_t)BallControl_GetTargetX();

  if ((now_ms - last_ms) < 16u) return;
  last_ms = now_ms;

  phase += 0.06f;
  x = (int16_t)(160.0f + 120.0f * sinf(phase));

  frame[0] = 0xA5u;
  frame[1] = 0x5Au;
  frame[2] = seq++;
  frame[3] = 0x01u;                                  /* flags: valid */
  frame[4] = (uint8_t)(x & 0xFF);
  frame[5] = (uint8_t)((x >> 8) & 0xFF);
  frame[6] = (uint8_t)(now_ms & 0xFFu);
  frame[7] = (uint8_t)((now_ms >> 8) & 0xFFu);
  frame[8] = 90u;                                    /* confidence */
  frame[9] = 0u;
  frame[10] = (uint8_t)(target & 0xFF);              /* target_px 低字节 */
  frame[11] = (uint8_t)((target >> 8) & 0xFF);
  crc = sim_crc16(frame, 12u);
  frame[12] = (uint8_t)(crc & 0xFFu);
  frame[13] = (uint8_t)((crc >> 8) & 0xFFu);

  Vision_InjectBytes(frame, VISION_FRAME_SIZE);
}
#endif /* VISION_SIM */

/* ===========================================================================
 * 方案B：ADC 测距闭环（默认不编译，把 USE_VISION_SCHEME 改成 0 即可启用）
 * ---------------------------------------------------------------------------
 * 思路：红外测距 -> 电压 -> 距离(cm) -> 位置式 PID -> 目标角度 -> 绝对脉冲
 * 注意：只有"相对软件原点"的角度，所以要先读一次编码器位置当原点。
 * ========================================================================= */
#if !USE_VISION_SCHEME

static uint16_t g_adc_dma[ADC_DMA_LEN];   /* ADC 循环 DMA 目标缓冲 */

#define B_TARGET_CM       20.0f      /* 期望距离，改这里 */
#define B_KP              40.0f      /* 角度/厘米 */
#define B_KI               0.6f
#define B_KD              10.0f
#define B_MAX_DEG         13.0f      /* 和视觉方案一致的机械限位 */
#define B_PULSE_PER_DEG   (3200.0f / 360.0f)
#define B_INTERVAL_MS     100U       /* PID 10Hz 更新 */

static float   g_b_integral;
static float   g_b_prev_err;
static bool    g_b_ready;
static int32_t g_b_origin_pulse;
static int32_t g_b_target_pulse;
static uint32_t g_b_last_ms;
static float   g_b_dist_cm;      /* 供屏幕显示 */
static float   g_b_out_deg;

static float AdcScheme_DistanceCm(void)
{
  uint32_t sum = 0;
  float v;

  for (uint8_t i = 0; i < ADC_DMA_LEN; i++) {
    sum += g_adc_dma[i];
  }
  v = ((float)sum / (float)ADC_DMA_LEN) * 3.3f / 4095.0f;

  if (v < 0.30f) return -1.0f;                 /* 没接 / 超量程 */
  return 27.86f * powf(v, -1.15f);             /* Sharp GP2Y0A21，换型号改这里 */
}

static void AdcScheme_Update(uint32_t now_ms)
{
  float dt, dist, err, deriv, out;

  Zdt_Poll(now_ms);

  /* 启动阶段：使能驱动器 + 读一次编码器位置作为软件原点 */
  if (!g_b_ready) {
    if (Zdt_HasPosition() && !Zdt_IsCommandPending()) {
      g_b_origin_pulse = Zdt_GetPositionPulse();
      g_b_ready = true;
      g_b_last_ms = now_ms;
      return;
    }
    if (!Zdt_IsCommandPending() &&
        (Zdt_GetState() == ZDT_STATE_DISABLED)) {
      (void)Zdt_Enable(now_ms);
    } else if (!Zdt_IsCommandPending() &&
               (Zdt_GetState() == ZDT_STATE_READY)) {
      (void)Zdt_RequestPosition(now_ms);
    }
    return;
  }

  if ((now_ms - g_b_last_ms) < B_INTERVAL_MS) return;

  dt = (float)(now_ms - g_b_last_ms) / 1000.0f;
  g_b_last_ms = now_ms;

  dist = AdcScheme_DistanceCm();
  if (dist < 0.0f) return;
  g_b_dist_cm = dist;

  err = B_TARGET_CM - dist;
  g_b_integral += err * dt;
  deriv = (err - g_b_prev_err) / dt;
  g_b_prev_err = err;

  out = B_KP * err + B_KI * g_b_integral + B_KD * deriv;
  if (out >  B_MAX_DEG) out =  B_MAX_DEG;
  if (out < -B_MAX_DEG) out = -B_MAX_DEG;

  g_b_target_pulse = g_b_origin_pulse + (int32_t)(out * B_PULSE_PER_DEG);
  g_b_out_deg = out;

  if (!Zdt_IsCommandPending() && (Zdt_GetState() != ZDT_STATE_FAULT)) {
    (void)Zdt_MoveAbsolute(g_b_target_pulse, 80u, 24u, now_ms);
  }
}

/* 方案B 的屏幕：距离 / 目标 / 输出角度 / 绝对脉冲 */
static void ui_refresh_adc(uint32_t now_ms)
{
  char buf[24];

  if ((now_ms - g_oled_ms) < OLED_PERIOD_MS) return;
  g_oled_ms = now_ms;

  SSD1306_Clear();
  SSD1306_DrawString(0, 0, "ADC DIST CTRL");

  sprintf(buf, "DIST %4d CM", (int)g_b_dist_cm);
  SSD1306_DrawString(1, 0, buf);

  sprintf(buf, "TGT  %4d CM", (int)B_TARGET_CM);
  SSD1306_DrawString(2, 0, buf);

  sprintf(buf, "OUT %5d", (int)(g_b_out_deg * 10.0f));
  SSD1306_DrawString(3, 0, buf);

  sprintf(buf, "P %7ld", (long)g_b_target_pulse);
  SSD1306_DrawString(4, 0, buf);

  SSD1306_DrawString(6, 0,
                     (Zdt_GetState() == ZDT_STATE_FAULT) ? "ZERR" : "ZDT");
  SSD1306_DrawString(6, 24, g_b_ready ? "RUN" : "WAIT");

  SSD1306_UpdateDiff();
}

#endif /* !USE_VISION_SCHEME */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_TIM6_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_UART4_Init();
  /* USER CODE BEGIN 2 */

  Timebase_Reset();
  g_tick_pending = 0u;

  /* 屏幕先出声，方便判断死在哪一步 */
  SSD1306_Init();
  SSD1306_Clear();
  SSD1306_DrawString(0, 0, "BALL CTRL");
  SSD1306_DrawString(1, 0, "INIT...");
  SSD1306_UpdateScreen();

  /* 链路与执行机构：先协议层，再控制器状态机 */
  Vision_Init();                 /* 挂上 USART1 的 14 字节帧接收 */
  Zdt_Init();                    /* 挂上 USART2 的单字节中断接收 */
  BallControl_Init(Timebase_NowMs());
  Ota_Init();                    /* 挂上 UART4（蓝牙）的空闲中断 + DMA 接收 */

  /* I2C 改成 DMA 发送之后，NVIC 里必须有 I2C1 事件/错误中断，
   * 否则 DMA 完成回调永远不会来，屏幕会卡在第一帧。 */
  HAL_NVIC_SetPriority(I2C1_EV_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);
  HAL_NVIC_SetPriority(I2C1_ER_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);

  /* ADC 连续转换 + 循环 DMA：只有方案B 才需要。
   * 方案A 下不启动，避免无意义的转换和 DMA 中断。 */
#if !USE_VISION_SCHEME
  (void)HAL_ADC_Start_DMA(&hadc1, (uint32_t *)g_adc_dma, ADC_DMA_LEN);
#endif

  /* 5ms 控制节拍 */
  (void)HAL_TIM_Base_Start_IT(&htim6);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t now_ms = Timebase_NowMs();
    bool tick_due;

    g_loop_count++;

    /* OTA 模式：停掉控制，把时间和串口全让给升级流程。
     * 升级由 USART3 中断驱动，这里只需要等；升级完成后设备自动复位。 */
    if (Ota_IsActive())
    {
      if (!g_ota_stopped)
      {
        g_ota_stopped = 1u;
        BallControl_Stop(now_ms);
      }
      Ota_Poll();
      ui_refresh(now_ms);   /* 升级时显示进度 */
      __WFI();
      continue;
    }
    g_ota_stopped = 0u;

#if VISION_SIM
    vision_sim_tick(now_ms);
#endif

    /* 相机数据解析（CRC、拆包都在这里，不在中断里做） */
    Vision_Poll();

    /* 相机端在触屏上点选的原点 -> 控制器期望位置 */
    {
      VisionSample_t smp;
      if (Vision_GetLatest(&smp))
      {
        /* 蓝牙 tz 命令可以临时接管目标点，tz off 交还相机 */
        if (!Ota_TargetOverridden())
        {
          BallControl_SetTargetX((float)smp.target_px);
        }
      }
    }

#if USE_VISION_SCHEME
    /* 本工程没有按键，所以给"软故障"做自动恢复：
     *   F1 VISION_LOST / F8 BALL_LOST 都是相机侧临时问题（球滚出画面、
     *   遮挡、反光），球重新稳定可见 1 秒后自动复位，重新使能并读原点。
     * 其它故障（F3 ZDT / F4 原点超时 / F5 边缘 / F6 超速 / F7 编码器）
     * 仍然锁存，必须断电重启，避免掩盖真正的机械/通信问题。 */
    if (BallControl_GetState() == BALL_CTRL_FAULT)
    {
      BallControlFault_t flt = BallControl_GetFault();
      if (((flt == BALL_FAULT_VISION_LOST) || (flt == BALL_FAULT_BALL_LOST)) &&
          Vision_PayloadIsOnline(100u))
      {
        if (g_fault_since_ms == 0u)
        {
          g_fault_since_ms = now_ms;
        }
        else if ((now_ms - g_fault_since_ms) > 1000u)
        {
          BallControl_ResetFault(now_ms);
          g_fault_since_ms = 0u;
          g_auto_started = 0u;
        }
      }
      else
      {
        g_fault_since_ms = 0u;
      }
    }
    else
    {
      g_fault_since_ms = 0u;
    }
#endif

    __disable_irq();
    tick_due = (g_tick_pending > 0u);
    if (tick_due) g_tick_pending--;
    __enable_irq();

    if (tick_due) {
#if USE_VISION_SCHEME
      BallControl_Update5ms(now_ms);

      /* 本工程没有按键：链路就绪(ARMED)后自动启动；离开 ARMED 就清标志，
       * 这样故障复位后还能再自动启动一次。 */
      if (BallControl_GetState() == BALL_CTRL_ARMED)
      {
        if (g_auto_started == 0u)
        {
          g_auto_started = BallControl_Start(now_ms) ? 1u : 0u;
        }
      }
      else
      {
        g_auto_started = 0u;
      }
#else
      AdcScheme_Update(now_ms);
#endif
    }

#if USE_VISION_SCHEME
    Ota_Poll();                    /* 蓝牙接收（循环 DMA + 轮询） */
    ui_refresh(now_ms);
#else
    ui_refresh_adc(now_ms);
#endif

    /*
     * I2C 收尾必须放在主循环每轮都执行的位置。
     * 屏幕改成 DMA 发送后，发起和结束是分离的：UpdateDiff() 只是把数据排出去，
     * 真正把 s_busy 清掉、判断失败重发都在这里。
     * 少了这一句，屏幕会在第一帧之后永久停在 busy，再也不刷新。
     */

    __WFI();
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* 5ms 节拍：只置标志，控制律在主循环跑 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6)
  {
    if (g_tick_pending < 4u)
    {
      g_tick_pending++;
    }
  }
}

/* USART1 走 Receive-To-Idle DMA；USART3（蓝牙）走 Receive-To-Idle 中断，
 * 一次把整段数据交上来，和 MSPM0 那边的做法一致。 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  if (huart->Instance == USART1)
  {
    Vision_OnRxEvent(Size);
  }
  else if (huart->Instance == USART3)
  {
    Ota_OnRxEvent(Size);
  }
}

/* USART2（ZDT）是单字节中断接收 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    Zdt_OnRxCplt();
  }
}

/* 溢出/帧错时必须重新挂接收，否则 HAL 会永久停在那里 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    Vision_OnRxError();
  }
  else if (huart->Instance == USART2)
  {
    Zdt_OnRxError();
  }
  else if (huart->Instance == USART3)
  {
    /* 溢出/帧错会让 HAL 停掉接收，必须重新挂上，否则蓝牙从此收不到数据 */
    Ota_ReArm();
  }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
