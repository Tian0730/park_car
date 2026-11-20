/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "loop_registry.h"
#include "mixer.h"
#include "scheduler.h"
#include "wheel_dist.h"
#include "encoder_speed.h"
#include "imu_ahrs.h"
#include "oled_ssd1306.h"
#include "pid_comms.h"
#include "track_follow.h"
#include "control_loop.h"
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* ---- 电机总闸 ---- */
static uint8_t  s_motor_enable = 0;    /* 上电默认关闸，PWM 全部输出 0(安全) */

/* ---- 按键测试(手动直控电机/LED) ---- */
static uint8_t  s_key_test_mode = 0;      /* 1: 跳过控制调度, 电机只受按键控制 */
static uint8_t  s_key_last[12]  = {0};    /* 各键上次电平(上升沿去抖) */
static uint32_t s_key_db[12]    = {0};    /* 各键上次触发时间戳 */

/* ---- PID 串口(USART3) 单字节接收缓冲(中断) ---- */
static uint8_t  s_pid_rx_byte  = 0;
static uint8_t  s_pid_rx_buf[80];
static uint8_t  s_pid_rx_len   = 0;
static volatile uint8_t s_pid_line_ready = 0;

/* ---- 速度环目标 (mm/s)，上位机可用 pid_comms 指令或直接改这里 ---- */
static volatile int32_t g_target_speed_mmps = 0;

/* ---- 角度环目标 (航向 yaw °)，直行默认 0°，串口 "yaw <deg>" 可改 ---- */
static int32_t g_target_yaw = 0;

/* ---- 周期性任务节拍时间戳 ---- */
static uint32_t s_imu_last_ms = 0;
static int32_t  s_imu_dt_ms   = 10;
static uint8_t  s_imu_enabled = 0;      /* IMU 姿态解算一次性使能 */
static uint32_t s_trk_last_ms = 0;
static int32_t  s_trk_dt_ms   = 10;
static uint32_t s_oled_last_ms = 0;
static uint8_t  s_oled_inited  = 0;     /* OLED 静态标签是否已绘制 */

/* ---- 5ms 基时定时器 TIM6(用户新增，不冲突) ---- */
static TIM_HandleTypeDef htim6;
static uint32_t s_ctrl_divider = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* 前向声明(供 app_control_init 提前调用) */
static void app_encoder_start_timers(void);   /* TIM1/3/4/8 编码器模式启动 */
static void app_motor_pwm_start(void);        /* TIM9/TIM12 PWM 启动 */

/* ============================================================================
 * 芯片层 <-> 算法层接线层(驱动适配)。
 * "Tian's fictions" 算法层只依赖回调，本文件只做一件事：把 STM32 外设
 * 的读写原语绑定到算法层的回调接缝上。算法层文件无需任何改动。
 *
 * 接线清单：
 *   wheel_dist     <-- TIM9/TIM12 电机PWM + 电机使能总闸(KEY1)
 *   encoder_speed  <-- TIM1/TIM3/TIM4/TIM8 正交编码器(16位计数)
 *   imu_ahrs       <-- I2C2(MPU6050) + HAL_GetTick() 时间基准
 *   oled_ssd1306   <-- I2C1(SSD1306)
 *   pid_comms      <-- USART3 @115200(PID在线调参)
 *   track_follow   <-- 循迹输入GPIO(尚未接线, 占位返回全白)
 *   各控制环反馈    <-- 编码器速度 / IMU角度·角速度 / 循迹位置环修正
 * ========================================================================== */

/* ------------------------------ 机械参数(按实车校准) ---------------------- */
#define ENC_SAMPLE_PERIOD_MS  5U      /* 编码器采样周期(ms) */
#define ENC_DECIMATION        4      /* 降采样系数: 4*5ms=20ms 出一次速度 */
#define ENC_RESOLUTION        11U    /* 编码器线数    */
#define ENC_GEAR_RATIO        30.0f  /* 电机减速比    */
#define ENC_WHEEL_DIAM_MM     65.0f  /* 车轮直径(mm)  */
#define ENC_FILTER_ALPHA      0.15f  /* 速度低通系数  */

/* ============================================================================
 * 1) 电机 PWM 驱动 —— wheel_dist.wheel_drive_fn 的最终落点
 *    算法层幅值范围 0~999，这里按 TIM ARR 线性换算为比较值，
 *    无论定时常数如何配置，占空比语义都正确。
 *    通道映射(与 wheel_dist 通道一一对应)：
 *        WHEEL_MOTOR_LEFT        -> 前桥 TIM12 CH1(FM_PWMA)
 *        WHEEL_MOTOR_RIGHT       -> 前桥 TIM12 CH2(FM_PWMB)
 *        WHEEL_MOTOR_LEFT_REAR   -> 后桥 TIM9  CH1(BM_PWMA)
 *        WHEEL_MOTOR_RIGHT_REAR  -> 后桥 TIM9  CH2(BM_PWMB)
 * ========================================================================== */
static void app_pwm_set(TIM_HandleTypeDef *htim, uint32_t ch, uint32_t value)
{
    uint32_t arr = htim->Instance->ARR + 1U;
    uint32_t cmp;

    if (value > 999U)
        value = 999U;
    cmp = (value * arr + 500U) / 1000U;   /* 0~999 -> 0~ARR(四舍五入) */
    __HAL_TIM_SET_COMPARE(htim, ch, cmp);
}

static void app_motor_write(wheel_motor_t ch, uint32_t value)
{
    if (!s_motor_enable)                 /* 总闸未开：一律输出 0，防上电乱跑 */
        value = 0U;

    switch (ch)
    {
        case WHEEL_MOTOR_LEFT:       app_pwm_set(&htim12, TIM_CHANNEL_1, value); break;
        case WHEEL_MOTOR_RIGHT:      app_pwm_set(&htim12, TIM_CHANNEL_2, value); break;
        case WHEEL_MOTOR_LEFT_REAR:  app_pwm_set(&htim9,  TIM_CHANNEL_1, value); break;
        case WHEEL_MOTOR_RIGHT_REAR: app_pwm_set(&htim9,  TIM_CHANNEL_2, value); break;
        default: break;
    }
}

/* ============================================================================
 * 2) 编码器测速 —— encoder_speed.enc_read_pulse_fn 数据源
 *    通道与定时器对应(见 main.h 脚位定义)：
 *        ENC_CH_LEFT(左前)     = TIM8 (PC6/PC7)
 *        ENC_CH_RIGHT(右前)    = TIM3 (PB4/PB5)
 *        ENC_CH_LEFT_REAR(左后)= TIM4 (PD12/PD13)
 *        ENC_CH_RIGHT_REAR(右后)= TIM1(PE9/PE11)
 *    读数采用 16 位差值，消除计数器翻转造成的符号突变。
 * ========================================================================== */
static TIM_HandleTypeDef *s_enc_tim[ENC_CH_COUNT] = { &htim8, &htim3, &htim4, &htim1 };
static uint32_t s_enc_last[ENC_CH_COUNT] = { 0U, 0U, 0U, 0U };
/* 通道方向符号：统一"车轮正转(向前)=正读数"。
 *   实测 LF/RR 计数反相 -> 乘 -1；LR/RF 保持 +1。
 *   顺序 = ENC_CH_LEFT/RIGHT/LEFT_REAR/RIGHT_REAR */
static const int8_t s_enc_dir[ENC_CH_COUNT] = { -1, +1, +1, -1 };

static int32_t app_enc_read_pulse(enc_channel_t ch)
{
    uint32_t cur, last;
    int32_t delta;

    if ((uint32_t)ch >= (uint32_t)ENC_CH_COUNT || s_enc_tim[ch] == NULL)
        return 0;
    cur  = __HAL_TIM_GET_COUNTER(s_enc_tim[ch]);
    last = s_enc_last[ch];
    s_enc_last[ch] = cur;
    delta = (int32_t)(int16_t)((uint16_t)cur - (uint16_t)last);  /* 16位回绕安全 */
    return (int32_t)s_enc_dir[ch] * delta;
}

/* ============================================================================
 * 3) MPU6050 —— imu_ahrs.imu_ahrs_i2c_* / clock_ms 回调
 *    I2C2 100kHz，slave 地址 0x68(7bit) -> 0xD0(HAL 8bit地址)。
 * ========================================================================== */
static int app_imu_i2c_write(uint8_t slave, uint8_t reg, uint8_t len, const uint8_t *data)
{
    return (HAL_I2C_Mem_Write(&hi2c2, (uint16_t)(slave << 1U), reg,
                              I2C_MEMADD_SIZE_8BIT, (uint8_t *)data, len, 50U) == HAL_OK)
           ? 0 : -1;
}

static int app_imu_i2c_read(uint8_t slave, uint8_t reg, uint8_t len, uint8_t *data)
{
    return (HAL_I2C_Mem_Read(&hi2c2, (uint16_t)(slave << 1U), reg,
                             I2C_MEMADD_SIZE_8BIT, data, len, 50U) == HAL_OK)
           ? 0 : -1;
}

static uint32_t app_imu_clock_ms(void)
{
    return HAL_GetTick();
}

/* ============================================================================
 * 4) OLED —— oled_ssd1306.oled_tx_byte 回调
 *    I2C1 100kHz，SSD1306 常用 7bit 地址 0x3C -> 8bit 地址 0x78。
 *    用法：Mem_Write 的"内存地址"字节就是 SSD1306 控制字节(00=命令,40=数据)，
 *    一次事务发送 [控制字节+1数据字节]，与逐字节驱动完全兼容。
 * ========================================================================== */
#define OLED_I2C_ADDR  0x78U

static void app_oled_tx_byte(uint8_t dat, uint8_t mode)
{
    HAL_I2C_Mem_Write(&hi2c1, OLED_I2C_ADDR,
                      (mode == OLED_CMD) ? 0x00U : 0x40U,
                      I2C_MEMADD_SIZE_8BIT, &dat, 1U, 20U);   /* [控制字节|dat] */
}

static void app_oled_delay_ms(uint32_t ms)
{
    HAL_Delay(ms);
}

/* ============================================================================
 * 5) PID 串口调试 —— pid_comms.pid_comms_tx_fn / 一行指令收齐
 *    USART3 @115200(同步模式，走 HAL_USART 阻塞收发)。写由主循环触发，
 *    RX 在中断里逐字节攒行，攒满一行交给主循环解析，避免在 ISR 阻塞发送。
 * ========================================================================== */
static void app_pid_tx(const char *str)
{
    if (str)
        HAL_USART_Transmit(&husart3, (uint8_t *)str, (uint16_t)strlen(str), 200U);
}

static void app_pid_rx_byte(uint8_t byte)
{
    if (byte == '\n' || byte == '\r')
    {
        if (s_pid_rx_len > 0)
        {
            s_pid_rx_buf[s_pid_rx_len] = '\0';
            s_pid_line_ready = 1;      /* 交主循环解析，ISR 内不做阻塞收发 */
            s_pid_rx_len = 0;
        }
        return;
    }
    if (s_pid_rx_len >= (uint8_t)(sizeof(s_pid_rx_buf) - 1U))
    {
        s_pid_rx_len = 0;              /* 单行过长，丢弃重来 */
        return;
    }
    s_pid_rx_buf[s_pid_rx_len++] = byte;
}

/* 串口行命令：驱动层指令优先(yaw <deg> 设角度环目标)，其余转 pid_comms */
static void app_parse_line(const char *line)
{
    int v = 0, sign = 1, i = 0;

    if (line && line[0] == 'y' && line[1] == 'a' && line[2] == 'w')
    {
        i = 3;
        while (line[i] == ' ' || line[i] == '\t') i++;
        if (line[i] == '-') { sign = -1; i++; }
        else if (line[i] == '+') i++;
        while (line[i] >= '0' && line[i] <= '9')
        {
            v = v * 10 + (line[i] - '0');
            if (v > 9999) break;
            i++;
        }
        g_target_yaw = sign * v;
        app_pid_tx("YAW OK\r\n");
        return;
    }
    pid_comms_process_line(line);
}

/* ============================================================================
 * 6) 循迹输入 —— track_follow.trk_read_sensor_fn
 *    当前工程未定义循迹 GPIO(灰度传感器)，先占位返回全白(0)。
 *    接好线后按实际位序补读即可，算法层无需改动。
 * ========================================================================== */
static uint8_t app_trk_read_sensor(uint8_t index)
{
    (void)index;
    return 0;   /* TODO: 读对应循迹引脚，0=白 1=黑 */
}

/* ============================================================================
 * 7) 控制环反馈接线(环注册表 -> 传感器)
 * ========================================================================== */
static int32_t app_fb_speed(control_loop_t *lp)      /* 速度环反馈: 平均线速度 */
{
    (void)lp;
    return (int32_t)enc_get_average_mmps();
}

static int32_t app_sp_speed(control_loop_t *lp)      /* 速度环目标 */
{
    (void)lp;
    return g_target_speed_mmps;
}

static int32_t app_fb_angle(control_loop_t *lp)      /* 角度环反馈: 航向 yaw(单位 0.1°, 取整死区≤0.1°) */
{
    (void)lp;
    if (IMU_AHRS_GetStatus() != IMU_AHRS_STATUS_READY)
        return 0;
    return (int32_t)(IMU_AHRS_GetData()->yaw * 10.0f);
}

static int32_t app_sp_angle(control_loop_t *lp)      /* 期望航向(串口 yaw 命令可调, 与反馈同单位 0.1°) */
{
    (void)lp;
    return g_target_yaw * 10;
}

static int32_t app_fb_gyro_rate(control_loop_t *lp)  /* 角速度环反馈: Z轴°/s */
{
    (void)lp;
    if (IMU_AHRS_GetStatus() != IMU_AHRS_STATUS_READY)
        return 0;
    return (int32_t)IMU_AHRS_GetData()->gyro_deg[2];
}

static int32_t app_sp_gyro_rate(control_loop_t *lp)  /* 期望角速度 0 */
{
    (void)lp;
    return 0;
}

static void app_compute_track(control_loop_t *lp)    /* 循迹环: 专用位置环修正 */
{
    (void)lp;
    lp->diff = trk_get_correction();
}

/* ============================================================================
 * 8) 5ms 基时(芯片层)：编码器采样 + 20ms 控制调度
 *    由 TIM6 更新中断调用(见 stm32f4xx_it.c 的 TIM6_DAC_IRQHandler)。
 *    编码器 5ms 采样、累积 DECIMATION=4 次 -> 20ms 算一次速度，
 *    与 Scheduler 20ms 基时对齐，控制环每拍都能取到新速度。
 * ========================================================================== */
void app_sample_tick_isr(void)
{
    enc_signal_new_data();             /* 置"有新采样"标记(回调默认读它) */
    enc_update();                      /* 5ms 累积采样 */

    if (++s_ctrl_divider >= 4U)        /* 每 4 拍 = 20ms */
    {
        s_ctrl_divider = 0U;
        if (!s_key_test_mode)          /* 按键直控模式:跳过控制调度,防周期覆盖 */
            Scheduler_Tick();          /* 各环 exec -> Mixer_Apply -> wheel_dist_run */
    }
}

/* ============================================================================
 * 9) 周期性任务(主循环低频调用，I2C 阻塞收发放这里)
 * ========================================================================== */
static void app_imu_periodic(void)
{
    IMU_AHRS_Status_t st = IMU_AHRS_GetStatus();
    uint32_t now = HAL_GetTick();

    if (st == IMU_AHRS_STATUS_NOT_INIT)
    {
        IMU_AHRS_Init_Start();         /* 启动非阻塞初始化状态机 */
        s_imu_last_ms = now;
        return;
    }
    if (st == IMU_AHRS_STATUS_INIT_BUSY)
    {
        IMU_AHRS_Init_Poll();          /* 逐步推进(陀螺仪零偏校准耗时最长) */
        s_imu_last_ms = now;
        return;
    }
    if (st == IMU_AHRS_STATUS_READY)
    {
        /* 就绪后立即使能姿态解算(算法层初始化不自动开启) */
        if (!s_imu_enabled)
        {
            IMU_AHRS_Attitude_Enable();
            s_imu_enabled = 1;
            s_imu_last_ms = now;
            return;
        }
        if ((now - s_imu_last_ms) >= (uint32_t)s_imu_dt_ms)
        {
            s_imu_dt_ms = (int32_t)(now - s_imu_last_ms);
            s_imu_last_ms = now;
            if (IMU_AHRS_Update_Data() == 0)
                IMU_AHRS_Update_Attitude((float)s_imu_dt_ms / 1000.0f);
        }
    }
}

static void app_track_periodic(void)
{
    uint32_t now = HAL_GetTick();

    if ((now - s_trk_last_ms) >= (uint32_t)s_trk_dt_ms)
    {
        s_trk_dt_ms = (int32_t)(now - s_trk_last_ms);
        s_trk_last_ms = now;
        trk_update_sensors();
        trk_update_position_pid((float)s_trk_dt_ms / 1000.0f);
    }
}

/* 实测 yaw 漂移率(°/s)：每 2s 采样一次 yaw，处理 ±180° 缠绕后取差值/时间 */
static float app_yaw_drift_deg_s(void)
{
    static uint32_t s_prev_ms = 0;
    static float    s_prev_yaw = 0.0f;
    static uint8_t  s_valid = 0;
    static float    s_rate = 0.0f;
    uint32_t now_ms;
    float yaw_now, dy;

    now_ms = HAL_GetTick();
    yaw_now = IMU_AHRS_GetData()->yaw;

    if ((now_ms - s_prev_ms) >= 2000U)
    {
        if (s_valid)
        {
            dy = yaw_now - s_prev_yaw;
            while (dy > 180.0f)  dy -= 360.0f;   /* 穿越 ±180 断点不误判为大角度 */
            while (dy < -180.0f) dy += 360.0f;
            s_rate = dy / ((float)(now_ms - s_prev_ms) / 1000.0f);
        }
        s_valid   = 1;
        s_prev_ms = now_ms;
        s_prev_yaw = yaw_now;
    }
    return s_rate;
}

/* 带符号浮点槽：lab(任意长) + 号 + idec位整数 + [. + fdec位小数]，先清后写 */
static void app_oled_float(uint8_t x, uint8_t y, const char *lab, float v,
                           uint8_t idec, uint8_t fdec)
{
    uint8_t i, xx, n, llen = 0;
    int32_t ip, fp;
    const char *p = lab;
    uint16_t p10 = 1;

    while (*p) { llen++; p++; }                 /* 标签字符数 */
    n = (uint8_t)(llen + idec + fdec + 3U);     /* lab + sign + int + [dot + frac] + 1 清区 */
    for (i = 0; i < n; i++)
        OLED_ShowChar((uint8_t)(x + (uint8_t)i * 6), y, ' ', 8);

    for (i = 0; i < fdec; i++)
        p10 = (uint16_t)(p10 * 10U);

    xx = x;
    OLED_ShowString(xx, y, (uint8_t *)lab, 8);  xx = (uint8_t)(xx + llen * 6U);
    if (v < 0.0f) { OLED_ShowChar(xx, y, '-', 8); v = -v; }
    else          { OLED_ShowChar(xx, y, '+', 8); }
    xx = (uint8_t)(xx + 6U);

    ip = (int32_t)v;
    if (fdec > 0)
    {
        fp = (int32_t)((v - (float)ip) * (float)p10 + 0.5f);
        if (fp >= (int32_t)p10) { fp = 0; ip++; }   /* 小数四舍五入进位 */
        for (i = idec; i > 0; i--)                  /* 整数(前导0) 逆序填 */
        {
            OLED_ShowChar((uint8_t)(xx + (uint8_t)(i - 1) * 6), y,
                          (uint8_t)('0' + ip % 10), 8);
            ip /= 10;
        }
        xx = (uint8_t)(xx + (uint8_t)(idec * 6));
        OLED_ShowChar(xx, y, '.', 8);
        xx = (uint8_t)(xx + 6U);
        for (i = fdec; i > 0; i--)                  /* 小数 逆序填 */
        {
            OLED_ShowChar((uint8_t)(xx + (uint8_t)(i - 1) * 6), y,
                          (uint8_t)('0' + fp % 10), 8);
            fp /= 10;
        }
    }
    else
    {
        for (i = idec; i > 0; i--)
        {
            OLED_ShowChar((uint8_t)(xx + (uint8_t)(i - 1) * 6), y,
                          (uint8_t)('0' + ip % 10), 8);
            ip /= 10;
        }
    }
}

static void app_oled_periodic(void)
{
    uint32_t now = HAL_GetTick();
    const IMU_AHRS_Data_t *d;
    uint8_t i;

    if ((now - s_oled_last_ms) < 500U)  /* 500ms 刷新一次(仅重绘动态区) */
        return;
    s_oled_last_ms = now;

    if (!s_oled_inited)                 /* 首次：整屏清屏后画静态标签，之后只刷动态区 */
    {
        s_oled_inited = 1;
        OLED_Clear();
        OLED_ShowString(0, 6, (uint8_t *)"IMU:", 8);
    }

    d = IMU_AHRS_GetData();             /* 始终返回静态结构，未就绪时全 0 */

    /* 角度环调参页：实际/目标 yaw + 角速度反馈 + 漂移率 + 温度 */
    app_oled_float(0,  0, "YAW", d->yaw,                    3, 1);
    app_oled_float(0,  2, "SP",  (float)g_target_yaw,       3, 1);
    app_oled_float(64, 2, "gZ",  d->gyro_deg[2],            4, 0);
    app_oled_float(0,  4, "DR",  app_yaw_drift_deg_s(),     1, 2);
    app_oled_float(64, 4, "T",   d->temp_c,                 2, 1);

    /* 行6 左侧 IMU 状态：先清 8 字符块防变长残留(RDY/INIT/ERR/---) */
    for (i = 0; i < 8; i++)
        OLED_ShowChar((uint8_t)(i * 6), 6, ' ', 8);
    OLED_ShowString(0, 6, (uint8_t *)"IMU:", 8);
    switch (IMU_AHRS_GetStatus())
    {
        case IMU_AHRS_STATUS_READY:     OLED_ShowString(24, 6, (uint8_t *)"RDY", 8); break;
        case IMU_AHRS_STATUS_INIT_BUSY: OLED_ShowString(24, 6, (uint8_t *)"INI", 8); break;
        case IMU_AHRS_STATUS_ERROR:     OLED_ShowString(24, 6, (uint8_t *)"ERR", 8); break;
        default:                        OLED_ShowString(24, 6, (uint8_t *)"---", 8); break;
    }
}

/* ============================================================================
 * 10) 按键：12 键 30ms 去抖(按下瞬间触发一次)
 *     KEY1 = 电机总闸 ARM/OFF(轻触切换, LED1 作状态灯)
 *     KEY2=LED2亮  KEY3=LED3亮  KEY9=LED2灭  KEY10=LED3灭，其余键无动作。
 * ========================================================================== */

typedef struct
{
    GPIO_TypeDef *port;
    uint16_t      pin;
} key_pin_t;

static const key_pin_t s_key_pins[12] = {
    { KEY1_GPIO_Port,  KEY1_Pin  },   /*  1: 左前 转 */
    { KEY2_GPIO_Port,  KEY2_Pin  },   /*  2: 左前 停 */
    { KEY3_GPIO_Port,  KEY3_Pin  },   /*  3: 右前 转 */
    { KEY4_GPIO_Port,  KEY4_Pin  },   /*  4: 右前 停 */
    { KEY5_GPIO_Port,  KEY5_Pin  },   /*  5: 左后 转 */
    { KEY6_GPIO_Port,  KEY6_Pin  },   /*  6: 左后 停 */
    { KEY7_GPIO_Port,  KEY7_Pin  },   /*  7: 右后 转 */
    { KEY8_GPIO_Port,  KEY8_Pin  },   /*  8: 右后 停 */
    { KEY9_GPIO_Port,  KEY9_Pin  },   /*  9: LED2 亮 */
    { KEY10_GPIO_Port, KEY10_Pin },   /* 10: LED3 亮 */
    { KEY11_GPIO_Port, KEY11_Pin },   /* 11: 预留 */
    { KEY12_GPIO_Port, KEY12_Pin },   /* 12: 预留 */
};

static void app_key_action(uint8_t key)
{
    switch (key)
    {
        case 1:  /* KEY1: 电机总闸 ARM/OFF */
            s_motor_enable = (uint8_t)!s_motor_enable;
            HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin,
                              s_motor_enable ? GPIO_PIN_SET : GPIO_PIN_RESET);
            if (!s_motor_enable)        /* 关闸立即清 0 四路 PWM 刹车 */
            {
                app_motor_write(WHEEL_MOTOR_LEFT,       0U);
                app_motor_write(WHEEL_MOTOR_RIGHT,      0U);
                app_motor_write(WHEEL_MOTOR_LEFT_REAR,  0U);
                app_motor_write(WHEEL_MOTOR_RIGHT_REAR, 0U);
            }
            app_pid_tx(s_motor_enable ? "MOTOR ON\r\n" : "MOTOR OFF\r\n");
            break;
        case 2:  HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET);   break;
        case 3:  HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, GPIO_PIN_SET);   break;
        case 9:  HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_RESET); break;
        case 10: HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, GPIO_PIN_RESET); break;
        default: break;
    }
}

static void app_key_scan(void)
{
    uint32_t now = HAL_GetTick();
    int i;

    for (i = 0; i < 12; i++)
    {
        /* 按下=低(共地按键)。若硬件按下=高, 改回 == GPIO_PIN_SET */
        uint8_t pressed = (HAL_GPIO_ReadPin(s_key_pins[i].port, s_key_pins[i].pin)
                           == GPIO_PIN_RESET);
        if (pressed && !s_key_last[i] && ((now - s_key_db[i]) > 30U))
        {
            s_key_db[i] = now;
            app_key_action((uint8_t)(i + 1));
        }
        s_key_last[i] = pressed;
    }
}

/* ============================================================================
 * 11) TIM6 5ms 基时初始化(用户自建基础定时器，硬件无冲突)
 *     APB1=42MHz，定时器时钟=84MHz；PSC=8399 -> 10kHz，ARR=49 -> 5ms
 * ========================================================================== */
static void app_tim6_base_init(void)
{
    __HAL_RCC_TIM6_CLK_ENABLE();

    htim6.Instance               = TIM6;
    htim6.Init.Prescaler         = 8399U;
    htim6.Init.Period            = 49U;
    htim6.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim6.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
        Error_Handler();

    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 6, 0);  /* 控制基时优先级高于主循环 */
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
    if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK)
        Error_Handler();
}

/* ============================================================================
 * 12) 算法层总初始化：装配环 + 绑定所有硬件回调 + 启动外设
 * ========================================================================== */
static void app_control_init(void)
{
    const enc_config_t enc_cfg = {
        .sample_period_ms   = ENC_SAMPLE_PERIOD_MS,
        .decimation         = ENC_DECIMATION,
        .resolution         = ENC_RESOLUTION,
        .gear_ratio         = ENC_GEAR_RATIO,
        .wheel_diameter_mm  = ENC_WHEEL_DIAM_MM,
        .filter_alpha       = ENC_FILTER_ALPHA,
    };
    const trk_follow_config_t trk_cfg = {
        .kp                 = 3.0f,
        .ki                 = 0.0f,
        .kd                 = 1.0f,
        .max_correction     = 500,
        .max_integral       = 500,
        .bias_lpf_alpha     = 0.3f,
        .dterm_lpf_alpha    = 0.5f,
        .corr_slew_per_sec  = 5000.0f,
    };

    /* ---- 外设启动 ---- */
    app_tim6_base_init();             /* 5ms 基时(编码器采样+调度) */
    app_encoder_start_timers();       /* TIM1/3/4/8 编码器模式 */
    app_motor_pwm_start();            /* TIM9/TIM12 PWM 输出 */

    /* ---- 算法层接线 ---- */
    loop_reg_build_default();         /* 装配 速度/角度/角速度/循迹 四环 */
    Mixer_Init(300);                  /* 基础油门 0~999 */
    wheel_dist_set_form(WHEEL_FORM_4WHEEL_DIFF);
    wheel_dist_bind_drive(app_motor_write);

    enc_speed_init(&enc_cfg);
    enc_set_form(ENC_FORM_4WHEEL_DIFF);
    enc_bind_source(NULL, app_enc_read_pulse);   /* new_data 用默认(信号标记) */

    trk_follow_init(&trk_cfg);
    trk_follow_bind_sensor(app_trk_read_sensor);

    imu_ahrs_bind_i2c(app_imu_i2c_write, app_imu_i2c_read);
    imu_ahrs_bind_clock_ms(app_imu_clock_ms);

    oled_bind_tx_byte(app_oled_tx_byte);
    oled_bind_delay_ms(app_oled_delay_ms);

    pid_comms_bind_tx(app_pid_tx);

    /* ---- 控制环反馈/目标/专用修正接线 ---- */
    g_loop_speed.read_feedback = app_fb_speed;
    g_loop_speed.get_setpoint  = app_sp_speed;
    g_loop_angle.read_feedback = app_fb_angle;
    g_loop_angle.get_setpoint  = app_sp_angle;
    g_loop_gyro_rate.read_feedback = app_fb_gyro_rate;
    g_loop_gyro_rate.get_setpoint  = app_sp_gyro_rate;
    g_loop_track.compute       = app_compute_track;

    Scheduler_Init();                 /* 清空调度器基时计数 */

    /* ---- 周期任务时间戳初始化 ---- */
    s_imu_last_ms = HAL_GetTick();
    s_trk_last_ms = HAL_GetTick();

    /* ---- 外设就绪动作 ---- */
    OLED_Init();                      /* 上电初始化(逐字节I2C，较慢但只做一次) */
    OLED_Clear();
    OLED_ShowString(0, 0, (uint8_t *)"PARK CAR", 8);
    OLED_ShowString(0, 2, (uint8_t *)"CHIP<->ALGO", 8);
    OLED_ShowString(0, 4, (uint8_t *)"MOTOR OFF", 8);
    OLED_ShowString(0, 6, (uint8_t *)"KEY1=ARM", 8);

    IMU_AHRS_Init_Start();            /* 启动 MPU6050 非阻塞初始化 */

    HAL_USART_Receive_IT(&husart3, &s_pid_rx_byte, 1U);  /* 开始收上位机命令 */
}

static void app_encoder_start_timers(void)
{
    HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim8, TIM_CHANNEL_ALL);
}

static void app_motor_pwm_start(void)
{
    HAL_TIM_PWM_Start(&htim9,  TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim9,  TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2);
}

/* ============================================================================
 * 15) 直行模式(角度环 PID 调试图)：唯一的控制环 = 陀螺仪 yaw 角度环。
 *     差速独占给 angle.diff(其余环 speed/gyro_rate/track 全部禁用)，
 *     前进动力来自固定基础油门，目标航向默认 0°(上电方向)。
 *     串口 "yaw <deg>" 改目标，pid 命令在线调 angle 的 kp/ki/kd。
 *     电机总闸默认关闭，KEY1 随时切换，OLED 实时显示 yaw/目标/角速度。
 * ========================================================================== */
#define STRAIGHT_BASE  250U    /* 直行基础油门 0~999(≈25% 占空比) */

static void app_drive_straight(void)
{
    GPIO_InitTypeDef kg = {0};
    int i, k;

    app_control_init(); /* 基时/编码器/PWM/I2C/OLED/串口 全初始化 */

    /* 只保留角度环：必须在 app_control_init 之后
     * (内部 loop_reg_build_default 会把四环全置 enabled=1, 再统一关闭) */
    for (i = 0; i < LOOP_TABLE_SIZE; i++)
        g_loop_table[i]->enabled = 0;
    loop_reg_enable(&g_loop_angle, 1);

    /* 12 键重配为 输入+内部上拉(共地按键: 按下=低) */
    for (k = 0; k < 12; k++)
    {
        kg.Pin  = s_key_pins[k].pin;
        kg.Mode = GPIO_MODE_INPUT;
        kg.Pull = GPIO_PULLUP;
        HAL_GPIO_Init(s_key_pins[k].port, &kg);
    }

    /* 方向引脚：四轮统一正转(与此前正转判定结论一致) */
    HAL_GPIO_WritePin(GPIOE, FM_AIN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOE, FM_AIN2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(FM_BIN1_GPIO_Port, FM_BIN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(FM_BIN2_GPIO_Port, FM_BIN2_Pin, GPIO_PIN_SET);

    HAL_GPIO_WritePin(GPIOE, BM_AIN2_Pin, GPIO_PIN_SET);       /* 后左：整体取反 */
    HAL_GPIO_WritePin(GPIOE, BM_AIN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOE, BM_BIN1_Pin, GPIO_PIN_SET);       /* 后右：整体取反 */
    HAL_GPIO_WritePin(GPIOE, BM_BIN2_Pin, GPIO_PIN_RESET);

    /* 直行配置：固定油门 + 目标航向 0°，总闸默认关(KEY1 开) */
    Mixer_SetBaseSpeed(STRAIGHT_BASE);
    g_target_yaw = 0;
    s_motor_enable = 0;
    HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_RESET); /* 灯灭=关闸 */

    /* 上电欢迎屏(随后 app_oled_periodic 接管角度环状态页) */
    OLED_Clear();
    OLED_ShowString(0, 0, (uint8_t *)"YAW STRAIGHT", 8);
    OLED_ShowString(0, 2, (uint8_t *)"KEY1=MOTOR", 8);
    OLED_ShowString(0, 4, (uint8_t *)"PID:ANGLE", 8);
    OLED_ShowString(0, 6, (uint8_t *)"YAW SP=000", 8);
}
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
  MX_I2C1_Init();
  MX_I2C2_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  MX_TIM8_Init();
  MX_TIM9_Init();
  MX_TIM10_Init();
  MX_TIM12_Init();
  MX_USART2_Init();
  MX_USART3_Init();
  /* USER CODE BEGIN 2 */
  app_drive_straight(); /* 直行模式: 仅陀螺仪角度环, 串口调 PID */
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    app_key_scan();        /* KEY1=总闸 / LED2/3 指示 */
    app_imu_periodic();    /* MPU6050 初始化轮询 / 数据采样 / 姿态解算 */
    app_track_periodic();  /* 循迹更新(未接线始终白, 环已禁用, 无副作用) */
    app_oled_periodic();   /* OLED 角度环状态页(I2C阻塞, 500ms一次) */

    if (s_pid_line_ready)  /* 上位机一行命令到齐，主循环统一解析 */
    {
        s_pid_line_ready = 0;
        app_parse_line((const char *)s_pid_rx_buf);
    }
    HAL_Delay(2);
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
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
/**
  * @brief USART 接收完成回调(ISR 上下文)：攒 PID 上位机命令的一行字节。
  *        只把字节塞进缓冲并置"行就绪"标记，由主循环串行解析+回显。
  */
void HAL_USART_RxCpltCallback(USART_HandleTypeDef *husart)
{
    if (husart->Instance == USART3)
    {
        app_pid_rx_byte(s_pid_rx_byte);
        HAL_USART_Receive_IT(&husart3, &s_pid_rx_byte, 1U);  /* 继续接收 */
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