#include "mode.h"
#include "main.h"
#include "tim.h"
#include "imu_ahrs.h"
#include "mixer.h"
#include "control_loop.h"
#include "loop_registry.h"
#include "parking.h"
#include "key.h"
#include "rx_ring.h"
#include <string.h>
#include <stdio.h>

/*
 * 模式模块实现 (User/mode.c)。
 *
 * 管理模式0~6 完整业务逻辑, 与芯片驱动层(main.c)解耦:
 *   - main.c 只负责外围初始化 / 电机PWM / 控制调度 / 串口收发 / 按键扫描 / OLED
 *   - 本文件只负责七模式状态机 + K230 指令解析 + 停车入库/出库原语调度
 *
 * 驱动原语(电机写 / PID串口写 / K230串口写)由 main() 调 mode_init 注入;
 * 电机总闸 s_motor_enable 归本文件所有, main.c 的 app_motor_write 经
 * mode_get_motor_enable() 读它做输出门控。
 *
 * 架构说明: 各模式状态机均为"非阻塞"实现, 用 HAL_GetTick 计时,
 * 在主循环由 mode_periodic() 逐节拍驱动, 不阻塞其他模块调度。
 */

/* ============================================================================
 * 1) 驱动层注入的原语 + 电机总闸
 * ========================================================================== */

static mode_motor_write_fn s_drv_motor     = 0;
static mode_tx_fn          s_drv_pid_tx    = 0;
static mode_tx_fn          s_drv_k230_tx   = 0;   /* 原K230(USART3)发送 */
static mode_tx_fn          s_drv_k230_go_tx = 0;  /* 新增K230(USART2)发送 */

static uint8_t s_motor_enable = 0;   /* 上电默认关闸, PWM 全部输出 0(安全) */

/* ============================================================================
 * 2) K230 视觉串口(USART2) 收发 + 模拟数据源(测试用, 保留可切回)
 *    正式通信: K230_SERIAL_COMM=1(mode.h), USART2 中断逐字节接收, 主循环攒帧解析,
 *              命中 "STOP"/"GO" 关键字置位对应指令标志驱动模式状态机。
 *    接入前调试: K230_SERIAL_COMM=0 时, 以下 K230_SIM_* 宏生效, 用"延时到自动置位"
 *              模拟收到 K230 的 STOP/GO 指令。整套模拟代码保留无需删除。
 * ========================================================================== */

#if !K230_SERIAL_COMM
/* 模拟 K230 指令到达的延时(ms), 按实测手感调整 */
#define K230_SIM_GO_MS     2000U   /* 模式5: 按下KEY12后延时, 模拟收到K230发车指令 */
#define K230_SIM_STOP_MS   12000U  /* 各模式: 直行后延时, 模拟收到K230停车指令       */
#endif /* !K230_SERIAL_COMM */

#if K230_SERIAL_COMM   /* ---- K230 串口接收: 中断入环, 主循环组帧(修 U04/U05) ---- */

#define K230_LINE_MAX    96U     /* 单行最大正文长度(含结尾 NUL) */
#define K230_STOP_KW     "STOP"  /* K230 停车指令关键字(按实际协议修改) */
#define K230_GO_KW       "GO"    /* K230 发车指令关键字(模式5等待发车)   */

/* 静态初始化: 在 mode_init() 之前就可能收到字节(main.c 先开了 USART2 接收),
 * 所以环必须在第一次中断之前就是有效状态。 */
static uint8_t   s_k230_ring_buf[512];   /* ISR 写入, 主循环读出 */
static rx_ring_t s_k230_ring =
{
    s_k230_ring_buf, (uint16_t)sizeof(s_k230_ring_buf), 0U, 0U, 0U
};
static char      s_k230_line[K230_LINE_MAX];
static line_rx_t s_k230_rx =
{
    &s_k230_ring, s_k230_line, (uint16_t)K230_LINE_MAX, 0U, 0U, 0U, 0U
};

/* ---- 新增K230(USART2): 只负责回传"发车指令"(GO), 与原K230(USART3)各用各的环 ---- */
static uint8_t   s_k230_go_buf[128];   /* ISR 写入, 主循环读出 */
static rx_ring_t s_k230_go_ring =
{
    s_k230_go_buf, (uint16_t)sizeof(s_k230_go_buf), 0U, 0U, 0U
};
static char      s_k230_go_line[K230_LINE_MAX];
static line_rx_t s_k230_go_rx =
{
    &s_k230_go_ring, s_k230_go_line, (uint16_t)K230_LINE_MAX, 0U, 0U, 0U, 0U
};

#endif /* K230 串口收发 */

static volatile uint8_t s_k230_stop  = 0;   /* 1: 收到 K230(USART3)停车指令(或模拟延时到) */
static volatile uint8_t s_k230_go    = 0;   /* 1: 收到 K230(USART3)发车指令(或模拟延时到) */
static volatile uint8_t s_k230_go2   = 0;   /* 1: 收到新增K230(USART2)发车指令(模式5用) */

/* 模式6: K230 发来的库位信息中识别到的数字, 依次追加, 停车后供 OLED 打印 */
static char    s_k230_slot_text[16];
static uint8_t s_k230_slot_len = 0;

/* ============================================================================
 * 3) 各模式状态机变量
 * ========================================================================== */

#define MODE0_LAUNCH_DELAY_MS  500U   /* 模式0: 按下 KEY12 后延时 0.5s 再发车 */
#define MODE0_PAUSE_MS         5000U  /* 模式0: 倒车入库完成后停 5s 再出库    */
#define MODE1_LAUNCH_DELAY_MS  500U   /* 模式1: 按下 KEY12 后延时 0.5s 再发车 */
#define MODE1_PAUSE_MS         5000U  /* 模式1: 侧方入库完成后停 5s 再出库  */
#define MODE2_LAUNCH_DELAY_MS  500U   /* 模式2: 按下 KEY12 后延时 0.5s 再发车 */
#define MODE2_DRIVE1_MS        4500U  /* 模式2: 首段直行 4.5s (K230 采集库位信息) */
#define MODE2_HOLD_MS          1000U  /* 模式2: 随行后停 1s (K230 下发库位信息并停止工作) */
#define MODE2_BACK_MS          4500U  /* 模式2: 倒车 4.5s 回起点 */
#define MODE2_INFO_TIMEOUT_MS  2000U  /* 模式2: 回起点后等待库位状态行(S:xxxxxx)齐全的超时; 超时直接失败报警, 不静默按禁 */
#define MODE3_LAUNCH_DELAY_MS  500U   /* 模式3: 按下 KEY12 后延时 0.5s 再发车 */
#define MODE3_PAUSE_MS         1500U  /* 模式3: 每次入库完成后停 1.5s 再出库  */
#define MODE4_LAUNCH_DELAY_MS  500U   /* 模式4: 按下 KEY12 后延时 0.5s 再发车 */
#define MODE5_LAUNCH_DELAY_MS  7000U  /* 模式5: 按下 KEY12 后延时 7s 再发车(新逻辑, 不再等K230) */
#define MODE5_PAUSE_MS         1500U  /* 模式5(新): 入库逻辑同模式0, 停稳停顿用 MODE0_PAUSE_MS, 本宏仅供旧逻辑留档 */
#define MODE6_LAUNCH_DELAY_MS  500U   /* 模式6: 按下 KEY12 后延时 0.5s 再发车 */
#define MODE6_ALARM_MS         1000U  /* 模式6: 最后停车后的声光提示(蜂鸣器鸣1s, LED2亮) */
#define MODE_ALERT_ON_MS        250U  /* 停车过程声光提示: 单次鸣响时长 */
#define MODE_PARK_ALERT_MS     1000U  /* 停车过程声光提示: 泊入前/出库后的停顿总时长 */

typedef enum
{
    MODE2_PHASE_DRIVE1 = 0,   /* 模式2: 首段直行4.5s, K230采集库位信息 */
    MODE2_PHASE_HOLD,         /* 模式2: 停1s, K230下发库位信息并停止工作 */
    MODE2_PHASE_BACK,         /* 模式2: 倒车4.5s回起点 */
    MODE2_PHASE_DECIDE,       /* 模式2: 判定目标点位(信息齐全或超时) */
    MODE2_PHASE_DRIVE2        /* 模式2: 再发车直行, 等K230停车指令后入库 */
} mode2_phase_t;

typedef enum
{
    MODE3_PHASE_DRIVE1 = 0,   /* 模式3: 首段直行, 等第一次停车指令 */
    MODE3_PHASE_DRIVE2        /* 模式3: 出库后第二段直行, 等第二次停车指令 */
} mode3_phase_t;

/* 模式0 = 选目标编号 -> 延时0.5s发车 -> 收STOP停 -> 倒车入库 -> 停5s -> 倒车区出库 */
static volatile uint8_t s_mode0_running  = 0;
static volatile uint8_t s_mode0_launched = 0;
static volatile uint8_t s_mode0_done     = 0;
static uint32_t  s_mode0_launch_ms = 0;

/* 模式1 = 选目标编号 -> 延时0.5s发车 -> 收STOP停 -> 侧方入库 -> 停1.5s -> 侧方区出库 */
static volatile uint8_t s_mode1_running  = 0;
static volatile uint8_t s_mode1_launched = 0;
static volatile uint8_t s_mode1_done     = 0;
static uint32_t  s_mode1_launch_ms = 0;

/* 模式2 = 发车直行4.5s(K230采集)->停1s收信息->倒车4.5s回起点->判目标点位->
 *  发目标给K230并提示开始->再发车->收STOP停->按目标选倒车入库/侧方停车 */
static volatile uint8_t s_mode2_running  = 0;
static volatile uint8_t s_mode2_launched = 0;
static volatile uint8_t s_mode2_done     = 0;
static uint32_t  s_mode2_launch_ms = 0;   /* 0.5s 延时基准 */
static mode2_phase_t s_mode2_phase   = MODE2_PHASE_DRIVE1;
static uint32_t  s_mode2_t0          = 0;   /* 当前阶段计时基准 */
static uint8_t   s_mode2_input       = 1;   /* 用户输入(1~3, KEY_GetSlot()+1) */
static uint8_t   s_mode2_target      = 0;   /* 判定的目标点位 1~4 */
static uint8_t   s_mode2_slot_known  = 0;   /* 已收到的点位状态位图 bit0~2 */
static uint8_t   s_mode2_slot_st[3]  = {0,0,0}; /* 点位1/2/3: 1=空 2=禁 0=未知 */

/* 模式3 = 编号1->11确认->编号2 -> 延时0.5s发车 -> 第一次倒车入库/出库 -> 第二次侧方入库/出库 */
static volatile uint8_t s_mode3_running  = 0;
static volatile uint8_t s_mode3_launched = 0;
static volatile uint8_t s_mode3_done     = 0;
static mode3_phase_t    s_mode3_phase    = MODE3_PHASE_DRIVE1;
static uint32_t  s_mode3_launch_ms = 0;   /* 延时基准 */
#if !K230_SERIAL_COMM
static uint32_t  s_mode3_run_ms    = 0;   /* 第二段直行: 模拟停车计时基准 */
#endif

/* 模式4 = 选目标编号 -> 延时0.5s发车 -> 先倒车区出库 -> 直行 -> 收STOP停 -> 侧方停车 */
static volatile uint8_t s_mode4_running  = 0;
static volatile uint8_t s_mode4_launched = 0;
static volatile uint8_t s_mode4_done     = 0;
static uint32_t  s_mode4_launch_ms = 0;   /* 延时基准 */
#if !K230_SERIAL_COMM
static uint32_t  s_mode4_exit_ms   = 0;   /* 出库完成时刻: 模拟停车计时基准 */
#endif

/* 模式5 = 选目标编号 -> KEY12只发信息 -> 等K230 GO -> 直行 -> 收STOP停 -> 倒车入库 -> 停1.5s -> 倒车区出库 */
static volatile uint8_t s_mode5_running  = 0;
static volatile uint8_t s_mode5_launched = 0;
static volatile uint8_t s_mode5_done     = 0;
static uint32_t  s_mode5_launch_ms = 0;   /* KEY12按下时刻 */
#if !K230_SERIAL_COMM
static uint32_t  s_mode5_go_ms     = 0;   /* 收到GO时刻: 模拟停车计时基准 */
#endif

/* 模式6 = KEY12延时0.5s发车 -> 保持直行 -> 收STOP停 -> 结束(OLED打印识别数字) */
static volatile uint8_t s_mode6_running  = 0;
static volatile uint8_t s_mode6_launched = 0;
static volatile uint8_t s_mode6_done     = 0;
static uint32_t  s_mode6_launch_ms = 0;

/* ============================================================================
 * 4) 内部工具函数
 * ========================================================================== */

static void mode_pid_tx(const char *str)
{
    if (s_drv_pid_tx)
        s_drv_pid_tx(str);
}

static void mode_k230_tx(const char *str)
{
#if K230_SERIAL_COMM
    /* 正式通信: 向 K230 真实下发目标库位等信息 */
    if (s_drv_k230_tx)
        s_drv_k230_tx(str);
#else
    (void)str;
    (void)s_drv_k230_tx;   /* 模拟模式: 不发送, 只保留调试回显 */
#endif
}

/* 向新增K230(USART2)发送: 只下发当前模式, 不下发目标(模式5专用) */
static void mode_k230_go_tx(const char *str)
{
#if K230_SERIAL_COMM
    if (s_drv_k230_go_tx)
        s_drv_k230_go_tx(str);
#else
    (void)str;
    (void)s_drv_k230_go_tx;   /* 模拟模式: 不发送 */
#endif
}

uint8_t mode_get_motor_enable(void)
{
    return s_motor_enable;
}

void mode_set_motor_enable(uint8_t on)
{
    s_motor_enable = (uint8_t)(on ? 1U : 0U);
    if (s_motor_enable)
    {
        IMU_AHRS_TurnAngle_Reset();   /* 合闸发车/恢复直行: 以当前车头为新航向基准 0° */
        loop_reset(&g_loop_angle);    /* 同步清零角度环 PID 状态(与上电发车初始态一致),
                                        避免停车期间残差航向把积分/上一拍误差喂满,
                                        导致出库后直行开闸第一拍就带出满量程转向乱走 */
    }
}

/* 停车(关闸+四轮归零+熄灭LED1), 供各模式状态机复用 */
static void mode_car_halt(void)
{
    mode_set_motor_enable(0);
    HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_RESET);
    if (s_drv_motor)
    {
        s_drv_motor(WHEEL_MOTOR_LEFT,       0U);
        s_drv_motor(WHEEL_MOTOR_RIGHT,      0U);
        s_drv_motor(WHEEL_MOTOR_LEFT_REAR,  0U);
        s_drv_motor(WHEEL_MOTOR_RIGHT_REAR, 0U);
    }
}

/* 蜂鸣器驱动方式(按实车硬件定, 不靠串口调试, 改这里 + 重编译):
 *   1 = TIM5_CH2 输出常高电平(占空比 100%) -> 有源蜂鸣器(内部自带振荡, 通电就响)
 *   0 = TIM5_CH2 输出 ~2.7kHz 方波(50%)    -> 无源/压电蜂鸣器
 * 实车用的是有源蜂鸣器, 所以默认 1 */
#define BUZZER_DRIVE_DC   1

static void mode_alert(uint8_t on)
{
    if (on)
    {
#if BUZZER_DRIVE_DC
        __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_2, htim5.Instance->ARR + 1U);
#else
        __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_2, 185U);                /* 50% 方波 */
#endif
        if (HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_2) != HAL_OK)
        {
            (void)HAL_TIM_PWM_Stop(&htim5, TIM_CHANNEL_2);
            (void)HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_2);
        }

        HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET);
    }
    else
    {
        (void)HAL_TIM_PWM_Stop(&htim5, TIM_CHANNEL_2);
        __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_2, 185U);
        HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_RESET);
    }
}

/* 声光提示(泊入前/出库后): 停顿 hold_ms, 其中鸣响一次(蜂鸣+LED2 短亮) */
static void mode_alert_pause(uint32_t hold_ms)
{
    mode_alert(1);                              /* 蜂鸣 + LED2 亮 */
    HAL_Delay(MODE_ALERT_ON_MS);                /* 鸣响一次 */
    mode_alert(0);                              /* 关声光 */
    if (hold_ms > MODE_ALERT_ON_MS)
        HAL_Delay(hold_ms - MODE_ALERT_ON_MS);  /* 补足停顿 */
}

/* 声光提示(泊入完成停稳后): LED2 点亮保持 hold_ms(保证 ≥1s), 鸣响一次 */
static void mode_alert_parked(uint32_t hold_ms)
{
    mode_alert(1);                              /* 蜂鸣 + LED2 亮 */
    HAL_Delay(MODE_ALERT_ON_MS);                /* 鸣响一次 */
    (void)HAL_TIM_PWM_Stop(&htim5, TIM_CHANNEL_2);   /* 停蜂鸣, LED2 保持亮 */
    if (hold_ms > MODE_ALERT_ON_MS)
        HAL_Delay(hold_ms - MODE_ALERT_ON_MS);  /* LED2 保持点亮 */
    mode_alert(0);                              /* 熄灯 */
}

/* ============================================================================
 * 5) K230 指令解析 + 库位信息发送
 *    正式通信(K230_SERIAL_COMM=1): 解析器启用, USART2 中断逐字节攒帧,
 *    主循环 mode_periodic 内按行解析并置位指令标志。
 * ========================================================================== */

#if K230_SERIAL_COMM   /* ---- K230 串口接收解析(正式通信启用) ---- */

/* 区域内字符串比对: seg[0,n) 与 s 完全一致返回1 */
static uint8_t mode_k230_word_cmp(const char *seg, uint8_t n, const char *s)
{
    uint8_t k = 0;

    while (s[k] != '\0')
    {
        if (k >= n || seg[k] != s[k])
            return 0;
        k++;
    }
    return (k == n) ? 1 : 0;
}

/* K230 串口逐字节接收入口(ISR 上下文): 只入环, 组帧在主循环 */
void mode_rx_k230_byte(uint8_t byte)
{
    rx_ring_push(&s_k230_ring, byte);
}

/* 新增K230(USART2) 逐字节接收入口(ISR 上下文): 只入环, 组帧在主循环 */
void mode_rx_k230_go_byte(uint8_t byte)
{
    rx_ring_push(&s_k230_go_ring, byte);
}

/* 模式6: 从 K230 库位信息行中依次提取数字字符, 追加到 OLED 打印缓冲 */
static void mode_k230_collect_digits(const char *line)
{    const char *p = line;

    while (*p && (s_k230_slot_len < (uint8_t)(sizeof(s_k230_slot_text) - 1U)))
    {
        if (*p >= '0' && *p <= '9')
            s_k230_slot_text[s_k230_slot_len++] = *p;
        p++;
    }
    s_k230_slot_text[s_k230_slot_len] = '\0';
}

/* 模式2: 从 K230 库位状态行中解析点位1/2/3 的 空/禁 状态。
 * 协议(见 K230_COMM_PROTOCOL.md): 行内出现连续恰好6个 '0'~'2' 字符,
 * 顺序固定 A~F(点位1=A, 点位2=B, 点位3=C), 6位之后的是 D/E/F 不参与本模式。
 *   '0' = 空位(可停)   '1' = 有模型车(禁停)   '2' = 锥桶(禁停)。
 * 形如 "S:012000" / "S:212000" / "202000"。 */
static void mode_k230_parse_slot_states(const char *line)
{
    const char *p = line;
    const char *seg = NULL;
    uint8_t    n = 0;

    if (!line)
        return;

    /* 扫描出第一个连续恰好6个 '0'~'2' 的片段 */
    while (*p)
    {
        if (*p >= '0' && *p <= '2')
        {
            seg = p;                      /* 可能是状态段起点, 暂记 */
            n   = 0;
            while (p[n] >= '0' && p[n] <= '2')
                n++;
            if (n >= 6)
                break;                    /* 连续数字达到6位, 视为状态行 */
            p += n;                       /* 不足6位: 跳过继续找 */
        }
        else
        {
            seg = NULL;
            n   = 0;
            p++;
        }
    }
    if (n < 6)                            /* 整行未找到6位数字 -> 非状态行 */
        return;

    /* 取前3位 => 点位1/2/3(A/B/C); 0=空, 1/2=禁 */
    {
        uint8_t i;
        for (i = 0; i < 3; i++)
        {
            s_mode2_slot_st[i] = (seg[i] == '0') ? 1U : 2U;
            s_mode2_slot_known |= (uint8_t)(1U << i);
        }
    }
}

/* K230 一行指令解析: 逐词匹配 GO/STOP 关键字(避免 "GO" 误伤 "STOP"),
 * 其余内容视为库位信息(模式6收集其中数字)。 */
static void mode_k230_parse_line(const char *line)
{
    const char *p = line;
    const char *w;
    uint8_t    is_cmd = 0;

    if (!line)
        return;

    /* 以空白/标点分割单词, 逐词比对指令关键字 */
    while (*p && *p != '\0')
    {
        while (*p && !((*p >= 'A' && *p <= 'Z') || (*p >= 'a' && *p <= 'z')))
            p++;                              /* 跳过非字母 */
        if (*p == '\0')
            break;
        w = p;
        while ((*p >= 'A' && *p <= 'Z') || (*p >= 'a' && *p <= 'z') ||
               (*p >= '0' && *p <= '9'))
            p++;                              /* 单词到下一个非字母停 */

        if (mode_k230_word_cmp(w, (uint8_t)(p - w), K230_GO_KW))
        {
            s_k230_go = 1;                    /* K230 发车指令 -> 模式5启动 */
            is_cmd = 1;
            mode_pid_tx("K230 GO\r\n");
        }
        else if (mode_k230_word_cmp(w, (uint8_t)(p - w), K230_STOP_KW))
        {
            s_k230_stop = 1;                  /* K230 停车指令 -> 各模式停车 */
            is_cmd = 1;
            mode_pid_tx("K230 STOP\r\n");
        }
        if (is_cmd)
            return;
    }

    /* 非指令行: 收集库位信息中的数字(模式6), 并回显到调试串口 */
    mode_k230_collect_digits(line);
    if (s_mode2_running)
        mode_k230_parse_slot_states(line);   /* 模式2: 解析点位1/2/3 空/禁 状态 */
    mode_pid_tx("K230 SLOT ");
    mode_pid_tx(line);
    mode_pid_tx("\r\n");
}

/* 新增K230(USART2) 一行指令解析: 只识别"发车指令"(GO),
 * 收到后由 mode5 向原K230(USART3)转发 GO 启动指令。 */
static void mode_k230_go_parse_line(const char *line)
{
    const char *p = line;
    const char *w;

    if (!line)
        return;

    while (*p && *p != '\0')
    {
        while (*p && !((*p >= 'A' && *p <= 'Z') || (*p >= 'a' && *p <= 'z')))
            p++;                              /* 跳过非字母 */
        if (*p == '\0')
            break;
        w = p;
        while ((*p >= 'A' && *p <= 'Z') || (*p >= 'a' && *p <= 'z') ||
               (*p >= '0' && *p <= '9'))
            p++;                              /* 单词到下一个非字母停 */

        if (mode_k230_word_cmp(w, (uint8_t)(p - w), K230_GO_KW))
        {
            s_k230_go2 = 1;                   /* 新增K230 发车指令 -> 模式5重启发车流程 */
            mode_pid_tx("K230GO2 GO\r\n");
            return;
        }
    }
}

#endif /* K230 串口接收解析 */

/* 发车前把当前模式+目标编号发给 K230(模式0/1/2/4/5):
 * 格式: TARGET:<模式0~6>:<目标编号1~6>\r\n
 * 协议格式可按 K230 端定义调整 */
static void mode_k230_send_target(uint8_t sys_mode, uint8_t slot)
{
    char line[32];

    /* 内部库位 0~5 -> 对外编号 1~6 */
    snprintf(line, sizeof(line), "TARGET:%d:%d\r\n",
             (int)sys_mode, (int)slot + 1);
    mode_k230_tx(line);
    mode_pid_tx("K230 SEND ");
    mode_pid_tx(line);
}

/* 发车前把当前模式+两个目标编号发给 K230(模式3):
 * 格式: TARGET2:<模式0~6>:<目标编号1~6>:<目标编号1~6>\r\n（协议格式可按 K230 端定义调整） */
static void mode_k230_send_target2(uint8_t sys_mode, uint8_t slot1, uint8_t slot2)
{
    char line[32];

    /* 内部库位 0~5 -> 对外编号 1~6 */
    snprintf(line, sizeof(line), "TARGET2:%d:%d:%d\r\n",
             (int)sys_mode, (int)slot1 + 1, (int)slot2 + 1);
    mode_k230_tx(line);
    mode_pid_tx("K230 SEND ");
    mode_pid_tx(line);
}

/* 出库完成后向 K230 发送"开始"指令(模式3/4): 通知 K230 小车已出库, 可继续检测下发指令 */
static void mode_k230_send_go(void){
    mode_k230_tx("GO\r\n");
    mode_pid_tx("K230 SEND GO\r\n");
}

/* 模式2: 把判定的目标点位(1~4)发给 K230(格式与 TARGET 一致, 点位即编号) */
static void mode2_send_target(void)
{
    char line[32];

    snprintf(line, sizeof(line), "TARGET:2:%d\r\n", (int)s_mode2_target);
    mode_k230_tx(line);
    mode_pid_tx("MODE2 TARGET ");
    mode_pid_tx(line);
}

/* 模式2: 用户输入(1~3) + 点位1/2/3 空/禁状态 -> 目标点位 1~4。
 * 判定表(有车/禁停统称禁, 空位有空):
 *   输入1: 1空->1; 1禁2空->2; 1禁2禁3空->3; 1禁2禁3禁->4
 *   输入2: 1空2禁->1; 2空->2; 1禁2禁3空->3; 其余->4
 *   输入3: 1空2禁3禁->1; 2空3禁->2; 3空->3; 其余->4 */
static uint8_t mode2_pick_target(uint8_t input, uint8_t st1, uint8_t st2, uint8_t st3)
{
    if (input == 1)
    {
        if (st1 == 1) return 1;            /* 1空 */
        if (st2 == 1) return 2;            /* 1禁2空 */
        if (st3 == 1) return 3;            /* 1禁2禁3空 */
        return 4;                          /* 1禁2禁3禁 */
    }
    if (input == 2)
    {
        if (st2 == 1) return 2;            /* 2空(兼容1空2空/1禁2空) */
        if (st1 == 1) return 1;            /* 1空2禁(3空或禁) */
        if (st3 == 1) return 3;            /* 1禁2禁3空 */
        return 4;                          /* 1禁2禁3禁 */
    }
    /* 输入3 */
    if (st3 == 1) return 3;                /* 3空(兼容各组合) */
    if (st2 == 1) return 2;                /* 2空3禁(1空/1禁) */
    if (st1 == 1) return 1;                /* 1空2禁3禁 */
    return 4;                              /* 1禁2禁3禁 */
}

/* ============================================================================
 * 6) 按键回调: KEY12 发车分发(绑定给 key.c) / KEY7 模式切换清理
 * ========================================================================== */

/* 按模式装配控制环: 各模式均用角度环保持直行 */
static void mode_sys_build_loops(void)
{
    int i;

    for (i = 0; i < LOOP_TABLE_SIZE; i++)
        g_loop_table[i]->enabled = 0;

    loop_reg_enable(&g_loop_angle, 1);   /* 直行: 角度环保持航向 */
}

/* 发车动作: 由 KEY12(上电确认)触发, 按当前模式分发执行 */
void mode_key_launch(uint8_t mode, uint8_t slot)
{
    (void)mode;
    (void)slot;

    switch ((key_sys_mode_t)KEY_GetSysMode())
    {
        case KEY_SYS_MODE_0:   /* 模式0: 选目标编号 -> 发K230 -> 延时0.5s发车 -> 倒车入库/出库 */
            s_mode0_running   = 1;
            s_mode0_launched  = 0;
            s_mode0_done      = 0;
            s_k230_stop       = 0;
            s_mode0_launch_ms = HAL_GetTick();
            mode_k230_send_target((uint8_t)KEY_GetSysMode(), (uint8_t)KEY_GetSlot());
            mode_pid_tx("MODE0 ARM\r\n");
            break;

        case KEY_SYS_MODE_1:   /* 模式1: 选目标编号 -> 发K230 -> 延时0.5s发车 -> 侧方入库/出库 */
            s_mode1_running   = 1;
            s_mode1_launched  = 0;
            s_mode1_done      = 0;
            s_k230_stop       = 0;
            s_mode1_launch_ms = HAL_GetTick();
            mode_k230_send_target((uint8_t)KEY_GetSysMode(), (uint8_t)KEY_GetSlot());
            mode_pid_tx("MODE1 ARM\r\n");
            break;

        case KEY_SYS_MODE_2:   /* 模式2: 选目标编号(数字1~3) -> 发K230 -> 延时0.5s发车 */
            s_mode2_running   = 1;
            s_mode2_launched  = 0;
            s_mode2_done      = 0;
            s_mode2_phase     = MODE2_PHASE_DRIVE1;
            s_mode2_t0        = 0;
            s_mode2_input     = (uint8_t)(KEY_GetSlot() + 1U);   /* 输入 1~3 */
            s_mode2_target    = 0;
            s_mode2_slot_known = 0;
            s_mode2_slot_st[0] = 0;
            s_mode2_slot_st[1] = 0;
            s_mode2_slot_st[2] = 0;
            s_k230_stop       = 0;
            s_mode2_launch_ms = HAL_GetTick();
            mode_k230_send_target((uint8_t)KEY_GetSysMode(), (uint8_t)KEY_GetSlot()); /* TARGET:2:<编号1~3> */
            mode_pid_tx("MODE2 ARM\r\n");
            break;

        case KEY_SYS_MODE_3:   /* 模式3: 编号1(11确认)->编号2 -> 发2个K230 -> 延时发车 -> 双次入库/出库 */
            s_mode3_running   = 1;
            s_mode3_launched  = 0;
            s_mode3_done      = 0;
            s_mode3_phase     = MODE3_PHASE_DRIVE1;
            s_k230_stop       = 0;
            s_mode3_launch_ms = HAL_GetTick();
            mode_k230_send_target2((uint8_t)KEY_GetSysMode(),
                                   (uint8_t)(KEY_GetData(0) & 0xFFU), (uint8_t)KEY_GetSlot());
            mode_pid_tx("MODE3 ARM\r\n");
            break;

        case KEY_SYS_MODE_4:   /* 模式4: 选目标编号 -> 发K230 -> 延时发车 -> 先倒车区出库 -> 直行 -> 侧方停车 */
            s_mode4_running   = 1;
            s_mode4_launched  = 0;
            s_mode4_done      = 0;
            s_k230_stop       = 0;
            s_mode4_launch_ms = HAL_GetTick();
            mode_k230_send_target((uint8_t)KEY_GetSysMode(), (uint8_t)KEY_GetSlot());
            mode_pid_tx("MODE4 ARM\r\n");
            break;

        case KEY_SYS_MODE_5:   /* 模式5: 选目标编号 -> 发K230(原:模式+目标, 新:仅模式) -> 等新增K230(USART2)GO后发车 */
            s_mode5_running   = 1;
            s_mode5_launched  = 0;
            s_mode5_done      = 0;
            s_k230_stop       = 0;
            s_k230_go         = 0;
            s_k230_go2        = 0;
            s_mode5_launch_ms = HAL_GetTick();
            mode_k230_send_target((uint8_t)KEY_GetSysMode(), (uint8_t)KEY_GetSlot()); /* 原K230(USART3): 模式+目标 */
            mode_k230_go_tx("MODE5\r\n");                                             /* 新增K230(USART2): 仅当前模式 */
            mode_pid_tx("MODE5 ARM\r\n");
            break;

        default:               /* 模式6(信息获取): 延时0.5s发车, 直行, 收STOP停后结束 */
            s_mode6_running   = 1;
            s_mode6_launched  = 0;
            s_mode6_done      = 0;
            s_k230_stop       = 0;
            s_k230_slot_len   = 0;
            s_k230_slot_text[0] = '\0';
            s_mode6_launch_ms = HAL_GetTick();
            /* 告知 K230 当前是模式6, 随后收集其识别的标志位数字行 */
            mode_k230_tx("MODE6\r\n");
            mode_pid_tx("K230 SEND MODE6\r\n");
            mode_pid_tx("MODE6 ARM\r\n");
            break;
    }
}

/* KEY7 模式切换回调: 安全停车(关闸+清 0) -> 装配新模式控制环 -> 回显模式名 */
void mode_sys_changed(uint8_t mode)
{
    (void)mode;

    /* 切模式一律先中止进行中的流程(模式0~6在途状态复位, 无残留) */
    s_mode0_running  = 0;
    s_mode0_launched = 0;
    s_mode0_done     = 0;

    s_mode1_running  = 0;
    s_mode1_launched = 0;
    s_mode1_done     = 0;

    s_mode2_running  = 0;
    s_mode2_launched = 0;
    s_mode2_done     = 0;
    mode_alert(0);                      /* 切模式: 关掉可能还在响的报警声光 */

    s_mode3_running  = 0;
    s_mode3_launched = 0;
    s_mode3_done     = 0;

    s_mode4_running  = 0;
    s_mode4_launched = 0;
    s_mode4_done     = 0;

    s_mode5_running  = 0;
    s_mode5_launched = 0;
    s_mode5_done     = 0;

    s_mode6_running  = 0;
    s_mode6_launched = 0;
    s_mode6_done     = 0;

    s_k230_stop = 0;
    s_k230_go   = 0;
    s_k230_go2  = 0;

    Mixer_SetReverse(0);   /* 切模式: 差速极性复位(倒车残留标志不带到新模式) */

    /* 切换时有车在动则先安全停车, 避免松手急停/压线 */
    if (s_motor_enable)
    {
        s_motor_enable = 0;
        if (s_drv_motor)
        {
            s_drv_motor(WHEEL_MOTOR_LEFT,       0U);
            s_drv_motor(WHEEL_MOTOR_RIGHT,      0U);
            s_drv_motor(WHEEL_MOTOR_LEFT_REAR,  0U);
            s_drv_motor(WHEEL_MOTOR_RIGHT_REAR, 0U);
        }
    }

    mode_sys_build_loops();   /* 新模式: 角度环装配保持不变 */
    mode_pid_tx("MODE ");
    mode_pid_tx(KEY_GetSysModeText());
    mode_pid_tx("\r\n");
}

/* ============================================================================
 * 7) 各模式状态机
 * ========================================================================== */

/* ---- 模式0: 选目标编号 -> 延时0.5s发车 -> 收STOP停 -> 倒车入库 -> 停5s -> 倒车区出库 ---- */
static void mode0_step(void)
{
    uint32_t now = HAL_GetTick();

    if (!s_mode0_running)
        return;

    if (!s_mode0_launched)
    {
        if ((now - s_mode0_launch_ms) >= MODE0_LAUNCH_DELAY_MS)
        {
            /* 延时到: 锁定航向发车 */
            g_target_yaw = 0;
            s_mode0_launched = 1;
            mode_set_motor_enable(1);
            HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_SET);
            Mixer_SetBaseSpeed(STRAIGHT_BASE_LOW);
            mode_pid_tx("MODE0 RUN\r\n");
        }
        return;
    }

#if !K230_SERIAL_COMM
    if ((now - s_mode0_launch_ms) >= (MODE0_LAUNCH_DELAY_MS + K230_SIM_STOP_MS))
        s_k230_stop = 1;
#endif

    if (s_k230_stop)
    {
        s_k230_stop = 0;
        mode_car_halt();            /* 停车 */
        mode_pid_tx("MODE0 PARK\r\n");

        mode_alert_pause(MODE_PARK_ALERT_MS);  /* 泊入前: 停顿1s + 鸣响一次 */

        mode_set_motor_enable(1);
        parking_reverse_enter();    /* 倒车入库(阻塞: 独立旋转+倒车) */
        mode_car_halt();

        mode_alert_parked(MODE0_PAUSE_MS);  /* 停稳后: 指示灯亮(含原5s停顿) + 鸣响一次 */

        mode_set_motor_enable(1);
        parking_reverse_exit();     /* 倒车区出库(阻塞) */
        mode_car_halt();

        mode_alert_pause(MODE_PARK_ALERT_MS);  /* 出库后: 停顿1s + 鸣响一次 */

        s_mode0_done    = 1;
        s_mode0_running = 0;
        mode_pid_tx("MODE0 DONE\r\n");
    }
}

/* ---- 模式1: 选目标编号 -> 延时0.5s发车 -> 收STOP停 -> 侧方入库 -> 停1.5s -> 侧方区出库 ---- */
static void mode1_step(void)
{
    uint32_t now = HAL_GetTick();

    if (!s_mode1_running)
        return;

    if (!s_mode1_launched)
    {
        if ((now - s_mode1_launch_ms) >= MODE1_LAUNCH_DELAY_MS)
        {
            g_target_yaw = 0;
            s_mode1_launched = 1;
            mode_set_motor_enable(1);
            HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_SET);
            Mixer_SetBaseSpeed(STRAIGHT_BASE_LOW);
            mode_pid_tx("MODE1 RUN\r\n");
        }
        return;
    }

#if !K230_SERIAL_COMM
    if ((now - s_mode1_launch_ms) >= (MODE1_LAUNCH_DELAY_MS + K230_SIM_STOP_MS))
        s_k230_stop = 1;
#endif

    if (s_k230_stop)
    {
        s_k230_stop = 0;
        mode_car_halt();            /* 停车 */
        mode_pid_tx("MODE1 PARK\r\n");

        mode_alert_pause(MODE_PARK_ALERT_MS);  /* 泊入前: 停顿1s + 鸣响一次 */

        mode_set_motor_enable(1);
        parking_side_enter();       /* 侧方入库(阻塞) */
        mode_car_halt();

        mode_alert_parked(MODE1_PAUSE_MS);  /* 停稳后: 指示灯亮(含原停5s) + 鸣响一次 */

        mode_set_motor_enable(1);
        parking_side_exit();        /* 侧方区出库(阻塞) */
        mode_car_halt();

        mode_alert_pause(MODE_PARK_ALERT_MS);  /* 出库后: 停顿1s + 鸣响一次 */

        s_mode1_done    = 1;
        s_mode1_running = 0;
        mode_pid_tx("MODE1 DONE\r\n");
    }
}

/* ---- 模式2: 发车直行4.5s(K230采集)->停1s收信息->倒车4.5s回起点->判定目标点位->
 *   发目标给K230并提示开始->再发车->收STOP停->目标1/2/3倒车入库 / 4侧方停车 ---- */
static void mode2_step(void)
{
    uint32_t now = HAL_GetTick();

    if (!s_mode2_running)
        return;

    if (!s_mode2_launched)   /* ---- 启动延时后首段发车直行 ---- */
    {
        if ((now - s_mode2_launch_ms) >= MODE2_LAUNCH_DELAY_MS)
        {
            g_target_yaw = 0;
            parking_set_drive_dir(1);
            s_mode2_launched = 1;
            s_mode2_phase    = MODE2_PHASE_DRIVE1;
            s_mode2_t0       = HAL_GetTick();
            mode_set_motor_enable(1);
            HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_SET);
            Mixer_SetBaseSpeed(STRAIGHT_BASE);   /* 采集段: 模式6速度 */
            mode_pid_tx("MODE2 RUN1\r\n");
        }
        return;
    }

    if (s_mode2_phase == MODE2_PHASE_DRIVE1)   /* ---- 首段直行 4.5s, K230采集库位信息 ---- */
    {
        if ((now - s_mode2_t0) >= MODE2_DRIVE1_MS)
        {
            mode_car_halt();          /* 直行结束停车 */
            mode_pid_tx("MODE2 HOLD\r\n");
            s_mode2_phase = MODE2_PHASE_HOLD;
            s_mode2_t0    = HAL_GetTick();
        }
        return;
    }

    if (s_mode2_phase == MODE2_PHASE_HOLD)     /* ---- 停 1s: K230下发库位信息并停止工作 ---- */
    {
        if ((now - s_mode2_t0) >= MODE2_HOLD_MS)
        {
            mode_pid_tx("MODE2 BACK\r\n");
            s_mode2_phase = MODE2_PHASE_BACK;
            s_mode2_t0    = HAL_GetTick();
            g_target_yaw  = 0;
            parking_set_drive_dir(0);           /* 反向: 倒车回起点 */
            Mixer_SetReverse(1);                /* 倒车: 差速反号, 保证角度环纠偏方向正确 */
            mode_set_motor_enable(1);
            HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_SET);
            Mixer_SetBaseSpeed(STRAIGHT_BASE);   /* 采集段: 模式6速度 */
        }
        return;
    }

    if (s_mode2_phase == MODE2_PHASE_BACK)     /* ---- 倒车 4.5s 回起点 ---- */
    {
        if ((now - s_mode2_t0) >= MODE2_BACK_MS)
        {
            mode_car_halt();          /* 回到起点停车 */
            Mixer_SetReverse(0);      /* 倒车结束: 差速恢复前进极性 */
            parking_set_drive_dir(1); /* 方向复位为前进 */
            mode_pid_tx("MODE2 DECIDE\r\n");
            s_mode2_phase = MODE2_PHASE_DECIDE;
            s_mode2_t0    = HAL_GetTick();
        }
        return;
    }

    if (s_mode2_phase == MODE2_PHASE_DECIDE)   /* ---- 判定目标点位 ---- */
    {
        uint8_t st[3];
        uint8_t i;

        /* 等三个点位信息齐全;
         * 超时仍未收齐 -> 直接失败停机(声光报警), 绝不静默按"禁"走错位。 */
        if ((s_mode2_slot_known != 0x07U) &&
            ((now - s_mode2_t0) >= MODE2_INFO_TIMEOUT_MS))
        {
            mode_pid_tx("MODE2 SLOT-ERR\r\n");
            mode_alert_pause(MODE_ALERT_ON_MS);   /* 报警一次(蜂鸣+LED2) */
            s_mode2_done    = 1;
            s_mode2_running = 0;
            mode_pid_tx("MODE2 FAIL\r\n");
            return;
        }

        if (s_mode2_slot_known != 0x07U)
            return;                             /* 信息未齐, 继续等待 */

        /* 按 输入(1~3)+点位状态 判定目标点位 1~4 */
        for (i = 0; i < 3; i++)
            st[i] = s_mode2_slot_st[i];
        s_mode2_target = mode2_pick_target(s_mode2_input, st[0], st[1], st[2]);
        mode2_send_target();                    /* 目标点位发给K230 */
        mode_k230_send_go();                    /* 提示K230开始工作 */

#if !K230_SERIAL_COMM
        s_mode2_t0 = HAL_GetTick();             /* 模拟停车指令计时基准 */
#endif
        /* 再次发车直行, 等 K230 停车指令 */
        s_mode2_phase = MODE2_PHASE_DRIVE2;
        g_target_yaw  = 0;
        s_k230_stop   = 0;
        parking_set_drive_dir(1);
        mode_set_motor_enable(1);
        HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_SET);
        Mixer_SetBaseSpeed(STRAIGHT_BASE_LOW);
        mode_pid_tx("MODE2 RUN2\r\n");
        return;
    }

    /* ---- 再发车直行: 等停车指令 ---- */
#if !K230_SERIAL_COMM
    if ((now - s_mode2_t0) >= K230_SIM_STOP_MS)
        s_k230_stop = 1;
#endif
    if (s_k230_stop)
    {
        s_k230_stop = 0;
        mode_car_halt();            /* 停车 */
        mode_pid_tx("MODE2 PARK\r\n");

        mode_alert_pause(MODE_PARK_ALERT_MS);  /* 泊入前: 停顿1s + 鸣响一次 */

        mode_set_motor_enable(1);
        if (s_mode2_target == 4U)
            parking_side_enter();     /* 目标点位4: 侧方停车 */
        else
            parking_reverse_enter();  /* 目标点位1/2/3: 倒车入库 */
        mode_car_halt();

        mode_alert_parked(MODE_PARK_ALERT_MS);  /* 停稳后: 指示灯亮1s + 鸣响一次 */

        s_mode2_done    = 1;
        s_mode2_running = 0;
        mode_pid_tx("MODE2 DONE\r\n");
    }
}

/* ---- 模式3: 编号1->11确认->编号2 -> 延时0.5s发车 -> 第一次倒车入库/出库 -> 第二次侧方入库/出库 ---- */
static void mode3_step(void)
{
    uint32_t now = HAL_GetTick();

    if (!s_mode3_running)
        return;

    if (!s_mode3_launched)
    {
        if ((now - s_mode3_launch_ms) >= MODE3_LAUNCH_DELAY_MS)
        {
            g_target_yaw = 0;
            parking_set_drive_dir(1);
            s_mode3_launched = 1;
            s_mode3_phase    = MODE3_PHASE_DRIVE1;
            mode_set_motor_enable(1);
            HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_SET);
            Mixer_SetBaseSpeed(STRAIGHT_BASE_LOW);
            mode_pid_tx("MODE3 RUN1\r\n");
        }
        return;
    }

    if (s_mode3_phase == MODE3_PHASE_DRIVE1)   /* ---- 第一段直行: 等第一次停车 ---- */
    {
#if !K230_SERIAL_COMM
        if ((now - s_mode3_launch_ms) >= (MODE3_LAUNCH_DELAY_MS + K230_SIM_STOP_MS))
            s_k230_stop = 1;
#endif
        if (s_k230_stop)
        {
            s_k230_stop = 0;
            mode_car_halt();            /* 第一次停车 */
            mode_pid_tx("MODE3 PARK1\r\n");

            mode_alert_pause(MODE_PARK_ALERT_MS);  /* 泊入前: 停顿1s + 鸣响一次 */

            mode_set_motor_enable(1);
            parking_reverse_enter();    /* 第一次: 倒车入库 */
            mode_car_halt();

            mode_alert_parked(MODE3_PAUSE_MS);  /* 停稳后: 指示灯亮(含原停放1.5s) + 鸣响一次 */

            mode_set_motor_enable(1);
            parking_reverse_exit();     /* 倒车区出库 */
            parking_set_drive_dir(1);
            mode_car_halt();

            mode_alert_pause(MODE_PARK_ALERT_MS);  /* 出库后: 停顿1s + 鸣响一次 */

            mode_k230_send_go();        /* 出库完成: 通知 K230 开始检测, 然后前行 */

            /* 出库后接第二段直行, 等第二次停车指令 */
            s_mode3_phase  = MODE3_PHASE_DRIVE2;
#if !K230_SERIAL_COMM
            s_mode3_run_ms = HAL_GetTick();     /* 第二段直行: 模拟停车计时基准 */
#endif
            mode_set_motor_enable(1);
            HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_SET);
            Mixer_SetBaseSpeed(STRAIGHT_BASE_LOW);
            mode_pid_tx("MODE3 RUN2\r\n");
        }
        return;
    }

    /* ---- 第二段直行: 等第二次停车 ---- */
#if !K230_SERIAL_COMM
    if ((now - s_mode3_run_ms) >= K230_SIM_STOP_MS)
        s_k230_stop = 1;
#endif
    if (s_k230_stop)
    {
        s_k230_stop = 0;
        mode_car_halt();            /* 第二次停车 */
        mode_pid_tx("MODE3 PARK2\r\n");

        mode_alert_pause(MODE_PARK_ALERT_MS);  /* 泊入前: 停顿1s + 鸣响一次 */

        mode_set_motor_enable(1);
        parking_mode3_side_enter(); /* 第二次: 侧方入库(倒车时间加长) */
        mode_car_halt();

        mode_alert_parked(MODE3_PAUSE_MS);  /* 停稳后: 指示灯亮(含原停放1.5s) + 鸣响一次 */

        mode_set_motor_enable(1);
        parking_mode3_side_exit();  /* 侧方区出库(与入库镜像) */
        mode_car_halt();

        mode_alert_pause(MODE_PARK_ALERT_MS);  /* 出库后: 停顿1s + 鸣响一次 */

        s_mode3_done    = 1;
        s_mode3_running = 0;
        mode_pid_tx("MODE3 DONE\r\n");
    }
}

/* ---- 模式4: 选目标编号 -> 延时0.5s发车 -> 先倒车区出库 -> 直行 -> 收STOP停 -> 侧方停车 ---- */
static void mode4_step(void)
{
    uint32_t now = HAL_GetTick();

    if (!s_mode4_running)
        return;

    if (!s_mode4_launched)
    {
        if ((now - s_mode4_launch_ms) >= MODE4_LAUNCH_DELAY_MS)
        {
            g_target_yaw = 0;
            s_mode4_launched = 1;
            mode_set_motor_enable(1);
            parking_mode4_exit();        /* 先执行倒车区出库(倒2s→逆60°→进0.6s→逆30°) */
            parking_set_drive_dir(1);
#if !K230_SERIAL_COMM
            s_mode4_exit_ms  = HAL_GetTick();
#endif
            mode_car_halt();
            mode_pid_tx("MODE4 EXIT\r\n");

            mode_alert_pause(MODE_PARK_ALERT_MS);  /* 出库后: 停顿1s + 鸣响一次 */

            mode_k230_send_go();         /* 出库完成: 通知 K230 开始检测, 然后前行 */

            /* 出库后直行, 等 K230 停车指令 */
            mode_set_motor_enable(1);
            HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_SET);
            Mixer_SetBaseSpeed(STRAIGHT_BASE_LOW);
            mode_pid_tx("MODE4 RUN\r\n");
        }
        return;
    }

#if !K230_SERIAL_COMM
    if ((now - s_mode4_exit_ms) >= K230_SIM_STOP_MS)
        s_k230_stop = 1;
#endif

    if (s_k230_stop)
    {
        s_k230_stop = 0;
        mode_car_halt();            /* 停车 */
        mode_pid_tx("MODE4 PARK\r\n");

        mode_alert_pause(MODE_PARK_ALERT_MS);  /* 泊入前: 停顿1s + 鸣响一次 */

        mode_set_motor_enable(1);
        parking_side_enter();       /* 侧方停车 */
        mode_car_halt();

        mode_alert_parked(MODE_PARK_ALERT_MS);  /* 停稳后: 指示灯亮1s + 鸣响一次 */

        s_mode4_done    = 1;
        s_mode4_running = 0;
        mode_pid_tx("MODE4 DONE\r\n");
    }
}

/* ============================================================================
 * 模式5(新逻辑): 选目标编号 -> KEY12只发信息 -> 延时7s发车 -> 直行
 *                    -> 收STOP停 -> 倒车入库 -> 停MODE0_PAUSE_MS -> 倒车区出库
 * 注: 原"等新增K230发回GO后发车"逻辑已按需求注释留档, 见下方 #if 0 段。
 * ========================================================================== */
static void mode5_step(void)
{
#if 0  /* ---- 旧逻辑留档: 按下KEY12后等新增K230(USART2)发车指令GO, 收到后给原K230发启动指令再发车 ---- */
    if (!s_mode5_running)
        return;

    if (!s_mode5_launched)
    {
#if K230_SERIAL_COMM
        /* 正式通信: 新增K230(USART2)回传发车指令前一直静止等待 */
        if (!s_k230_go2)
            return;
        s_k230_go2 = 0;
        mode_k230_send_go();   /* 收到发车指令 -> 给原K230(USART3)发送启动指令 */
#else
        /* 模拟: KEY12 按下后延时 K230_SIM_GO_MS 视为收到新增K230的发车指令 */
        uint32_t now = HAL_GetTick();
        if ((now - s_mode5_launch_ms) >= K230_SIM_GO_MS)
            s_k230_go2 = 1;
        else
            return;
#endif
        g_target_yaw = 0;
        parking_set_drive_dir(1);
        s_mode5_launched = 1;
#if !K230_SERIAL_COMM
        s_mode5_go_ms    = HAL_GetTick();   /* 直行计时基准(收到GO时刻) */
#endif
        mode_set_motor_enable(1);
        HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_SET);
        Mixer_SetBaseSpeed(STRAIGHT_BASE_LOW);
        mode_pid_tx("MODE5 RUN\r\n");
        return;
    }

#if !K230_SERIAL_COMM
    if ((HAL_GetTick() - s_mode5_go_ms) >= K230_SIM_STOP_MS)
        s_k230_stop = 1;
#endif

    if (s_k230_stop)
    {
        s_k230_stop = 0;
        mode_car_halt();            /* 停车 */
        mode_pid_tx("MODE5 PARK\r\n");

        mode_alert_pause(MODE_PARK_ALERT_MS);  /* 泊入前: 停顿1s + 鸣响一次 */

        mode_set_motor_enable(1);
        parking_reverse_enter();    /* 倒车入库 */
        mode_car_halt();

        mode_alert_parked(MODE5_PAUSE_MS);  /* 停稳后: 指示灯亮(含原停1.5s) + 鸣响一次 */

        mode_set_motor_enable(1);
        parking_reverse_exit();     /* 倒车区出库 */
        mode_car_halt();

        mode_alert_pause(MODE_PARK_ALERT_MS);  /* 出库后: 停顿1s + 鸣响一次 */

        s_mode5_done    = 1;
        s_mode5_running = 0;
        mode_pid_tx("MODE5 DONE\r\n");
    }
#else  /* ---- 新逻辑: 延时7s发车, 流程与模式0倒车入库一致 ---- */
    uint32_t now = HAL_GetTick();

    if (!s_mode5_running)
        return;

    if (!s_mode5_launched)
    {
        if ((now - s_mode5_launch_ms) >= MODE5_LAUNCH_DELAY_MS)  /* 延时7s自动发车 */
        {
            mode_k230_send_go();        /* 发车同时给原K230发启动指令GO(格式与旧逻辑一致) */
            g_target_yaw = 0;
            parking_set_drive_dir(1);
            s_mode5_launched = 1;
            mode_set_motor_enable(1);
            HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_SET);
            Mixer_SetBaseSpeed(STRAIGHT_BASE_LOW);
            mode_pid_tx("MODE5 RUN\r\n");
        }
        return;
    }

#if !K230_SERIAL_COMM
    if ((now - s_mode5_launch_ms) >=
        (MODE5_LAUNCH_DELAY_MS + K230_SIM_STOP_MS))
        s_k230_stop = 1;
#endif

    if (s_k230_stop)
    {
        s_k230_stop = 0;
        mode_car_halt();            /* 停车 */
        mode_pid_tx("MODE5 PARK\r\n");

        mode_alert_pause(MODE_PARK_ALERT_MS);  /* 泊入前: 停顿1s + 鸣响一次 */

        mode_set_motor_enable(1);
        parking_reverse_enter();    /* 倒车入库(同模式0) */
        mode_car_halt();

        mode_alert_parked(MODE0_PAUSE_MS);  /* 停稳后: 指示灯亮(同模式0, 停顿5s) + 鸣响一次 */

        mode_set_motor_enable(1);
        parking_reverse_exit();     /* 倒车区出库(同模式0) */
        mode_car_halt();

        mode_alert_pause(MODE_PARK_ALERT_MS);  /* 出库后: 停顿1s + 鸣响一次 */

        s_mode5_done    = 1;
        s_mode5_running = 0;
        mode_pid_tx("MODE5 DONE\r\n");
    }
#endif /* 模式5 新旧逻辑切换 */
}

/* ---- 模式6: KEY12延时0.5s发车 -> 保持直行 -> 收STOP停 -> 结束(OLED打印识别数字) ---- */
static void mode6_step(void)
{
    uint32_t now = HAL_GetTick();

    if (!s_mode6_running)
        return;

    if (!s_mode6_launched)
    {
        if ((now - s_mode6_launch_ms) >= MODE6_LAUNCH_DELAY_MS)
        {
            g_target_yaw = 0;
            s_mode6_launched = 1;
            mode_set_motor_enable(1);
            HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_SET);
            Mixer_SetBaseSpeed(STRAIGHT_BASE);
            mode_pid_tx("MODE6 RUN\r\n");
        }
        return;
    }

#if !K230_SERIAL_COMM
    if ((now - s_mode6_launch_ms) >= (MODE6_LAUNCH_DELAY_MS + K230_SIM_STOP_MS))
        s_k230_stop = 1;
#endif

    if (s_k230_stop)
    {
        s_k230_stop = 0;
        mode_car_halt();            /* 停车 */
        mode_alert(1);              /* 声光提示: 蜂鸣器鸣 + LED2 亮 */
        HAL_Delay(MODE6_ALARM_MS);  /* 蜂鸣 1s(阻塞, 与模式0/3 停车等待同风格) */
        /* LED2 保持常亮作为"完成"指示; 蜂鸣器只鸣 1s */
        (void)HAL_TIM_PWM_Stop(&htim5, TIM_CHANNEL_2);
        s_mode6_done    = 1;
        s_mode6_running = 0;
        mode_pid_tx("MODE6 DONE\r\n");
    }
}

/* ============================================================================
 * 8) 对外入口
 * ========================================================================== */

void mode_init(mode_motor_write_fn motor_write,
               mode_tx_fn pid_tx,
               mode_tx_fn k230_tx,
               mode_tx_fn k230_go_tx)
{
    s_drv_motor      = motor_write;
    s_drv_pid_tx     = pid_tx;
    s_drv_k230_tx    = k230_tx;
    s_drv_k230_go_tx = k230_go_tx;

#if K230_SERIAL_COMM
    /* 原K230(USART3) 接收: 建环 + 组帧器(中断只入环) */
    rx_ring_init(&s_k230_ring, s_k230_ring_buf, (uint16_t)sizeof(s_k230_ring_buf));
    line_rx_init(&s_k230_rx, &s_k230_ring, s_k230_line, (uint16_t)sizeof(s_k230_line));

    /* 新增K230(USART2) 接收: 建环 + 组帧器(中断只入环) */
    rx_ring_init(&s_k230_go_ring, s_k230_go_buf, (uint16_t)sizeof(s_k230_go_buf));
    line_rx_init(&s_k230_go_rx, &s_k230_go_ring, s_k230_go_line, (uint16_t)sizeof(s_k230_go_line));
#endif
}

/* 主循环节拍: 依次运行模式0~6 状态机 + K230 指令行解析(正式通信) */
void mode_periodic(void)
{
#if K230_SERIAL_COMM
    /* 每拍最多解析 4 行: 串口洪泛也不会把按键/IMU/控制任务饿死 */
    {
        char   *line;
        uint8_t n = 0;

        while ((n < 4U) && line_rx_poll(&s_k230_rx, 64U, &line))
        {
            mode_k230_parse_line(line);
            n++;
        }
    }
    /* 新增K230(USART2): 只回传发车指令, 单独解析 */
    {
        char   *line;
        uint8_t n = 0;

        while ((n < 4U) && line_rx_poll(&s_k230_go_rx, 64U, &line))
        {
            mode_k230_go_parse_line(line);
            n++;
        }
    }
#endif

    mode0_step();
    mode1_step();
    mode2_step();
    mode3_step();
    mode4_step();
    mode5_step();
    mode6_step();
}

/* 模式6: 供 main.c OLED 打印的 K230 库位识别数字串 */
const char *mode_get_k230_slot_text(void)
{
    return s_k230_slot_text;
}

/* 模式2: 供 main.c OLED 打印的点位采集结果(动态组装, 无多余内存)。
 * 紧凑格式 "1E2F3E"(E=空 F=禁 ?=未收到), 判定目标后追加 "T<目标>1~4"。
 * 未运行时返回空串, OLED 不会显示残留。 */
const char *mode_get_mode2_slot_text(void)
{
    static char buf[12];
    uint8_t i, p = 0;

    if (!s_mode2_running)
        return "";

    for (i = 0; i < 3; i++)
    {
        buf[p++] = (char)('1' + i);
        if ((s_mode2_slot_known & (1U << i)) != 0U)
            buf[p++] = (s_mode2_slot_st[i] == 1U) ? 'E' : 'F';
        else
            buf[p++] = '?';
    }
    if (s_mode2_target >= 1U)
    {
        buf[p++] = 'T';
        buf[p++] = (char)('0' + s_mode2_target);
    }
    buf[p] = '\0';
    return buf;
}