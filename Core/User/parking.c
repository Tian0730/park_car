#include "parking.h"
#include "main.h"
#include "imu_ahrs.h"

#include <math.h>

/*
 * 组合式停车动作实现 (User/parking.c)。
 *
 * 设计要点：
 *  - 不经过任何控制环(Mixer/角度环等)，停车动作期内由驱动层暂停 20ms
 *    控制调度，防止环输出把本模块写好的 PWM/方向覆盖掉；
 *  - 同步自行刷新 IMU(200Hz)，用陀螺 Z 轴积分 TurnAngle 做原地旋转
 *    的旋转量反馈(短时高精度、无 ±180° 回绕问题)；
 *  - 每个动作结束后强制四路 PWM 归零再停稳一拍，避免动作衔接时窜动。
 *
 * 方向引脚(与 app_drive_straight 的正转接法一致)：
 *      左前 = FM_AIN1/FM_AIN2,  正转 AIN1=H AIN2=L
 *      右前 = FM_BIN1/FM_BIN2,  正转 BIN1=L BIN2=H
 *      左后 = BM_BIN1/BM_BIN2 (导线反接), 正转 BIN1=H BIN2=L  (通道校准: BM-B=物理左后)
 *      右后 = BM_AIN1/BM_AIN2 (导线反接), 正转 AIN1=L AIN2=H  (通道校准: BM-A=物理右后)
 */

/* ==================================================================
 *  可调参数
 * ================================================================== */
#define PARK_DRIVE_PWM     380U    /* 前/后退幅度 0~999 */
#define PARK_SPIN_MAX      650U    /* 旋转幅度(全程固定, ≈50%占空比) */
#define PARK_SPIN_DEAD     3.0f    /* 到位死区(度) */
#define PARK_SPIN_TIMEOUT 8000U    /* 旋转超时(ms)，防打滑/方向反时无限转 */

/* 旋转角符号：以"逆时针(CCW)为正"为准（与 main.c 的标定一致）。
 *
 * 实测(2025-11-26)：执行 SPIN_CCW 时屏幕上的 TurnAngle 一路增大到 +900°，
 * 说明 CCW 确实对应 TurnAngle 增大；而旧值 +1 会把 spin_ccw 的目标算成 -90°，
 * 目标与转向相反 → 误差越转越大 → 一直转到 8s 超时(打转不停)。
 * 因此这里取 -1：spin_ccw(90) → 目标 +90，spin_cw(90) → 目标 -90。
 *
 * 以后若改动 MPU 安装方向，先做"手转 90° 看符号"再改这一行。 */
#define PARK_TURN_SIGN_CW (-1.0f)

/* ------------------------------------------------------------------
 * 驱动轮选择
 *   PARK_SPIN_REAR_ONLY = 0 : 原地旋转四轮一起驱动(默认)
 *                            = 1 时只驱动后轮, 前轮不给 PWM
 * ------------------------------------------------------------------ */
#define PARK_SPIN_REAR_ONLY      0

/* ==================================================================
 *  内部状态与驱动回调
 * ================================================================== */
static parking_motor_fn g_motor = 0;
static parking_pause_fn g_pause = 0;
static uint32_t s_park_imu_ms = 0;

void parking_init(parking_pause_fn pause, parking_motor_fn motor)
{
    g_pause = pause;
    g_motor = motor;
    s_park_imu_ms = HAL_GetTick();
}

/* 在停车等待期间保持 IMU 姿态/旋转角更新(200Hz) */
static void park_imu_pump(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t dt;

    if ((now - s_park_imu_ms) < 5U)
        return;
    if (IMU_AHRS_Update_Data() == 0)
    {
        /* 读成功：按真实经过时间积分；截断长时间卡顿，防单步大步长 */
        dt = now - s_park_imu_ms;
        if (dt > (uint32_t)IMU_AHRS_MAX_DT_MS)
            dt = (uint32_t)IMU_AHRS_MAX_DT_MS;
        if (dt == 0U)
            dt = 5U;
        s_park_imu_ms = now;
        IMU_AHRS_Update_Attitude((float)dt / 1000.0f);
    }
    else if ((now - s_park_imu_ms) > (uint32_t)IMU_AHRS_MAX_DT_MS)
    {
        /* 读失败且已超最大间隔: 推进时间戳，避免对坏 I2C 空转 */
        s_park_imu_ms = now;
    }
    /* 读失败未超时: 不推进时间戳，下轮立即重试；成功时按真实间隔积分 */
}

/* 四轮同时写同一幅值(方向由引脚决定) */
static void park_all(uint32_t v)
{
    if (!g_motor)
        return;
    g_motor(WHEEL_MOTOR_LEFT,       v);
    g_motor(WHEEL_MOTOR_LEFT_REAR,  v);
    g_motor(WHEEL_MOTOR_RIGHT,      v);
    g_motor(WHEEL_MOTOR_RIGHT_REAR, v);
}

static void park_all_stop(void)
{
    park_all(0U);
}

/* 只驱动后轮(前轮明确写 0, 防止上一个动作的残值) */
static void park_rear(uint32_t v)
{
    if (!g_motor)
        return;
    g_motor(WHEEL_MOTOR_LEFT,       0U);
    g_motor(WHEEL_MOTOR_RIGHT,      0U);
    g_motor(WHEEL_MOTOR_LEFT_REAR,  v);
    g_motor(WHEEL_MOTOR_RIGHT_REAR, v);
}

/* 统一入口: rear_only=1 只给后轮, 否则四轮同幅值 */
static void park_wheels(uint32_t v, uint8_t rear_only)
{
    if (rear_only)
        park_rear(v);
    else
        park_all(v);
}

/* 方向模式 */
typedef enum
{
    PARK_DIR_FWD = 0,   /* 四轮全正转(前进) */
    PARK_DIR_REV,       /* 四轮全反转(后退) */
    PARK_DIR_SPIN_CCW,  /* 左组反 + 右组正(逆时针) */
    PARK_DIR_SPIN_CW    /* 左组正 + 右组反(顺时针) */
} park_dir_t;

/* 单轮方向: fwd=1 正转, 0 反转 */
static void park_dir_lf(uint8_t fwd)               /* 左前 */
{
    HAL_GPIO_WritePin(FM_AIN1_GPIO_Port, FM_AIN1_Pin, fwd ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(FM_AIN2_GPIO_Port, FM_AIN2_Pin, fwd ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void park_dir_rf(uint8_t fwd)               /* 右前 */
{
    HAL_GPIO_WritePin(FM_BIN1_GPIO_Port, FM_BIN1_Pin, fwd ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(FM_BIN2_GPIO_Port, FM_BIN2_Pin, fwd ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void park_dir_lr(uint8_t fwd)               /* 左后(导线反接, 物理左后走BM-B) */
{
    HAL_GPIO_WritePin(BM_BIN1_GPIO_Port, BM_BIN1_Pin, fwd ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(BM_BIN2_GPIO_Port, BM_BIN2_Pin, fwd ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void park_dir_rr(uint8_t fwd)               /* 右后(导线反接, 物理右后走BM-A) */
{
    HAL_GPIO_WritePin(BM_AIN1_GPIO_Port, BM_AIN1_Pin, fwd ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(BM_AIN2_GPIO_Port, BM_AIN2_Pin, fwd ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void park_set_dir(park_dir_t d)
{
    switch (d)
    {
        case PARK_DIR_FWD:
            park_dir_lf(1); park_dir_rf(1); park_dir_lr(1); park_dir_rr(1);
            break;
        case PARK_DIR_REV:
            park_dir_lf(0); park_dir_rf(0); park_dir_lr(0); park_dir_rr(0);
            break;
        case PARK_DIR_SPIN_CCW:
            park_dir_lf(0); park_dir_lr(0); park_dir_rf(1); park_dir_rr(1);
            break;
        case PARK_DIR_SPIN_CW:
            park_dir_lf(1); park_dir_lr(1); park_dir_rf(0); park_dir_rr(0);
            break;
        default:
            break;
    }
}

/* 设置直行方向引脚(1=前进 0=后退), 不阻塞、不暂停调度, 供飞行状态机使用 */
void parking_set_drive_dir(uint8_t fwd)
{
    if (!g_motor)
        return;
    park_set_dir(fwd ? PARK_DIR_FWD : PARK_DIR_REV);
}

/* ==================================================================
 *  内部原语(阻塞，要求调用前已暂停控制调度)
 * ================================================================== */
/* 原地旋转到俯视目标角: target_deg 相对当前旋转角（CCW 为正） */
static void park_spin_inner(float target_deg)
{
    uint32_t t0 = HAL_GetTick();
    float err;
    float min_abs;                 /* 历史最小 |误差|，用来识别"越转越远" */
    uint32_t speed;

    IMU_AHRS_TurnAngle_Reset();            /* 旋转量从 0 开始累计 */
    min_abs = fabsf(target_deg);           /* 起始误差就是目标角 */

    while (1)
    {
        float ae;

        if ((HAL_GetTick() - t0) >= PARK_SPIN_TIMEOUT)
            break;                          /* 超时保护 */
        if (IMU_AHRS_GetStatus() != IMU_AHRS_STATUS_READY)
            break;                          /* IMU 异常，安全退出 */
        park_imu_pump();

        err = target_deg - IMU_AHRS_TurnAngle_Get();
        ae  = fabsf(err);

        /* 发散保护：如果从来没接近过目标(|误差|一直 >30°)却又比历史最好值
         * 远了 20° 以上，说明转向和目标相反(符号/接线反了)，立即停，
         * 不再白转到 8s 超时。正常收敛时 ae 单调变小，绝不会触发；
         * 到位后的惯性过冲(min_abs 已经很小)也不受影响。 */
        if (ae < min_abs)
            min_abs = ae;
        else if ((min_abs > 30.0f) && (ae > (min_abs + 20.0f)))
            break;

        if (ae < PARK_SPIN_DEAD)
            break;                          /* 到位 */

        /* 全程固定最高速(≈75%)，到位直接停，不做平滑减速 */
        speed = PARK_SPIN_MAX;
        park_wheels(speed, (uint8_t)PARK_SPIN_REAR_ONLY);
    }
    park_all_stop();
    HAL_Delay(120);                         /* 让车停稳再进入下一动作 */
}

/* 直行 ms 毫秒(方向由调用方已设好); rear_only=1 时只驱动后轮 */
static void park_drive_inner(uint32_t ms, uint8_t rear_only)
{
    uint32_t t0 = HAL_GetTick();

    while ((HAL_GetTick() - t0) < ms)
    {
        if (IMU_AHRS_GetStatus() != IMU_AHRS_STATUS_READY)
            break;
        park_imu_pump();
        park_wheels(PARK_DRIVE_PWM, rear_only);
    }
    park_all_stop();
    HAL_Delay(100);
}

/* ==================================================================
 *  基本动作(对外，各自管理暂停；引用计数保证组合嵌套安全)
 * ================================================================== */
void parking_spin_ccw(float deg)
{
    if (!g_pause || !g_motor)
        return;
    g_pause(1);
    park_set_dir(PARK_DIR_SPIN_CCW);
    park_all_stop();
    park_spin_inner(-PARK_TURN_SIGN_CW * deg);
    g_pause(0);
}

void parking_spin_cw(float deg)
{
    if (!g_pause || !g_motor)
        return;
    g_pause(1);
    park_set_dir(PARK_DIR_SPIN_CW);
    park_all_stop();
    park_spin_inner(PARK_TURN_SIGN_CW * deg);
    g_pause(0);
}

void parking_drive_fwd(uint32_t ms)
{
    if (!g_pause || !g_motor)
        return;
    g_pause(1);
    park_set_dir(PARK_DIR_FWD);
    park_drive_inner(ms, 0U);
    g_pause(0);
}

void parking_drive_back(uint32_t ms)
{
    if (!g_pause || !g_motor)
        return;
    g_pause(1);
    park_set_dir(PARK_DIR_REV);
    park_drive_inner(ms, 0U);
    g_pause(0);
}

/* ==================================================================
 *  组合动作(按需求依次调用基本动作)
 * ================================================================== */
void parking_reverse_enter(void)
{
    parking_spin_ccw(30.0f);    /* 原地逆时针转 30° */
    parking_drive_back(600U);    /* 后退 0.6s */
    parking_spin_ccw(60.0f);    /* 原地逆时针再转 60° */
    parking_drive_back(1000U);   /* 后退 1.0s */
}

void parking_reverse_exit(void)
{
    /* 入库的完全反向镜像：先走出入库最后一步(前进等时)，再顺时针逐一转回 */
    parking_drive_fwd(1000U);    /* 前进 1.0s (入库末段倒车的反向) */
    parking_spin_cw(60.0f);     /* 原地顺时针转 60° (镜像入库第3步) */
    parking_drive_fwd(500U);     /* 前进 0.5s (入库第2步倒车的反向) */
    parking_spin_cw(30.0f);     /* 原地顺时针转 30° (镜像入库第1步) */
}

void parking_mode4_exit(void)
{
    /* 模式4专属出库(车头朝里入位): 先倒车出位, 逆时针转正车身,
     * 前行走位, 再逆时针转过最后一个弯道 */
    parking_drive_back(1450U);   /* 倒车 1.45s 退出库位 */
    parking_spin_ccw(60.0f);    /* 原地逆时针转 60° */
    parking_drive_fwd(600U);     /* 前进 0.6s */
    parking_spin_ccw(30.0f);    /* 原地逆时针再转 30° */
}

void parking_side_enter(void)
{
    parking_spin_ccw(37.0f);
    parking_drive_back(1600U);
    parking_spin_cw(37.0f);
}

void parking_side_exit(void)
{
    parking_spin_ccw(37.0f);
    parking_drive_fwd(1600U);
    parking_spin_cw(37.0f);
}

void parking_mode3_side_enter(void)
{
    /* 模式3专属侧方停车: 倒车时间比通用版加长 0.2s */
    parking_spin_ccw(37.0f);
    parking_drive_back(1800U);
    parking_spin_cw(37.0f);
}

void parking_mode3_side_exit(void)
{
    /* 与 mode3_side_enter 严格镜像, 保证能原路退出库位 */
    parking_spin_ccw(37.0f);
    parking_drive_fwd(1800U);
    parking_spin_cw(37.0f);
}