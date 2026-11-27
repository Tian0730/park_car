#ifndef _IMU_AHRS_H_
#define _IMU_AHRS_H_

#include <stdint.h>

/*
 * MPU6050 Mahony 姿态解算 —— 芯片无关算法层版本（做法1：逻辑与TI版一致）。
 *
 * 相对原 TI 版仅改动了 3 个"硬件接缝"：
 *   1) 不再依赖 ti_msp_dl_config.h / mspm0_i2c.h
 *   2) I2C 读写：改为经 imu_ahrs_bind_i2c 绑定到驱动的回调
 *   3) 时间基准：改为经 imu_ahrs_bind_clock_ms 绑定到驱动的回调
 * 上层算法逻辑、数据结构、常量全部与原版保持一致。
 *
 * 将来换 STM32 时，只需在 app/driver 层实现并绑定这两个回调即可，
 * 本文件一套算法代码零改动。
 */

/* ================================================================
 *  MPU6050 配置参数【重点：要根据实际硬件调整】
 * ================================================================ */
#define IMU_AHRS_I2C_ADDR           0x68

/* 陀螺仪零偏校准样本数 */
#define IMU_AHRS_CALIB_SAMPLES      500

/* 加速度计 LSB/g（±4g 量程: 8192） */
#define IMU_AHRS_ACC_LSB_PER_G      8192.0f

/* 陀螺仪 LSB/°/s（±500dps 量程: 65.5，比 ±2000dps 档刻度误差小很多） */
#define IMU_AHRS_GYRO_LSB_PER_DPS   65.5f

/* 温度传感器参数 */
#define IMU_AHRS_TEMP_SENS          340.0f
#define IMU_AHRS_TEMP_OFFSET_C      36.53f

/* ================================================================
 *  Mahony 互补滤波器参数
 * ================================================================ */
#define IMU_AHRS_MAHONY_KP_NOMINAL   2.0f
#define IMU_AHRS_MAHONY_KP_DISTURBED 0.5f
#define IMU_AHRS_MAHONY_KI           0.005f

/* 加速度模长正常范围（g），超出则判定为扰动 */
#define IMU_AHRS_ACC_NORM_LOW_G     0.8f
#define IMU_AHRS_ACC_NORM_HIGH_G    1.2f

/* ================================================================
 *  Yaw 漂移补偿参数
 * ================================================================ */
#define IMU_AHRS_YAW_CALIB_SAMPLES  1000

/* 默认控制周期（秒），dt 无效时的回退值 */
#define IMU_AHRS_CTRL_PERIOD_S      0.01f

/* 相邻两次姿态解算单步最大间隔(ms)：I2C 读失败/长时间卡顿时截断 dt，
 * 防止用陈旧数据按大步长积分产生大角度误差 */
#define IMU_AHRS_MAX_DT_MS          20U

/* 弧度/角度转换 */
#define IMU_AHRS_DEG2RAD            0.01745329251f
#define IMU_AHRS_RAD2DEG            57.2957795131f

/* ================================================================
 *  数据结构
 * ================================================================ */
typedef struct {
    float q0, q1, q2, q3;           /* 四元数 */
    float pitch, roll, yaw;         /* 欧拉角（度） */
    int16_t ax, ay, az;             /* 原始加速度计 */
    int16_t gx, gy, gz;             /* 原始陀螺仪（已减零偏） */
    int16_t gx_offset, gy_offset, gz_offset; /* 陀螺仪零偏 */
    float acc_g[3];                 /* 加速度（g） */
    float gyro_deg[3];              /* 角速度（°/s） */
    float gyro_rad[3];              /* 角速度（rad/s） */
    float temp_c;                   /* 温度（°C） */
} IMU_AHRS_Data_t;

typedef enum {
    IMU_AHRS_STATUS_NOT_INIT = 0,
    IMU_AHRS_STATUS_INIT_BUSY,
    IMU_AHRS_STATUS_READY,
    IMU_AHRS_STATUS_ERROR
} IMU_AHRS_Status_t;

/* ================================================================
 *  硬件接缝绑定接口（在真机上调用一次即可）
 * ================================================================ */
/* I2C 读回调：slave+reg 读 len 字节到 data，成功返回0，失败非0 */
typedef int (*imu_ahrs_i2c_read_fn)(uint8_t slave, uint8_t reg, uint8_t len, uint8_t *data);
/* I2C 写回调：slave+reg 写 len 字节(data)，成功返回0，失败非0 */
typedef int (*imu_ahrs_i2c_write_fn)(uint8_t slave, uint8_t reg, uint8_t len, const uint8_t *data);
/* 时间基准回调：返回当前 ms（如 HAL_GetTick） */
typedef uint32_t (*imu_ahrs_clock_ms_fn)(void);

void imu_ahrs_bind_i2c(imu_ahrs_i2c_write_fn w, imu_ahrs_i2c_read_fn r);
void imu_ahrs_bind_clock_ms(imu_ahrs_clock_ms_fn c);

/* ================================================================
 *  API 函数声明（与原版一致）
 * ================================================================ */

/* 初始化（非阻塞，需配合 Init_Poll 轮询） */
void IMU_AHRS_Init_Start(void);
IMU_AHRS_Status_t IMU_AHRS_Init_Poll(void);
IMU_AHRS_Status_t IMU_AHRS_GetStatus(void);

/* 读取原始传感器数据 */
int32_t IMU_AHRS_Update_Data(void);

/* Mahony 姿态更新（每次 Update_Data 后调用） */
void IMU_AHRS_Update_Attitude(float dt_s);

/* 获取姿态数据 */
const IMU_AHRS_Data_t *IMU_AHRS_GetData(void);

/* Yaw 漂移校准 */
void IMU_AHRS_Yaw_Calib_Start(void);
int8_t IMU_AHRS_Yaw_Calib_Poll(void);   /* 0=采集中, 1=完成, -1=空闲 */
float IMU_AHRS_Get_Yaw_Compensated(void);
void IMU_AHRS_Set_Yaw_Drift_K(float k);
float IMU_AHRS_Get_Yaw_Drift_K(void);

/* 转弯角度测量（陀螺仪 Z 轴积分，短时高精度，支持任意角度） */
void IMU_AHRS_TurnAngle_Reset(void);
float IMU_AHRS_TurnAngle_Get(void);

/* 姿态重置 & 使能 */
void IMU_AHRS_Yaw_Reset(void);
void IMU_AHRS_Attitude_Enable(void);
void IMU_AHRS_Attitude_Disable(void);
uint8_t IMU_AHRS_Attitude_IsEnabled(void);

#endif /* _IMU_AHRS_H_ */