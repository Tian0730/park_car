#ifndef MIXER_H
#define MIXER_H

#include <stdint.h>

/*
 * 差分混控器 Mixer。
 *
 * 旧的 TI 版(control_mixer.c)用一组写死的全局变量(SetAngleDiff/SetFollowDiff...)
 * 来喂差动量。本版升级为"遍历环注册表"驱动：
 *   - 遍历 g_loop_table 里所有【已使能】的环
 *   - 转向类(LOOP_CLASS_TURN)  的 diff 累加进 total
 *   - 速度类(LOOP_CLASS_SPEED) 的 diff 累加进 base 的偏移量
 * 最终按标准左`base+total` / 右`base-total`差分输出左右两条指令。
 *
 * 本文件只"算出左右指令"并暂存，不直接碰硬件(无 AO_Control/BO_Control)，
 * 以便芯片无关。后续由"轮分布层"读取并分发给实际电机。
 */

/* 左右输出通道的上下限（沿用原 TI 版 0~999 的 PWM 尺度） */
#define MIXER_OUT_MIN  0
#define MIXER_OUT_MAX  999

/* 初始化混控器：设置基础油门 */
void Mixer_Init(uint32_t base_speed);

/* 在线修改基础油门（上位机/遥控用） */
void Mixer_SetBaseSpeed(uint32_t base_speed);

/* 额外助推系数：转向过大时对弯内轮再补一段（沿用原版 outer_boost） */
void Mixer_SetOuterBoost(float ratio);

/* 总差分缩放系数：整体缩放转向力度（沿用原版 diff_scale） */
void Mixer_SetDiffScale(float scale);

/* 倒车差速反号：后退时四轮反转, 相同的差速会让纠偏方向反向(正反馈打转)。
 * 置 1 后 Mixer_Apply 对转向差 total 取反, 使后退时角度环纠偏方向恢复正确；
 * 前进时置 0(默认)。 */
void Mixer_SetReverse(uint8_t rev);

/* 执行一次混控：遍历注册表 -> 分类累加 -> 出左右指令(暂存内部) */
void Mixer_Apply(void);

/* 取本次算出的左右指令（值域 [0,999]），供轮分布层/驱动取用 */
uint32_t Mixer_GetLeft(void);
uint32_t Mixer_GetRight(void);

#endif /* MIXER_H */