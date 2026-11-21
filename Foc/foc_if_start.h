#ifndef __FOC_IF_START_H__
#define __FOC_IF_START_H__

#include "foc_type.h"

/* ================= I/F 强拖启动 =================
   电流环闭环(I)，角度/频率开环(F)。
   用强制旋转磁场把转子"拖"起来，等反电动势够大再切闭环。 */
#define IF_START_IQ_A          0.6f    /* 强拖电流(A)，必须大于摩擦阈值0.35A */
#define IF_START_RAMP_RPM_S    200.0f   /* 加速斜率(rpm/s)*/
#define IF_START_SWITCH_RPM    400.0f   /* 拖到这个转速准备切闭环 */
#define IF_START_SWITCH_EMF    0.55f    /* 允许切换的最小 |ê|(V)，约 290rpm */
#define IF_START_SWITCH_ANGLE  55.0f    /* 允许切换的最大角度差(度) */
#define IF_START_SWITCH_IQ     0.40f    /* 切换瞬间速度环的初始电流(A) */
#define IF_START_TIMEOUT_MS    6000u    /* 启动超时(ms) */
#define IF_START_IQ_BREAK   0.90f   /* 起步段冲击电流(A)：专治低速粘滞 */
#define IF_START_BREAK_MS   600u    /* 冲击段持续时间(ms) */

/* foc_if_start_update() 的返回值 */
#define IF_START_RUNNING   0u
#define IF_START_READY     1u
#define IF_START_FAILED    2u

typedef struct 
{
    float    rpm;        /* 当前强拖转速(rpm) */
    float    theta;      /* 当前强拖电角度(rad, 0~2π) */
    float    emf;        /* 最近一次 |ê|(V)，调试用 */
    float    angle_err;  /* 强制角度与观测角度之差(rad)，调试用 */
    float    id_a;        /* ← 这一拍该给的 d 轴电流 */
    float    iq_a;        /* ← 这一拍该给的 q 轴电流 */
    uint32_t tick;       /* 已过拍数(50us/拍) */
    uint8_t  failed;     /* 1 = 启动超时失败 */ 
}IfStart_t;

extern IfStart_t g_if_start;

void    foc_if_start_reset(IfStart_t *st);
uint8_t foc_if_start_update(IfStart_t *st, float emf, float pll_theta, uint8_t pll_locked);

#endif