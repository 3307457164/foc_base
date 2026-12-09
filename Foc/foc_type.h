#ifndef __FOC_TYPE_H__
#define __FOC_TYPE_H__

#include "main.h"
#include "board_config.h"
#include "motor_config.h"

#define USE_ENCODER_DEFAULT   1u   /* 0 = 无感(观测器) ; 1 = 有感(编码器) */

#define PI           3.141592653589793f
#define TWO_PI       (2.0f * PI)          // 或者直接写 6.283185307179586f
#define HALF_PI      (0.5f * PI)          // 顺手加上，反Park里经常用
#define SQRT3_OVER_2 0.8660254037844386f  // 二分之根号3
#define SQRT3        1.7320508075688772f

#define UVW_ARR      4249.0f //PWM自动重装载值

#define ALIGN_VOLT      0.5f     /* 对齐电压(V)，0.5~1V 能吸住即可 */
#define ALIGN_THETA     0.0f     /* 对齐用的电角度 */
#define ALIGN_HOLD_MS   800     /* 对齐保持时间(ms) */
#define OPENLOOP_STEP   0.005f   /* 开环每拍电角度增量(rad) */

/* ---------------- 电流环(PI)参数 ---------------- */
#define CURRENT_LOOP_TS      (1.0f / 20000.0f)  /* 电流环周期(s) = 50us */
#define PID_KP_ID    0.294f   /*  Kp = L × ωc  Ki = R × ωc  ωc(目标带宽单位rad/s) 零极点对消*/
#define PID_KI_ID    534.0f 
#define PID_KP_IQ    0.476f   
#define PID_KI_IQ    534.0f   
#define PID_OUT_MAX_CURRENT   (VBUS_NOMINAL / SQRT3)   /* 6.93V = 电压圆半径 */
#define PID_OUT_MIN_CURRENT  (-(VBUS_NOMINAL / SQRT3))

/* ---------------- 速度环(PI)参数 ---------------- */
#define SPEED_LOOP_DIV      40                        /* 分频：每 40 个控制周期跑一次 = 2ms */
#define SPEED_LOOP_TS       (SPEED_LOOP_DIV * CURRENT_LOOP_TS)  /* 速度环周期 = 2ms */
#define PID_KP_SPEED        0.008f                     /* 比例增益(A/rpm) */
#define PID_KI_SPEED        0.05f                     /* 积分增益 */
#define PID_OUT_MAX_SPEED   1.0f                       /* 速度环输出(iq给定)上限(A) */
#define PID_OUT_MIN_SPEED  (-1.0f)

/* ---------------- 位置环(P)参数 ---------------- */
#define PID_KP_POS           300.0f   /* 比例增益(rpm/rad) */
#define PID_KI_POS           0.0f     /* 先不用积分 */
#define PID_OUT_MAX_POS      150.0f
#define PID_OUT_MIN_POS     (-150.0f)

/* ---------------- PWM 与死区参数 ---------------- */
#define PWM_FREQ_HZ          20000.0f
#define PWM_PERIOD_S         (1.0f / PWM_FREQ_HZ)
#define DEADTIME_COMP_VOLT   (VBUS_NOMINAL * DEADTIME_S / PWM_PERIOD_S)/* 死区等效电压：12V × 0.7us / 50us = 0.168V*/
#define DEADTIME_CURRENT_FULL  0.3f   /* 补偿满额(±1)对应的参考电流(A) */

/* ---------------- 轨迹规划(梯形曲线)参数 ---------------- */
#define PROFILE_VMAX_RPM      300.0f    /* 巡航速度上限(rpm) */
#define PROFILE_AMAX_RPM_S   3000.0f    /* 加速度上限(rpm/s)，0.1s 加到 300rpm */

/* ---------------- 无感运行参数 ---------------- */
#define SENSORLESS_MIN_RPM         320.0f  /* 无感闭环的最低转速 */
#define SENSORLESS_EMF_MIN         0.35f   /* 运行中 |ê| 低于此值判跌落(约186rpm) */
#define SENSORLESS_EMF_LOST_TICKS  1000u   /* 连续50ms(20kHz)确认，躲开瞬时扰动 */

/*控制模式*/
typedef enum
{
    FOC_MODE_STOP = 0,   /* 不输出电压 */
    FOC_MODE_CURRENT,    /* 电流环：vd/vq 由 PI 算出来 */
    FOC_MODE_SPEED,      /* 速度环：外环速度->iq给定，内环电流 */
    FOC_MODE_POSITION,   /* 位置环：最外环，输出 rpm 给定 */
    FOC_MODE_IF_START,   /* I/F 强拖启动：电流闭环 + 角度开环 */
} FocMode_t;

/*角度来源*/
typedef enum
{
    SRC_FORCED = 0,   /* 开环调试：θ 自己积分 */
    SRC_ENCODER,      /* 有感：编码器 */
    SRC_HFI,          /* 高频注入（这一步先占位，不实现） */
    SRC_EMF_OBS,      /* 反电动势观测器 */
}AngleSrc_t;

typedef struct 
{
    float vd;   //d轴(直轴)电压
    float vq;   //q轴(交轴)电压
    float theta;//电角度

    float valpha;//两相静止坐标系 α轴
    float vbeta; //两相静止坐标值 β轴

    float vu_raw;//未调制三相电压 
    float vv_raw;
    float vw_raw;

    float vu_mod;//svpwm零序注入后调制三相电压
    float vv_mod;
    float vw_mod;

    float duty_u;
    float duty_v;
    float duty_w;

    uint16_t ccr_u;
    uint16_t ccr_v;
    uint16_t ccr_w;
    
    AngleSrc_t src;   /* 当前角度源：和 mode 正交，互不影响 */
    FocMode_t mode;   /* 当前控制模式 */

    float ialpha;   /* 实测电流 α 分量 */
    float ibeta;    /* 实测电流 β 分量 */
    float id;       /* 实测电流 d 分量 */
    float iq;       /* 实测电流 q 分量 */

    float id_target;   /* d轴电流给定(A) */
    float iq_target;   /* q轴电流给定(A) */
    float rpm_target;   /* 速度环给定命令(rpm)：用户想去哪 */
    float rpm_ramp;     /* 速度模式：斜坡后的值，真正喂给速度环的目标 */
    float pos_target;   /* 位置环给定(机械角 rad) */
}Foc_t;

#endif
