#include "foc_hfi.h"
#include <math.h>

/* ---------------------------- 本文件私有参数 ---------------------------- */

/* 鉴相归一化系数：把 i_q̂ 的解调值除以它，得到无量纲的 sin(2Δθ) ∈ [-1,1]
 * 理论幅值 = HFI_VOLT·(Lq−Ld)/(4·ωh·Ld·Lq)
 * 代入 0.2V / 46.76uH / 75.74uH / 1kHz ≈ 0.065A
 * 归一化之后 PLL 增益就跟注入幅值、跟电机参数都解耦了，换电机不用重调 KP/KI */
#define HFI_K_AMP   (0.25f * HFI_VOLT * (MOTOR_LQ - MOTOR_LD) \
                     / (HFI_MOEGA * MOTOR_LD * MOTOR_LQ))

/* 鉴相符号：在 Δθ = θ̂ − θ 这个定义下，θ̂ 超前时 i_q̂ 解调值为正，
 * 所以必须取负号才能收敛（θ̂ 超前 → 减速 → 回到 θ）。
 * 实测若角度单方向跑飞不锁，先把它改成 +1.0f 试一次（相序/采样方向反会等效反号）。 */
#define HFI_ERR_SIGN   (-1.0f)

/* 锁相环增益：ωn ≈ 22Hz，ζ ≈ 0.7
 * err 已归一化成 sin(2Δθ)，小角度增益为 2：
 *   ωn = sqrt(2·KI) = 141 rad/s
 *   ζ  = KP / (2·sqrt(2·KI)) ≈ 0.7
 * 想更快就把 KP/KI 按同比例放大，但 ωn 别超过解调低通截止(150Hz)的 1/3。 */
#define HFI_KP           100.0f
#define HFI_KI           10000.0f

/* 速度限幅：HFI 只做零低速，超过这个值说明已经发散、或者根本不该用它 */
#define HFI_OMEGA_MAX    500.0f    /* rad/s(电角速度)；500/(2π·7)·60 ≈ 682rpm 机械 */
#define HFI_INTEG_MAX    0.05f     /* 对应 KI·integ 的上限 = 500 */

Hfi_t g_hfi;

/* 第二级解调低通的状态：两级串联，把 2ωh 的纹波压得更干净 */
static float s_iq_lpf2;

void hfi_init(Hfi_t* hfi)
{
    hfi->theta    = 0.0f;
    hfi->omega    = 0.0f;
    hfi->integ    = 0.0f;
    hfi->t        = 0.0f;
    hfi->sin_t    = 0.0f;
    hfi->iq_demod = 0.0f;
    hfi->id_demod = 0.0f;

    s_iq_lpf2 = 0.0f;
}

/**
 * @brief  HFI 一拍：推进载波 → 同步解调 → 归一化 → PI → 积分出角度
 * @param  hfi  HFI 实例
 * @param  iq   同上，q 轴电流(A)
 * @return      更新后的估计电角度(rad)，0~2π
 */
float hfi_update(Hfi_t* hfi, float iq)
{
    float st, ct;
    float k_amp, err;

    /* ---------- ① 载波相位推进：t += ωh·Ts ---------- */
    hfi->t += HFI_MOEGA * CURRENT_LOOP_TS;
    if (hfi->t >= TWO_PI) hfi->t -= TWO_PI;

    st = sinf(hfi->t);
    ct = cosf(hfi->t);
    hfi->sin_t = st;          /* 外部拿它做注入：vd += HFI_VOLT * sin_t */

    /* ---------- ② 同步解调 ---------- */
    /* i_d̂ 与注入同相(∝sin)，i_q̂ 滞后 90°(∝cos)，两条参考各取各的，不能混用 */
    hfi->iq_demod += HFI_LPF_ALPHA * (iq * ct - hfi->iq_demod); //x一个cos(ωh t) = A/2 + (A/2)·cos(2ωh t)
    s_iq_lpf2     += HFI_LPF_ALPHA * (hfi->iq_demod - s_iq_lpf2);

    /* ---------- ③ 归一化：得到无量纲的 sin(2Δθ) ---------- */
    k_amp = HFI_K_AMP;
    if (k_amp < 1.0e-6f) k_amp = 1.0e-6f;   /* Ld≈Lq(无凸极)时的除零保护 */

    err = HFI_ERR_SIGN * s_iq_lpf2 / k_amp;

    /* 误差限幅：噪声毛刺不让它直接冲进积分器 */
    if (err >  2.0f) err =  2.0f;
    if (err < -2.0f) err = -2.0f;

    /* ---------- ④ 环路滤波(PI) → 电角速度估计 ---------- */
    hfi->integ += err * CURRENT_LOOP_TS;
    if (hfi->integ >  HFI_INTEG_MAX) hfi->integ =  HFI_INTEG_MAX;
    if (hfi->integ < -HFI_INTEG_MAX) hfi->integ = -HFI_INTEG_MAX;

    hfi->omega = HFI_KP * err + HFI_KI * hfi->integ;
    if (hfi->omega >  HFI_OMEGA_MAX) hfi->omega =  HFI_OMEGA_MAX;
    if (hfi->omega < -HFI_OMEGA_MAX) hfi->omega = -HFI_OMEGA_MAX;

    /* ---------- ⑤ 压控振荡(积分) → 电角度估计 ---------- */
    hfi->theta += hfi->omega * CURRENT_LOOP_TS;
    if (hfi->theta >= TWO_PI)      hfi->theta -= TWO_PI;
    else if (hfi->theta < 0.0f)    hfi->theta += TWO_PI;

    return hfi->theta;
}