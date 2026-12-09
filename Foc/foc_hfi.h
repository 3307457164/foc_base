#ifndef __FOC_HFI_H__
#define __FOC_HFI_H__

#include "foc_type.h"

/*---------- 注入参数 -------------*/
#define HFI_FREQ_HZ 1000.0f                //注入频率1kHZ
#define HFI_MOEGA   (TWO_PI * HFI_FREQ_HZ) //注入角频率
#define HFI_VOLT    0.4f                   //注入电压

/*---------- 解调低通: ------------*/
#define HFI_LPF_FC    150.0f
#define HFI_LPF_ALPHA 0.046f  //截止频率fc=1/2πτ , τ = −Ts / ln(1−α)

typedef struct
{
    float theta;     /* 估计电角度(rad)，第一档不动 */
    float omega;     /* 估计电角速度(rad/s) */
    float integ;     /* PI 积分器 */
    float t;         /* 注入相位累加(rad) */
    float sin_t;     /* 本拍注入的载波 */
    float iq_demod;  /* 解调结果 ∝ sin 2Δθ，带符号，误差源 */
    float id_demod;  /* 解调结果 ∝ L0+L1cos2Δθ，磁极辨识用 */
} Hfi_t;

extern Hfi_t g_hfi;

void  hfi_init(Hfi_t* hfi);
float hfi_update(Hfi_t* hfi, float iq);



#endif