#ifndef __FOC__OBSERVER_H__
#define __FOC__OBSERVER_H__

#include "foc_type.h"

/* ---------------- 观测器整定参数 ---------------- */
#define EMF_OBS_WO          10000.0f /*观测器带宽10000rad/s 1592HZ，20khz的1/10左右(不超过1/10)*/
#define EMF_OBS_L           (0.5f*(MOTOR_LD + MOTOR_LQ))  /*平均电感*/
#define EMF_OBS_K1          (2.0f*EMF_OBS_WO*EMF_OBS_L-MOTOR_RS) /*1.140 ohm 2x带宽x平均电感-电机相电阻*/
#define EMF_OBS_K2          (EMF_OBS_L*EMF_OBS_WO*EMF_OBS_WO) /*6125 平均电感x带宽的平方*/
#define MOTOR_FLUX_LAMBDA   (EMF_KE / MOTOR_POLE_PAIRS) /*2.25mWb 永磁体磁链*/ 

typedef struct 
{
    /*   内部状态  */
    float i_hat_alpha; //估计电机电流α分量
    float i_hat_beta;  //估计电机电流β分量
    float e_hat_alpha;  //估计反电动势α分量
    float e_hat_beta;  //估计反电动势β分量

    float theta;       //估计电角度[0,2π]
    float omega;       //估计电角度速度(rad/s)
}Emf_Obs_t;

extern Emf_Obs_t g_emf_obs;

void emf_obs_init(Emf_Obs_t* obs);
void emf_obs_update(Emf_Obs_t* obs, float v_alpha, float v_beta,float i_alpha, float i_beta);

#endif