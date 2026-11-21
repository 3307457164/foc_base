#ifndef __FOC_HANDLE_H__
#define __FOC_HANDLE_H__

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
}Foc_t;


#endif