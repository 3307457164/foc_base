#ifndef __FOC_PROFILE_H__
#define __FOC_PROFILE_H__

#include "main.h"

typedef struct 
{
    float v_max;    //巡航速度上限
    float a_max;  //加速度上限

    float start_pos; //起点绝对位置
    float dir;       //方向+-1
    float dist;      //总位移
    float t_acc;     //加速段时间
    float t_cruise;  //匀速段时间
    float t_total;   //总时长
    float v_peak;    //实际峰值速度

    //每执行一次位置环更新一次
    float t;         //已运行时间
    float theta_target;//规划位置(rad),位置环的目标
    float omega_target;//规划速度(rad/s),速度环的目标
    float alpha_target;//规划加速度rad/s²

    uint8_t start_request; //1=有一笔新请求等待处理
    float   start_delta;//请求的位移
    uint8_t running;//1=轨迹还在走
}Profile_t;

extern Profile_t g_profile;

void  profile_init(Profile_t *p, float v_max, float a_max);
void  profile_start(Profile_t *p, float now_pos, float delta_pos);
void  profile_update(Profile_t *p, float dt);
void  profile_stop(Profile_t *p);
float profile_get_pos(void);
float profile_slew(float cmd, float now, float rate_max, float dt);
#endif