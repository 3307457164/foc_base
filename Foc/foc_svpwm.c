#include "foc_svpwm.h"
#include "board_config.h"


/* 补偿系数：按“我们想要的电流”大小线性淡入。
   0A → 0，满偏(±DEADTIME_CURRENT_FULL) → ±1 */
static float deadtime_gain(float iref)
{
    float k = iref / DEADTIME_CURRENT_FULL;

    if (k >  1.0f) k =  1.0f;
    if (k < -1.0f) k = -1.0f;

    return k;
}

/// @brief 补偿死区浪费的电压
/// @param foc_param foc结构体参数 
/// @param iu u相电流
/// @param iv v相电流
/// @param iw w相电流
/// @note  方向由“参考电流”(id_target/iq_target)决定，不再用实测电流：
///        参考电流干净、无噪声，而且阶跃一来它立刻就到目标值，
///        所以补偿从第一拍起就满额投入，积分器不需要先“憋”出死区电压。
void deadtime_compensate(Foc_t* foc_param)
{
    float c = cosf(foc_param->theta);
    float s = sinf(foc_param->theta);

    /* 反 Park：参考电流 dq -> αβ */
    float ia = foc_param->id_target * c - foc_param->iq_target * s;
    float ib = foc_param->id_target * s + foc_param->iq_target * c;

    /* 反 Clarke：αβ -> 三相参考电流 */
    float iu = ia;
    float iv = -0.5f * ia + SQRT3_OVER_2 * ib;
    float iw = -0.5f * ia - SQRT3_OVER_2 * ib;

    foc_param->vu_raw += DEADTIME_COMP_VOLT * deadtime_gain(iu);
    foc_param->vv_raw += DEADTIME_COMP_VOLT * deadtime_gain(iv);
    foc_param->vw_raw += DEADTIME_COMP_VOLT * deadtime_gain(iw);
}

/**
 * @brief 注入零序分量(电压偏移)
 * @param foc_param 
 */
void svpwm_calc(Foc_t* foc_param)
{
    float max = (foc_param->vu_raw > foc_param->vv_raw) ? (foc_param->vu_raw > foc_param->vw_raw ? foc_param->vu_raw : foc_param->vw_raw) : (foc_param->vv_raw > foc_param->vw_raw ? foc_param->vv_raw : foc_param->vw_raw);
    float min = (foc_param->vu_raw < foc_param->vv_raw) ? (foc_param->vu_raw < foc_param->vw_raw ? foc_param->vu_raw : foc_param->vw_raw) : (foc_param->vv_raw < foc_param->vw_raw ? foc_param->vv_raw : foc_param->vw_raw);

    float v_offset = -0.5f * (max+min);//计算最大可偏移量v0

    foc_param->vu_mod = foc_param->vu_raw + v_offset;
    foc_param->vv_mod = foc_param->vv_raw + v_offset;
    foc_param->vw_mod = foc_param->vw_raw + v_offset;

    /* 用实测母线电压：母线掉了，占空比自动变大顶回来 */
    float vbus = g_current.vbus;
    if (vbus < VBUS_MIN_RUN) {
        vbus = VBUS_MIN_RUN;    /* 防母线掉电时 0/0 出 NaN，那会把下面 6 个限幅全废掉 */
    }

    foc_param->duty_u = (foc_param->vu_mod / vbus) + 0.5f;
    foc_param->duty_v = (foc_param->vv_mod / vbus) + 0.5f;
    foc_param->duty_w = (foc_param->vw_mod / vbus) + 0.5f;

    if (foc_param->duty_u > 1.0f) foc_param->duty_u = 1.0f;
    if (foc_param->duty_u < 0.0f) foc_param->duty_u = 0.0f;
    if (foc_param->duty_v > 1.0f) foc_param->duty_v = 1.0f;
    if (foc_param->duty_v < 0.0f) foc_param->duty_v = 0.0f;
    if (foc_param->duty_w > 1.0f) foc_param->duty_w = 1.0f;
    if (foc_param->duty_w < 0.0f) foc_param->duty_w = 0.0f;

}