#include "foc_if_start.h"

IfStart_t g_if_start;

/* 把角度折到 [-π, π] */
static float wrap_pi(float a)
{
    while (a >  PI) a -= TWO_PI;
    while (a < -PI) a += TWO_PI;
    return a;
}

void foc_if_start_reset(IfStart_t *st)
{
    st->rpm       = 0.0f;
    st->theta     = 0.0f;
    st->emf       = 0.0f;
    st->angle_err = 0.0f;
    st->tick      = 0;
    st->failed    = 0u;
    st->id_a = 0.0f;
    st->iq_a = 0.0f;
}

/**
 * @brief I/F 强拖推进一拍
 * @param st         启动状态
 * @param emf        当前反电动势模长 |ê|(V)
 * @param pll_theta  PLL 观测到的电角度(rad)
 * @param pll_locked PLL 是否已锁定
 * @return IF_START_RUNNING / IF_START_READY / IF_START_FAILED
 */
uint8_t foc_if_start_update(IfStart_t *st, float emf, float pll_theta, uint8_t pll_locked)
{
    float dth;

    st->emf = emf;

    /* 1) 转速按斜率上升 */
    st->rpm += IF_START_RAMP_RPM_S * CURRENT_LOOP_TS;
    if (st->rpm > IF_START_SWITCH_RPM)
    {
        st->rpm = IF_START_SWITCH_RPM;
    }

    /* 2) 电角度按这个转速推进 (每拍按照转速rad/s增加电角度)*/
    st->theta += st->rpm * (TWO_PI / 60.0f) * (float)MOTOR_POLE_PAIRS * CURRENT_LOOP_TS;
    if (st->theta >= TWO_PI)
    {
        st->theta -= TWO_PI;
    }

    st->tick++;
    /* 起步段给大电流冲破静摩擦；之后回到正常强拖电流 */
    if (st->tick < (IF_START_BREAK_MS * 20u)) st->iq_a = IF_START_IQ_BREAK;
    else st->iq_a = IF_START_IQ_A;
    st->id_a = 0.0f;

    /* 3) 切换判据：反电动势够大 + PLL 锁上 + 两个角度对得上 */
    dth = wrap_pi(st->theta - pll_theta);
    if (dth < 0.0f) dth = -dth;
    st->angle_err = dth;

    if (pll_locked && (emf > IF_START_SWITCH_EMF) && (st->rpm >= (IF_START_SWITCH_RPM - 1.0f)) && (dth < (IF_START_SWITCH_ANGLE * PI / 180.0f)))
    {
        return IF_START_READY;
    }

    if (st->tick > (IF_START_TIMEOUT_MS * 20u))
    {
        st->failed = 1u;
        return IF_START_FAILED;
    }

    return IF_START_RUNNING;
}