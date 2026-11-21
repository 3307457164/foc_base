#include "foc_profile.h"
#include "encoder.h"
#include "math.h"

Profile_t g_profile;

/**
 * @brief 规划器用的位置轴：多圈连续位置，不会在过 2π 时跳回 0 
 * @param  NONE
 * @return 累计走过的机械弧度值
 */
float profile_get_pos(void)
{
    return encoder_get_mech_angle_total(&g_kth7823);
}

/**
 * @brief 初始化梯形加速规划值
 * @param p 规划结构体实例
 * @param v_max 最大速度 rad/s
 * @param a_max 最大加速度  rad/s²
 */
void profile_init(Profile_t *p, float v_max, float a_max)
{
    p->v_max = v_max;
    p->a_max = a_max;

    p->start_pos = 0.0f;
    p->dir       = 1.0f;
    p->dist      = 0.0f;
    p->t_acc     = 0.0f;
    p->t_cruise  = 0.0f;
    p->t_total   = 0.0f;
    p->v_peak    = 0.0f;

    p->t            = 0.0f;
    p->theta_target = 0.0f;
    p->omega_target = 0.0f;
    p->alpha_target = 0.0f;

    p->start_request = 0;
    p->start_delta   = 0.0f;
    p->running       = 0;
}

/**
 * @brief 
 * @param p 
 * @param now_pos 
 * @param delta_pos 
 */
void profile_start(Profile_t *p, float now_pos, float delta_pos)
{
    float d = fabsf(delta_pos);//
    float t1;

    p->start_pos = now_pos;
    p->dir       = (delta_pos < 0.0f) ? -1.0f : 1.0f;
    p->dist      = d;
    p->t         = 0.0f;
    p->theta_target = now_pos;
    p->omega_target = 0.0f;
    p->alpha_target = 0.0f;

    if (d <= 0.0f)                 /* 零位移：直接算到位 */
    {
        p->t_acc    = 0.0f;
        p->t_cruise = 0.0f;
        p->t_total  = 0.0f;
        p->v_peak   = 0.0f;
        p->running  = 0;
        return;
    }

    t1 = p->v_max / p->a_max;      /* 从 0 加到 Vmax 要多久 */

    if (p->a_max * t1 * t1 >= d)   /* 2×加速段距离 ≥ 总距离 → 到不了 Vmax，三角形 */
    {
        t1 = sqrtf(d / p->a_max);
        p->v_peak   = p->a_max * t1;
        p->t_acc    = t1;
        p->t_cruise = 0.0f;
        p->t_total  = 2.0f * t1;
    }
    else                           /* 够长 → 梯形：加速 + 匀速 + 减速 */
    {
        float d_acc = 0.5f * p->a_max * t1 * t1;
        p->v_peak   = p->v_max;
        p->t_acc    = t1;
        p->t_cruise = (d - 2.0f * d_acc) / p->v_max;
        p->t_total  = 2.0f * t1 + p->t_cruise;
    }

    p->running = 1;
}

/**
 * @brief 往前推一拍，dt = 2ms。这一函数就是那三条分段公式 
 * @param p 梯形规划结构体实例
 * @param dt 多久执行一次
 */
void profile_update(Profile_t *p, float dt)
{
    float s;                  /* 已走位移(正值) */
    float t_cruise_end;

    if (!p->running)          /* 没在走：钉在终点 */
    {
        p->theta_target = p->start_pos + p->dir * p->dist;
        p->omega_target = 0.0f;
        p->alpha_target = 0.0f;
        return;
    }
    p->t += dt; 
    t_cruise_end = p->t_acc + p->t_cruise;
    if (p->t < p->t_acc)
    {
        /* ① 加速段：a = +A */
        p->alpha_target =  p->a_max;
        p->omega_target =  p->a_max * p->t;
        s               =  0.5f * p->a_max * p->t * p->t;
    }
    else if (p->t < t_cruise_end)
    {
        /* ② 匀速段：a = 0 */
        float td = p->t - p->t_acc;
        p->alpha_target = 0.0f;
        p->omega_target = p->v_peak;
        s               = 0.5f * p->a_max * p->t_acc * p->t_acc + p->v_peak * td;
    }
    else if (p->t < p->t_total)
    {
        /* ③ 减速段：a = -A，走的距离 = 总距离 - 剩余时间的刹车距离 */
        float td   = p->t - t_cruise_end;
        float trem = p->t_total - p->t;
        p->alpha_target = -p->a_max;
        p->omega_target =  p->v_peak - p->a_max * td;
        s               =  p->dist - 0.5f * p->a_max * trem * trem;
    }
    else
    {
        /* ④ 到位 */
        p->alpha_target = 0.0f;
        p->omega_target = 0.0f;
        s               = p->dist;
        p->running      = 0;
    }

    p->theta_target = p->start_pos + p->dir * s;
    p->omega_target *= p->dir;   /* 速度/加速度带上方向 */
    p->alpha_target *= p->dir;
}

/**
 * @brief 通用斜坡：把 now 朝 cmd 推，一拍最多动 rate_max*dt
 * @param cmd      目标值
 * @param now      当前值
 * @param rate_max 最大变化率(rpm/s)
 * @param dt       执行周期(s)
 */
float profile_slew(float cmd, float now, float rate_max, float dt)
{
    float step = rate_max * dt;
    float d    = cmd - now;

    if (d >  step) return now + step;
    if (d < -step) return now - step;
    return cmd;
}

/* 终止轨迹：把参考点挪到"现在的位置"，这样切模式不会跳 */
void profile_stop(Profile_t *p)
{
    p->running   = 0;
    p->dist      = 0.0f;
    p->dir       = 1.0f;
    p->start_pos = profile_get_pos();
    p->theta_target = p->start_pos;
    p->omega_target = 0.0f;
    p->alpha_target = 0.0f;
    p->start_request = 0;
}