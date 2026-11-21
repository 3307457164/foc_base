#include "foc_config.h"

Foc_t g_foc;

Pid_t g_pid_id;
Pid_t g_pid_iq;
Pid_t g_pid_speed;
Pid_t g_pid_pos;

//无感or有感
uint8_t g_use_encoder = USE_ENCODER_DEFAULT;

static uint16_t s_spd_div=0;

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)//50us
    {   
        //读取编码器角度
        encoder_update(&g_kth7823);
        current_sense_update(&g_current);   /* 更新三相电流 iu/iv/iw */

        /*检查是否有故障,故障就停机直接返回*/
        fault_fast_update();
        if (fault_is_active())
        {
            motor_driver_disable();
            /* 撤销运动目标和电流目标，防止清除故障后自动重新启动 */
            g_foc.rpm_target = 0.0f;
            g_foc.iq_target  = 0.0f;
            g_foc.id_target  = 0.0f;
            /* 输出电压清零 */
            g_foc.vd = 0.0f;
            g_foc.vq = 0.0f;
            /* 清除 PID 积分，防止故障清除后带上故障前积累的输出 */
            pid_reset(&g_pid_speed);
            pid_reset(&g_pid_pos);
            pid_reset(&g_pid_id);
            pid_reset(&g_pid_iq);

            return;      
        }

        /* ---------- 第0步：I/F 强拖启动推进 ---------- */
        if (g_foc.mode == FOC_MODE_IF_START)
        {
            float emf = sqrtf(g_emf_obs.e_hat_alpha * g_emf_obs.e_hat_alpha
                            + g_emf_obs.e_hat_beta  * g_emf_obs.e_hat_beta);

            uint8_t rst = foc_if_start_update(&g_if_start, emf,g_pll.theta, g_pll.locked);

            if (rst == IF_START_READY)
            {
                g_foc.rpm_ramp   = g_if_start.rpm;

                /* 预置速度环积分，避免切换瞬间 iq 掉到 0 造成掉速 */
                g_pid_speed.error_last = 0.0f;
                g_pid_speed.integral   = IF_START_SWITCH_IQ / PID_KI_SPEED;
                g_pid_speed.output     = IF_START_SWITCH_IQ;

                g_foc.mode = FOC_MODE_SPEED;
            }
            else if (rst == IF_START_FAILED)
            {
                g_foc.mode = FOC_MODE_STOP;
            }
        }
        /* ---------- 第1步：先定这一拍的电角度 ---------- */
        switch (g_foc.mode)
        {
            case FOC_MODE_IF_START:
                g_foc.theta = g_if_start.theta;
                break;
            case FOC_MODE_OPENLOOP:
                g_foc.theta += OPENLOOP_STEP;
                if (g_foc.theta >= TWO_PI)
                {
                    g_foc.theta -= TWO_PI;
                }
                break;
            case FOC_MODE_ENCODER:
            case FOC_MODE_CURRENT:
            case FOC_MODE_POSITION:              
                g_foc.theta = encoder_get_elec_angle(&g_kth7823);
                break;
            case FOC_MODE_SPEED:
                g_foc.theta = g_use_encoder ? encoder_get_elec_angle(&g_kth7823) : g_pll.theta;
                break;  
            case FOC_MODE_STOP:
            default:
                break;
        }
        /* ---------- 第2步：算这一拍的电流真实反馈 id/iq ---------- */
        clarke(&g_foc,g_current.iu,g_current.iv,g_current.iw);//三相变为ialpha ibeta
        park(&g_foc);//变为id iq

        /* ---------- 第2.5步：先算前馈，再算 PI 各自还剩多少额度 ----------
           前馈只跟转速和 id/iq 有关、跟 PI 无关，所以在 PI 之前就能算出来。
           先算它有两个用处：
             a) 定出 PI 这一拍的额度（这就是原来写死 6.5V 那个数的正确版本）
             b) 后面加在 PI 输出上
        */
        float vd_ff = 0.0f;
        float vq_ff = 0.0f;
        float vmax  = (g_current.vbus > VBUS_MIN_RUN) ? (g_current.vbus / SQRT3)
                                                      : (VBUS_MIN_RUN / SQRT3);
        float vd_avail = vmax;
        float vq_avail = vmax;

        if (g_foc.mode == FOC_MODE_CURRENT || g_foc.mode == FOC_MODE_SPEED   || g_foc.mode == FOC_MODE_POSITION)
        {
            float omega_m = 0.0f;
            float omega_e = 0.0f;
            if ((g_foc.mode == FOC_MODE_SPEED) && (!g_use_encoder))
            {
                /* 无感：转速来自观测器 */
                omega_e = g_pll.omega_filt;
                omega_m = omega_e / (float)MOTOR_POLE_PAIRS;
            }
            else
            {
                /* 有感 / CURRENT / POSITION：仍然用编码器 */
                omega_m = encoder_get_mech_speed(&g_kth7823);
                omega_e = encoder_get_elec_speed(&g_kth7823);
            }

            /* 反电动势前馈 + d/q 交叉耦合补偿 */
            vd_ff = -omega_e * MOTOR_LQ * g_foc.iq;
            vq_ff =  EMF_KE * omega_m + omega_e * MOTOR_LD * g_foc.id;

            /* 每一轴的额度 = 圆半径 − 前馈在这一轴上已经占掉的。
               前馈先花掉一块，剩下的才是 PI 的 —— 这就是那个死数 6.5 的位置 */
            vd_avail = vmax - fabsf(vd_ff);
            vq_avail = vmax - fabsf(vq_ff);
            if (vd_avail < 0.0f) vd_avail = 0.0f;
            if (vq_avail < 0.0f) vq_avail = 0.0f;
        }

        /* 把真实额度交给电流环 PI：抗积分饱和从此按真数收 */
        g_pid_id.out_max =  vd_avail;
        g_pid_id.out_min = -vd_avail;
        g_pid_iq.out_max =  vq_avail;
        g_pid_iq.out_min = -vq_avail;

         /* ---------- 第3步：根据实际idiq进行pid修正决定这一拍输出多少 vd/vq ---------- */
        switch (g_foc.mode)
        {
            case FOC_MODE_OPENLOOP:
                g_foc.vd = 0.0f;
                g_foc.vq = OPENLOOP_VOLT;
                break;

            case FOC_MODE_ENCODER:
                g_foc.vd    = 0.0f;
                g_foc.vq    = ENCODER_VOLT;
                break;
            case FOC_MODE_IF_START:
                g_foc.id_target = g_if_start.id_a;
                g_foc.iq_target = g_if_start.iq_a;
            case FOC_MODE_CURRENT:
                g_pid_id.target = g_foc.id_target;//把foc运行实际期望的目标给idpid目标值   
                g_pid_id.feedback = g_foc.id;
                pid_update(&g_pid_id);
                g_foc.vd = g_pid_id.output;

                g_pid_iq.target   = g_foc.iq_target;
                g_pid_iq.feedback = g_foc.iq;
                pid_update(&g_pid_iq);
                g_foc.vq = g_pid_iq.output;
                break;

            case FOC_MODE_SPEED:
            case FOC_MODE_POSITION:
                if (++s_spd_div >= SPEED_LOOP_DIV)
                {
                    /*慢速故障检测*/
                    fault_slow_update();
                    s_spd_div = 0;
                    /* 第 1 层：位置环（只有 POSITION 模式才跑） */
                    if (g_foc.mode == FOC_MODE_POSITION)
                    {
                        float now = profile_get_pos();   /* 未折叠的连续机械位置 */
                        /* 1) 有人登记了新目标，先受理（主循环和中断在这里交接） */
                        if (g_profile.start_request)
                        {
                            g_profile.start_request = 0;
                            profile_start(&g_profile, now, g_profile.start_delta);
                        }

                        /* 2) 轨迹发生器往前推 2ms，吐出"这一拍该在哪、该多快" */
                        profile_update(&g_profile, SPEED_LOOP_TS);
                        /* 3) 位置环降级成"残差修正器"：只修规划没料到的落后量。
                              第 0 拍 theta_target 就等于 now，误差为 0，
                              不会像以前那样一上来就甩一个满额转速出去 */
                        g_pid_pos.target   = g_profile.theta_target;
                        g_pid_pos.feedback = now;
                        pid_update(&g_pid_pos);
                        /* 4) 速度环目标 = 规划速度 + 残差修正 */
                        g_foc.rpm_ramp = g_profile.omega_target * 60.0f / TWO_PI + g_pid_pos.output;
                    }
                    else   /* SPEED：没有距离，只做"每拍最多涨/降多少"的斜坡 */
                    {
                        g_foc.rpm_ramp = profile_slew(g_foc.rpm_target,g_foc.rpm_ramp,PROFILE_AMAX_RPM_S,SPEED_LOOP_TS);
                    }
                /* ---------- 速度环：慢，每 2ms 跑一次 ---------- */
                    g_pid_speed.target   = g_foc.rpm_ramp;
                    g_pid_speed.feedback = g_use_encoder ? encoder_get_speed_rpm(&g_kth7823) : (g_pll.omega_filt * 60.0f / (TWO_PI * MOTOR_POLE_PAIRS));
                    pid_update(&g_pid_speed);
                    g_foc.iq_target = g_pid_speed.output;
                }
                /* ---------- 电流环：快，每 50µs 跑一次，和 CURRENT 模式一模一样 ---------- */
                g_pid_id.target   = g_foc.id_target;
                g_pid_id.feedback = g_foc.id;
                pid_update(&g_pid_id);
                g_foc.vd = g_pid_id.output;

                g_pid_iq.target   = g_foc.iq_target;
                g_pid_iq.feedback = g_foc.iq;
                pid_update(&g_pid_iq);
                g_foc.vq = g_pid_iq.output;
                break;

            case FOC_MODE_STOP:
            default:
                g_foc.vd = 0.0f;
                g_foc.vq = 0.0f;
                break;
        }
        /* ---------- 第3.5步：把前馈加上去 ---------- */
        g_foc.vd += vd_ff;
        g_foc.vq += vq_ff;
        /* ---------- 第3.6步：电压圆兜底限幅 ----------
           两轴各自都没超自己的额度，但合成后仍可能越圆（最坏差 √2 倍）。
           这里超了就按比例缩短、方向不变，保证送进 SVPWM 的电压矢量
           一定落在 6.93V 圆内 —— 不会再出现"duty 被悄悄压到 0~1"。 */
        float mag2 = g_foc.vd * g_foc.vd + g_foc.vq * g_foc.vq;
        if (mag2 > vmax * vmax)
        {
            float k = vmax / sqrtf(mag2);
            g_foc.vd *= k;
            g_foc.vq *= k;
        }
        inv_park(&g_foc);//反park -> vd vq转换为vα vβ
        inv_clarke(&g_foc);//反clarke -> vα vβ转换为vu vv vw
		emf_obs_update(&g_emf_obs, g_foc.valpha, g_foc.vbeta, g_foc.ialpha, g_foc.ibeta);
        pll_update(&g_pll,g_emf_obs.e_hat_alpha,g_emf_obs.e_hat_beta);
        if (g_foc.mode != FOC_MODE_STOP)
        {
            deadtime_compensate(&g_foc);
        }
        svpwm_calc(&g_foc);//svpwm 为vu vv vw加入偏移
        motor_drive_pwm_update(&g_foc);
    }
}

/**
 * @brief 一次性转子对齐：上电初始化时调用一次，之后没有"对齐模式"
 * @return 1 = 对齐成功  0 = 过程中出故障(母线掉了)，零点不可信
 * @note  只能在 TIM6 控制中断关闭时调用！
 *        中断里有自己的 switch，会把 vd/vq 和 CCR 改掉，两边会打架。
 */
uint8_t foc_align_rotor(void)
{
    uint16_t t;

    /* 母线滤波值爬得很慢，先直接跳到真值，免得占空比算错 */
    g_current.vbus = g_current.vbus_raw;

    /* --- 1) 给一个固定不动的电压矢量：theta = 0，电压全给 d 轴 --- */
    g_foc.theta = ALIGN_THETA;
    g_foc.vd    = ALIGN_VOLT;
    g_foc.vq    = 0.0f;

    inv_park(&g_foc);       /* vd/vq -> vα/vβ */
    inv_clarke(&g_foc);     /* vα/vβ -> vu/vv/vw */
    svpwm_calc(&g_foc);     /* 加零序偏移、除以母线 -> 占空比 */
    motor_drive_pwm_update(&g_foc);

    /* --- 2) 保持住：矢量不动，转子顺着磁拉力转到这个方向 --- */
    for (t = 0u; t < ALIGN_HOLD_MS; t++)
    {
        /* 中断还没开，这几样必须手动跑，否则编码器和母线都是冻住的 */
        encoder_update(&g_kth7823);
        current_sense_update(&g_current);
        fault_fast_update();

        if (fault_is_active()) break;   /* 故障*/
        HAL_Delay(1u);
    }

    /* --- 3) 趁电压还吸着、转子还贴着磁场，把这一刻记成电角度零点 ---
       (撤力后再记会被齿槽力往回拽一点，记下来的就不是对齐位置了) */
    if (!fault_is_active())
    {
        encoder_set_zero(&g_kth7823);
    }

    /* --- 4) 撤力：零矢量，三相占空比都是 50%，不产生任何转矩 --- */
    g_foc.vd = 0.0f;
    g_foc.vq = 0.0f;
    inv_park(&g_foc);
    inv_clarke(&g_foc);
    svpwm_calc(&g_foc);
    motor_drive_pwm_update(&g_foc);

    return fault_is_active() ? 0u : 1u;
}

/**
 * @brief 进入 I/F 强拖启动
 * @note  只能在电机静止、且已完成对齐之后调用
 */
void foc_if_start_enter(void)
{
    foc_if_start_reset(&g_if_start);

    g_foc.id_target = 0.0f;
    g_foc.iq_target = 0.0f;
    g_foc.rpm_ramp  = 0.0f;

    pid_reset(&g_pid_id);
    pid_reset(&g_pid_iq);
    pid_reset(&g_pid_speed);

    g_foc.mode = FOC_MODE_IF_START;
}