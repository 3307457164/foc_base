#include "foc_config.h"

Foc_t g_foc;

Pid_t g_pid_id;
Pid_t g_pid_iq;
Pid_t g_pid_speed;
Pid_t g_pid_pos;

//无感or有感
uint8_t g_use_encoder = USE_ENCODER_DEFAULT;

static uint16_t s_spd_div=0;

/* ---------- 角度源：唯一决定 g_foc.theta 的地方 ---------- */
static float foc_angle_get(void)
{
    switch (g_foc.src)
    {
    case SRC_ENCODER: return encoder_get_elec_angle(&g_kth7823);

    case SRC_EMF_OBS: return g_pll.theta;

    case SRC_FORCED:  /* 开环：自己积分，就是原来 OPENLOOP 分支干的事 */
        g_foc.theta += OPENLOOP_STEP;
        if (g_foc.theta >= TWO_PI) g_foc.theta -= TWO_PI;
        return g_foc.theta;

    case SRC_HFI:     return g_hfi.theta;/* 下一步才实现 */
    default:          return g_foc.theta;
    }
}

/* ---------- 给定：唯一按模式分支的地方，只产出 id_target / iq_target ---------- */
static void foc_mode_step(void)
{
    switch (g_foc.mode)
    {
        case FOC_MODE_SPEED:
        case FOC_MODE_POSITION:
        if (++s_spd_div >= SPEED_LOOP_DIV)
        {
            fault_slow_update();
            s_spd_div = 0;

            if (g_foc.mode == FOC_MODE_POSITION)
            {
                float now = profile_get_pos();
                if (g_profile.start_request)
                {
                    g_profile.start_request = 0;
                    profile_start(&g_profile, now, g_profile.start_delta);
                }
                profile_update(&g_profile, SPEED_LOOP_TS);

                g_pid_pos.target   = g_profile.theta_target;
                g_pid_pos.feedback = now;
                pid_update(&g_pid_pos);

                g_foc.rpm_ramp = g_profile.omega_target * 60.0f / TWO_PI + g_pid_pos.output;
            }
            else
            {
                g_foc.rpm_ramp = profile_slew(g_foc.rpm_target, g_foc.rpm_ramp,PROFILE_AMAX_RPM_S, SPEED_LOOP_TS);
            }
            g_pid_speed.target   = g_foc.rpm_ramp;
            g_pid_speed.feedback = g_use_encoder ? encoder_get_speed_rpm(&g_kth7823): (g_pll.omega_filt * 60.0f / (TWO_PI * MOTOR_POLE_PAIRS));
            pid_update(&g_pid_speed);
            g_foc.iq_target = g_pid_speed.output;
        }
        break;
    case FOC_MODE_CURRENT:
        /* 给定由命令层直接写 id_target/iq_target，这里什么都不做 */
        break;
    case FOC_MODE_IF_START:
        /* 给定已经在第 0 步由启动流程写好，这里不能碰 */
        break;
    case FOC_MODE_STOP:
    default:
        g_foc.id_target = 0.0f;
        g_foc.iq_target = 0.0f;
        break;
    }
}

/* ---------- 电流环：无条件跑，给定从哪来它不管 ---------- */
static void foc_current_loop(void)
{
    float vd_ff = 0.0f;
    float vq_ff = 0.0f;
    float vmax  = (g_current.vbus > VBUS_MIN_RUN) ? (g_current.vbus / SQRT3)
                                                  : (VBUS_MIN_RUN / SQRT3);
    float vd_avail = vmax;
    float vq_avail = vmax;

    if (g_foc.mode == FOC_MODE_STOP)
    {
        g_foc.vd = 0.0f;
        g_foc.vq = 0.0f;
        return;
    }

    /* HFI 阶段：绕过整个电流环，vd 直接等于注入量，vq = 0 */
    if (g_foc.src == SRC_HFI)
    {
        g_foc.vd = HFI_VOLT * g_hfi.sin_t;   /* 沿 d̂ 轴脉动，幅值 ±0.2V */
        g_foc.vq = 0.0f;
        return;
    }

    /* 前馈只跟转速和 id/iq 有关，PI 之前就能算；顺便定出 PI 这一拍的额度 */
    if (g_foc.mode == FOC_MODE_CURRENT || g_foc.mode == FOC_MODE_SPEED || g_foc.mode == FOC_MODE_POSITION)
    {
        float omega_m = 0.0f;
        float omega_e = 0.0f;

        if ((g_foc.mode == FOC_MODE_SPEED) && (!g_use_encoder))
        {
            omega_e = g_pll.omega_filt;
            omega_m = omega_e / (float)MOTOR_POLE_PAIRS;
        }
        else
        {
            omega_m = encoder_get_mech_speed(&g_kth7823);
            omega_e = encoder_get_elec_speed(&g_kth7823);
        }

        vd_ff = -omega_e * MOTOR_LQ * g_foc.iq;
        vq_ff =  EMF_KE * omega_m + omega_e * MOTOR_LD * g_foc.id;

        vd_avail = vmax - fabsf(vd_ff);   if (vd_avail < 0.0f) vd_avail = 0.0f;
        vq_avail = vmax - fabsf(vq_ff);   if (vq_avail < 0.0f) vq_avail = 0.0f;
    }

    g_pid_id.out_max =  vd_avail;
    g_pid_id.out_min = -vd_avail;
    g_pid_iq.out_max =  vq_avail;
    g_pid_iq.out_min = -vq_avail;

    g_pid_id.target   = g_foc.id_target;
    g_pid_id.feedback = g_foc.id;
    pid_update(&g_pid_id);
    g_foc.vd = g_pid_id.output;

    g_pid_iq.target   = g_foc.iq_target;
    g_pid_iq.feedback = g_foc.iq;
    pid_update(&g_pid_iq);
    g_foc.vq = g_pid_iq.output;

    /* 前馈加上去 + 电压圆兜底，保证送进 SVPWM 的矢量一定在圆内 */
    g_foc.vd += vd_ff;
    g_foc.vq += vq_ff;

    float mag2 = g_foc.vd * g_foc.vd + g_foc.vq * g_foc.vq;
    if (mag2 > vmax * vmax)
    {
        float k = vmax / sqrtf(mag2);
        g_foc.vd *= k;
        g_foc.vq *= k;
    }
}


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
            g_foc.id_target = g_if_start.id_a;
            g_foc.iq_target = g_if_start.iq_a;


            if (rst == IF_START_READY)
            {
                g_foc.rpm_ramp   = g_if_start.rpm;

                /* 预置速度环积分，避免切换瞬间 iq 掉到 0 造成掉速 */
                g_pid_speed.error_last = 0.0f;
                g_pid_speed.integral   = IF_START_SWITCH_IQ / PID_KI_SPEED;
                g_pid_speed.output     = IF_START_SWITCH_IQ;

                g_foc.mode = FOC_MODE_SPEED;
                g_foc.src = g_use_encoder ? SRC_ENCODER : SRC_EMF_OBS;
            }
            else if (rst == IF_START_FAILED)
            {
                g_foc.mode = FOC_MODE_STOP;
            }
        }

        /* ---------- 第1步：先定这一拍的电角度 ---------- */
        /* 这一拍的电角度：启动期由启动流程接管，其余交给角度源 */
        if (g_foc.mode == FOC_MODE_IF_START) g_foc.theta = g_if_start.theta;
        else                                 g_foc.theta = foc_angle_get();

        /* ---------- 第2步：算这一拍的电流真实反馈 id/iq ---------- */
        clarke(&g_foc,g_current.iu,g_current.iv,g_current.iw);//三相变为ialpha ibeta
        park(&g_foc);//变为id iq

        if (g_foc.src == SRC_HFI) hfi_update(&g_hfi, g_foc.iq);

        /* ---------- 第3步：给定（唯一按模式分支的地方） ---------- */
        foc_mode_step();

        /* ---------- 第4步：电流环（无条件） ---------- */
        foc_current_loop();

        /* ---------- 第5步：输出三相占空比   ---------- */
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
