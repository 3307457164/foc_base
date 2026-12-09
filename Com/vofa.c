#include "vofa.h"

//发送结构体实例
static VofaSend_t s_vofa_send;

static float wrap_pm_pi(float a)
{
    while (a >  PI) a -= TWO_PI;
    while (a < -PI) a += TWO_PI;
    return a;
}

/// @brief vofa数据处理函数
/// @param  无
static void Vofa_Data_Process(void)
{
    //把要发送的数据复制到byte_data stm32为小端(一个float为4字节 低地址存低位数据高地址存高位数据) vofa也是按照小端解析的
    memcpy(s_vofa_send.byte_data_array,s_vofa_send.send_data_array,DATA_NUM * sizeof(float));
    s_vofa_send.byte_data_array[DATA_LEN-4] = 0x00;
    s_vofa_send.byte_data_array[DATA_LEN-3] = 0x00;
    s_vofa_send.byte_data_array[DATA_LEN-2] = 0x80;
    s_vofa_send.byte_data_array[DATA_LEN-1] = 0x7F;

    HAL_UART_Transmit(&huart1,(uint8_t*)s_vofa_send.byte_data_array,DATA_LEN,10);
}

/// @brief vofa发送函数
/// @param 无 
void Vofa_Send_Task(void)
{
    //填需要发送的数据 需要观察的变量等
    s_vofa_send.send_data_array[0] = (float)g_foc.mode;
    s_vofa_send.send_data_array[1] = g_foc.id;          /* 实测 */
    s_vofa_send.send_data_array[2] = g_foc.iq_target;
    s_vofa_send.send_data_array[3] = g_foc.iq;
    s_vofa_send.send_data_array[4] = g_foc.vd;          /* PI 输出 */
    s_vofa_send.send_data_array[5] = g_foc.vq;   /* 总 q 轴指令电压(含前馈) */
    s_vofa_send.send_data_array[6] = g_current.vbus;
    s_vofa_send.send_data_array[7] = encoder_get_speed_rpm(&g_kth7823);
    /* ---------- 观测器验证用 ---------- */
    s_vofa_send.send_data_array[8]  = g_hfi.omega;                        /* 估计电角速度 */
    s_vofa_send.send_data_array[9]  = wrap_pm_pi(g_hfi.theta - encoder_get_elec_angle(&g_kth7823)); /* ★ 差值，看这一条 */
    s_vofa_send.send_data_array[10] = g_hfi.theta;                        /* 估计角 */
    s_vofa_send.send_data_array[11] = g_hfi.iq_demod;                     /* 解调幅值 */

    Vofa_Data_Process();
}