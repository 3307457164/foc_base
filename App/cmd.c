#include "cmd.h"
#include "usart.h"
#include <string.h>
#include "cmd_parser.h"
#include "foc_config.h"
#include "fault.h"

static uint8_t s_cmd_rx_buffer[CMD_RX_MAX_LEN+1];
static volatile uint8_t s_cmd_rx_size;
static volatile uint8_t s_cmd_rx_ready;

/* 用来拼接一条完整命令 */
static uint8_t s_cmd_line[CMD_LINE_MAX];
static uint8_t s_cmd_line_len;
static uint8_t s_cmd_line_overflow;//溢出标志位

/// @brief 收到命令后回复
/// @param text 回复的字符串内容
static void cmd_reply(const char *text)
{
    HAL_UART_Transmit(&huart3,(uint8_t *)text,(uint16_t)strlen(text),100U);
}

static void cmd_start_receive(void)
{
    HAL_UARTEx_ReceiveToIdle_IT(&huart3,s_cmd_rx_buffer,CMD_RX_MAX_LEN);
}

void cmd_init(void)
{
    s_cmd_rx_size       = 0;
    s_cmd_rx_ready      = 0;
    s_cmd_line_len      = 0;
    s_cmd_line_overflow = 0;

    cmd_start_receive();
}

/// @brief clear命令执行函数
/// @param cmd 
static void cmd_handle_clear(const Cmd_t *cmd)
{
    (void)cmd;
    fault_clear();
    if (fault_is_active())
    {
        printf("error\r\n");
        return;
    }

    /* 故障已清：把控制状态也一起复位，等价于"软重启" */
    g_foc.mode       = FOC_MODE_STOP;
    g_foc.rpm_target = 0.0f;
	g_foc.rpm_ramp   = 0.0f;
    g_foc.id_target  = 0.0f;
    g_foc.iq_target  = 0.0f;
    g_foc.vd         = 0.0f;
    g_foc.vq         = 0.0f;
    pid_reset(&g_pid_id);
    pid_reset(&g_pid_iq);
    pid_reset(&g_pid_speed);
    pid_reset(&g_pid_pos);
    profile_stop(&g_profile);
    motor_driver_disable();
    printf("ok\r\n");
}

/**
 * @brief stop 命令执行函数：撤力 + 关功率级，电机自由滑行
 * @param cmd 
 */
static void cmd_handle_stop(const Cmd_t *cmd)
{
    (void)cmd;
    g_foc.rpm_target = 0.0f;
    g_foc.iq_target  = 0.0f;
    g_foc.id_target  = 0.0f;
    g_foc.mode       = FOC_MODE_STOP;
	g_foc.rpm_ramp   = 0.0f;
    g_foc.vd         = 0.0f;
    g_foc.vq         = 0.0f;
    pid_reset(&g_pid_id);
    pid_reset(&g_pid_iq);
    pid_reset(&g_pid_speed);
    pid_reset(&g_pid_pos);
    profile_stop(&g_profile);
    motor_driver_disable();
    printf("ok\r\n");
}

/// @brief  rpm命令执行函数
/// @param cmd 
static void cmd_handle_rpm(const Cmd_t *cmd)
{
    /* 解析器只保证是整数，这里再判断允许的转速范围 */
    if ((cmd->rpm < -CMD_RPM_LIMIT) || (cmd->rpm > CMD_RPM_LIMIT))
    {
        printf("error\r\n");
        return;
    }
    /*
     * 非零速度必须有正常母线，并且不能存在未清除的锁存故障。
     */
    if ((cmd->rpm != 0) && (!fault_can_enable()))
    {
        printf("error\r\n");
        return;
    }

    /* 停机：直接撤力（无感低速没法闭环减速到 0） */
    if (cmd->rpm == 0)
    {
        g_foc.rpm_ramp = 0.0f;
        g_foc.mode     = FOC_MODE_STOP;
        printf("ok\r\n");
        return;
    }

    /* 无感闭环跑不到这么低：反电动势太小，观测器给不出可信角度 */
    if ((!g_use_encoder) && (fabsf((float)cmd->rpm) < SENSORLESS_MIN_RPM))
    {
        printf("error\r\n");
        return;
    }
    uint8_t start_from_zero = ((g_foc.mode == FOC_MODE_STOP) ||
                               (fabsf(g_foc.rpm_target) < 0.01f)) ? 1U : 0U;
    g_foc.rpm_target = (float)cmd->rpm;

    if (g_foc.mode == FOC_MODE_IF_START){}/* 正在强拖：只更新目标，不打断启动流程 */
    else if (g_use_encoder || (g_foc.mode != FOC_MODE_STOP))
    {
        if (start_from_zero)
        {
            g_foc.id_target = 0.0f;
            g_foc.iq_target = 0.0f;
            g_foc.vd = 0.0f;
            g_foc.vq = 0.0f;
            pid_reset(&g_pid_id);
            pid_reset(&g_pid_iq);
            pid_reset(&g_pid_speed);
        }
        /* 有感：随时可直接进 SPEED
           无感且已经在转：直接改目标 */
        g_foc.rpm_ramp = g_use_encoder ? encoder_get_speed_rpm(&g_kth7823) : (g_pll.omega_filt * 60.0f / (TWO_PI * MOTOR_POLE_PAIRS));
        g_foc.mode = FOC_MODE_SPEED;
        g_foc.src = g_use_encoder ? SRC_ENCODER : SRC_EMF_OBS;
        motor_driver_enable();
    }
    else
    {
        /* 无感 + 静止：I/F 强拖启动 */
        foc_if_start_enter();
        motor_driver_enable();
    }
    printf("ok\r\n");
}

/**
 * @brief pos 命令：相对当前位置走 N 度，走完停住
 * @param cmd
 */
static void cmd_handle_pos(const Cmd_t *cmd)
{
    if (!g_use_encoder)
    {
        printf("error\r\n");   /* 无感模式没有绝对位置，不支持位置控制 */
        return;
    }
    if ((cmd->pos_deg < -CMD_POS_LIMIT_DEG) || (cmd->pos_deg > CMD_POS_LIMIT_DEG))
    {
        printf("error\r\n");
        return;
    }
    if (!fault_can_enable())
    {
        printf("error\r\n");
                printf("error fault=0x%02lX vbus=%.2f\r\n",
               (unsigned long)fault_get_state(), g_current.vbus_raw);
        return;
    }

        /* 新一笔运动开始：清掉上一段留下的积分和周期计数，别让它掺和进来 */
    pid_reset(&g_pid_pos);
    pid_reset(&g_pid_speed);
    g_profile.omega_target = 0.0f;
    g_profile.alpha_target = 0.0f;


    g_foc.mode      = FOC_MODE_POSITION;
    g_foc.src = SRC_ENCODER;    /* 位置控制必须有绝对角度 */

    /* 只登记一笔请求，真正 start 交给 2ms 中断去做，免得和它抢结构体 */
    g_profile.start_delta = (float)cmd->pos_deg * TWO_PI / 360.0f;
    g_profile.start_request = 1;

    motor_driver_enable();
    printf("ok\r\n");
}

/**
 * @brief fault命令：打印当前锁存的故障状态
 */
static void cmd_handle_fault(const Cmd_t *cmd)
{
    uint32_t state = fault_get_state();

    (void)cmd;

    if (state == FAULT_NONE)
    {
        printf("fault=none\r\n");
        return;
    }

    printf("fault=0x%02lX ", (unsigned long)state);
    if ((state & FAULT_UV) != 0U)        printf("UV ");
    if ((state & FAULT_OV) != 0U)        printf("OV ");
    if ((state & FAULT_STALL) != 0U)     printf("STALL ");
    if ((state & FAULT_OVER_TEMP) != 0U) printf("OVERTEMP ");
    if ((state & FAULT_OC) != 0U)        printf("OC ");
    if ((state & FAULT_EMF_LOST) != 0U)  printf("EMF_LOST ");
    printf("\r\n");
}

/* 新增命令时，在这里增加一行 */
static const CmdItem_t s_cmd_table[] =
{
    { CMD_ID_CLEAR, cmd_handle_clear },
    { CMD_ID_RPM,   cmd_handle_rpm   },
    { CMD_ID_STOP,  cmd_handle_stop  },
    { CMD_ID_POS,   cmd_handle_pos   },
    { CMD_ID_FAULT, cmd_handle_fault },
};

/**
 * @brief 根据命令编号查找并执行处理函数
 * @param line 完整命令行
 */
static void cmd_dispatch(char *line)
{
    Cmd_t cmd;
    uint32_t i;

    if (!cmd_parser_parse(line, &cmd))
    {
        printf("error\r\n");
        return;
    }

    for (i = 0U; i < (sizeof(s_cmd_table) / sizeof(s_cmd_table[0])); i++)
    {
        if (cmd.id == s_cmd_table[i].id)
        {
            s_cmd_table[i].handler(&cmd);
            return;
        }
    }
    printf("error\r\n");
}

void cmd_task(void)
{
    uint16_t size;
    uint8_t rx_chunk[CMD_RX_MAX_LEN];

    /*没有接收到数据直接返回*/
    if (!s_cmd_rx_ready) return;
    
    /*接收中断回调可能会打断任务复制数组的任务，关闭中断*/
    __disable_irq();

    size = s_cmd_rx_size;
    if(size > CMD_RX_MAX_LEN) size = CMD_RX_MAX_LEN;

    memcpy(rx_chunk,s_cmd_rx_buffer,size);
    s_cmd_rx_ready = 0;//数据已经从缓冲区取出并处理 重新置0
    
    __enable_irq();

    /*数据处理*/
    /* 逐字节拼成完整命令行 */
    for (uint16_t i = 0; i < size; i++)
    {
        if ((rx_chunk[i] == '\r') || (rx_chunk[i] == '\n'))/* 回车或换行表示一条命令结束 */
        {
            if (s_cmd_line_overflow)  printf("error\r\n");/* 溢出 */
            else if (s_cmd_line_len > 0)
            {
                s_cmd_line[s_cmd_line_len] = '\0';
                cmd_dispatch((char *)s_cmd_line);
            }

            s_cmd_line_len      = 0;
            s_cmd_line_overflow = 0;
            continue;
        }

        if (s_cmd_line_len < (CMD_LINE_MAX - 1))
        {
            s_cmd_line[s_cmd_line_len] = rx_chunk[i];
            s_cmd_line_len++;
        }
        else s_cmd_line_overflow = 1;
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if(huart->Instance == USART3)
    {
        s_cmd_rx_size  = Size;
        s_cmd_rx_ready = 1;
        cmd_start_receive();
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        /* 出现溢出或帧错误后恢复接收 */
        cmd_start_receive();
    }
}
