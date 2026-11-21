#ifndef __MOTOR_DRI_H__
#define __MOTOR_DRI_H__

#include "main.h"
#include "tim.h"
#include "foc_config.h"

/* CH4 不接引脚,只借它的 OC4REF 给 TRGO 当"采样时刻标尺".
   中心对齐模式下计数器峰顶(ARR)就是"三相下桥同时导通"窗口的正中心,
   但触发点不能正好取在峰顶:OC4REF 在计数器极值处只有 1 个计数宽的电平缺口
   (1/170MHz = 5.9ns),而 ADC 时钟是 PCLK/4 = 42.5MHz(23.5ns),
   这么窄的缺口会被 ADC 完全漏掉 -> 一个触发都收不到.
   所以从峰顶往回退 OFFSET 个计数:400 计数 = 2.35us,
   缺口有 4.7us 宽(绰绰有余),触发点还稳稳落在 21.4us 的窗口里. */
#define MOTOR_SAMPLE_OFFSET 400U
#define MOTOR_SAMPLE_CCR    ((uint32_t)(UVW_ARR) - MOTOR_SAMPLE_OFFSET)

void motor_driver_init(void);
void motor_driver_disable(void);
void motor_driver_enable(void);
void motor_drive_pwm_update(Foc_t* foc_param);

#endif