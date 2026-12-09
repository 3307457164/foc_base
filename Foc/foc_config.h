#ifndef __FOC_CONF_H__
#define __FOC_CONF_H__


#include "foc_type.h"
#include "foc_transform.h"
#include "foc_svpwm.h"
#include "foc_pid.h"
#include "foc_profile.h"
#include "foc_observer.h"
#include "foc_pll.h"
#include "foc_if_start.h"
#include "foc_hfi.h"



#include "motor_driver.h"
#include "main.h"
#include "encoder.h"
#include "current_sense.h"

#include "fault.h"
#include <stdio.h>
#include <math.h>

extern Foc_t g_foc;
extern Pid_t g_pid_id;
extern Pid_t g_pid_iq;
extern Pid_t g_pid_speed;
extern Pid_t g_pid_pos;

extern uint8_t g_use_encoder;

uint8_t foc_align_rotor(void);
void foc_if_start_enter(void);
#endif
