#ifndef __FOC_SVPWM_H__
#define __FOC_SVPWM_H__

#include "tim.h"
#include "foc_type.h"
#include "foc_config.h"

void svpwm_calc(Foc_t* foc_param);
void deadtime_compensate(Foc_t* foc_param);
#endif  