/*
 * Copyright 2026 NXP
 * All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef _MCDRV_EFLEX_PWM_H_
#define _MCDRV_EFLEX_PWM_H_

#include "mc_periph_init.h"

typedef struct
{
    PWM_Type 	       *pPwmBaseAddress;  	/* PWMA base address */
    GMCLIB_3COOR_T_F16  uABC;    			/* 3-phase pwm duty cycles */
    uint16_t 			PhASubNum;        	/* PWM0 phase A sub-module number */
    uint16_t 			PhBSubNum;        	/* PWM0 phase B sub-module number */
    uint16_t 			PhCSubNum;        	/* PWM0 phase C sub-module number */

} mcdrv_eflexPwm_t;

void MCDRV_eFlexPwm_FOC_Set(mcdrv_eflexPwm_t *this);

void MCDRV_eFlexPwmOutEn(mcdrv_eflexPwm_t *this);

void MCDRV_eFlexPwmOutDis(mcdrv_eflexPwm_t *this);

#endif /* _MCDRV_EFLEX_PWM_H_ */
