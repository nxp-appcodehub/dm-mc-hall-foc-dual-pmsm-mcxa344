/*
 * Copyright 2026 NXP
 * All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef _M2_AUTOMATIC_CONTROL_H_
#define _M2_AUTOMATIC_CONTROL_H_

#include "amclib.h"
#include "motor_control.h"

typedef enum
{
	M2_Stop        	= 0,
	M2_Low_Speed 	= 1,
	M2_High_Speed  	= 2
}M2_State_t;

typedef struct
{
	M2_State_t 					State;
    frac16_t					w_el_Req_startup;
	frac16_t 					w_el_Req_reverse;
	bool_t                      start;
	bool_t 						reverse;
    bool_t                      control_OnOff;
	GFLIB_RAMP_T_F32			Ramp_Low_Speed;
	frac16_t 					startup_vQ;
	frac16_t 					startup_iQ;

}M2_automatic_control_t;

extern M2_automatic_control_t	M2_auto_ctrl;

typedef void (*pfcn_void)(mc_t *ptr);

extern pfcn_void M2_AUTOMATIC_CONTROL[];

#endif /* _M2_AUTOMATIC_CONTROL_H_  */
