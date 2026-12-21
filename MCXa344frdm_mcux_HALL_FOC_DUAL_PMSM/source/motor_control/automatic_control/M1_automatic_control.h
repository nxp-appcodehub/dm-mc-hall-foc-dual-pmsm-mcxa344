/*
 * Copyright 2026 NXP
 * All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef _M1_AUTOMATIC_CONTROL_H_
#define _M1_AUTOMATIC_CONTROL_H_

#include "amclib.h"
#include "motor_control.h"

typedef enum
{
	M1_Stop        	= 0,
	M1_Low_Speed 	= 1,
	M1_High_Speed  	= 2
}M1_State_t;

typedef struct
{
	M1_State_t 					State;
    frac16_t					w_el_Req_startup;
	frac16_t 					w_el_Req_reverse;
	bool_t                      start;
	bool_t 						reverse;
    bool_t                      control_OnOff;
	GFLIB_RAMP_T_F32			Ramp_Low_Speed;
	frac16_t 					startup_vQ;
	frac16_t 					startup_iQ;

}M1_automatic_control_t;

extern M1_automatic_control_t	M1_auto_ctrl;

typedef void (*pfcn_void)(mc_t *ptr);

extern pfcn_void M1_AUTOMATIC_CONTROL[];

#endif /* _M1_AUTOMATIC_CONTROL_H_  */
