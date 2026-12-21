/*
 * Copyright 2026 NXP
 * All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "M2_automatic_control.h"

M2_automatic_control_t	M2_auto_ctrl;

static void state_Stop(mc_t *ptr);
static void state_Low_Speed(mc_t *ptr);
static void state_High_Speed(mc_t *ptr);

pfcn_void M2_AUTOMATIC_CONTROL[3] = {state_Stop, state_Low_Speed, state_High_Speed};

static void trans_Low_to_High_Speed(mc_t *ptr);
static void trans_High_to_Low_Speed(mc_t *ptr);



#pragma GCC push_options
#pragma GCC optimize ("Os")
static void state_Stop(mc_t *ptr)
{
    /* Disable PWM outputs */
	MCDRV_eFlexPwmOutDis(&ptr->eflexPwm);

	M2_auto_ctrl.Ramp_Low_Speed.f32State 	= 0;
	M2_auto_ctrl.start                    	= true;
	M2_auto_ctrl.reverse 					= false;

	ptr->Control_mode 						= CurrentControl;
	ptr->foc.Torque_Limiter_OnOff 			= true;
	ptr->foc.w_el 							= 0;
	ptr->foc.Theta_el 						= 0;
	ptr->foc.PI_w.f32IAccK_1 				= 0;
	ptr->foc.PI_d.f32IAccK_1				= 0;
	ptr->foc.PI_q.f32IAccK_1				= 0;
	ptr->foc.Ramp_speed.f32State 			= 0;
	ptr->foc.i_DQ_Req.f16D   				= 0;
	ptr->foc.i_DQ_Req.f16Q   				= 0;
	ptr->foc.uDQReq.f16D   					= 0;
	ptr->foc.uDQReq.f16Q   					= 0;
	ptr->foc.FW_OnOff 						= false;
	ptr->foc.PI_q.f16LowerLim 				= FRAC16(-0.2/M2_U_MAX);
	ptr->foc.PI_q.f16UpperLim 				= FRAC16(0.2/M2_U_MAX);
	ptr->foc.PI_Te_lim.f16InErrK_1			= 0;

	ptr->Hall.Stall.edge_count 				= 0;
	ptr->Hall.w_el 							= 0;
	ptr->Hall.LPF_w_el.f16FltBfrX[0] 		= 0;
	ptr->Hall.LPF_w_el.f32FltBfrY[0] 		= 0;
	ptr->Hall.w_el_Filt 					= 0;
	ptr->Hall.integ.f32IAccK_1 				= 0;
	ptr->Hall.integ.f16InValK_1 			= 0;
	ptr->Hall.Theta_el 						= 0;
#if HALL_PLL
	ptr->Hall.PI_PLL.f32IAccK_1				= 0;
	ptr->Hall.PI_PLL.f16InErrK_1			= 0;
	ptr->Hall.integ_PLL.f32IAccK_1 			= 0;
	ptr->Hall.integ_PLL.f16InValK_1 		= 0;
#endif
	ptr->Hall.Theta_el_PLL 					= 0;
	ptr->Hall.edge_count 					= 0;
	ptr->Hall.speed_predict_OnOff			= false;

	CTIMER2->TCR |= CTIMER_TCR_CRST_MASK;
	CTIMER2->TCR &= ~CTIMER_TCR_CRST_MASK;

	if(ptr->foc.w_el_Req!=0)
	{
	    /* Enable PWM outputs */
		MCDRV_eFlexPwmOutEn(&ptr->eflexPwm);

		// define startup required speed
		if((ptr->foc.w_el_Req > 0) && (ptr->foc.w_el_Req < M2_auto_ctrl.w_el_Req_startup))
		{
			ptr->foc.w_el_Req_Frm = M2_auto_ctrl.w_el_Req_startup;
			ptr->foc.w_el_Req_Cmd = M2_auto_ctrl.w_el_Req_startup;
			ptr->foc.w_el_Req 	  = M2_auto_ctrl.w_el_Req_startup;
		}
		if((ptr->foc.w_el_Req < 0) && (ptr->foc.w_el_Req > -M2_auto_ctrl.w_el_Req_startup))
		{
			ptr->foc.w_el_Req_Frm = -M2_auto_ctrl.w_el_Req_startup;
			ptr->foc.w_el_Req_Cmd = -M2_auto_ctrl.w_el_Req_startup;
			ptr->foc.w_el_Req 	  = -M2_auto_ctrl.w_el_Req_startup;
		}

		if(ptr->foc.w_el_Req < 0)
		{
			ptr->foc.PI_Te_lim.f32IAccK_1 = MLIB_Conv_F32s(ptr->foc.PI_q.f16LowerLim);
		}
		if(ptr->foc.w_el_Req > 0)
		{
			ptr->foc.PI_Te_lim.f32IAccK_1 = MLIB_Conv_F32s(ptr->foc.PI_q.f16UpperLim);
		}

		M2_auto_ctrl.State = M2_Low_Speed;
	}
}
#pragma GCC pop_options



static void state_Low_Speed(mc_t *ptr)
{
	ptr->Control_mode 						= CurrentControl;
	ptr->foc.Torque_Limiter_OnOff 			= true;

	ptr->foc.w_el = ptr->Hall.w_el_Filt;

	if(ptr->foc.w_el_Req>0)
	{
		ptr->foc.PI_q.f16LowerLim	= 0;
		ptr->foc.i_DQ_Req.f16D 		= 0;
		ptr->foc.i_DQ_Req.f16Q 		= MLIB_Conv_F16l(GFLIB_Ramp_F32(MLIB_Conv_F32s(M2_auto_ctrl.startup_iQ), &M2_auto_ctrl.Ramp_Low_Speed));
		ptr->foc.Theta_el 			= ptr->Hall.StartUp_Position_P_avg;
	}
	if(ptr->foc.w_el_Req<0)
	{
		ptr->foc.PI_q.f16UpperLim	= 0;
		ptr->foc.i_DQ_Req.f16D 		= 0;
		ptr->foc.i_DQ_Req.f16Q 		= MLIB_Conv_F16l(GFLIB_Ramp_F32(-MLIB_Conv_F32s(M2_auto_ctrl.startup_iQ), &M2_auto_ctrl.Ramp_Low_Speed));
		ptr->foc.Theta_el 			= ptr->Hall.StartUp_Position_N_avg;
	}

	// stall action
	if((MLIB_Abs_F16(ptr->Hall.w_el) < M2_W_EL_MIN)||(ptr->Hall.Stall.Stall_Event==1))
	{
		ptr->Hall.w_el 						= 0;
		ptr->Hall.LPF_w_el.f16FltBfrX[0] 	= 0;
		ptr->Hall.LPF_w_el.f32FltBfrY[0] 	= 0;
		ptr->Hall.w_el_Filt 				= 0;
		ptr->foc.w_el 						= 0;

		if(ptr->foc.w_el_Req>0)
		{
			ptr->foc.Theta_el = MLIB_Add_F16(ptr->Hall.StartUp_Position_P_avg,ptr->Hall.Stall.Theta_shift);
		}
		if(ptr->foc.w_el_Req<0)
		{
			ptr->foc.Theta_el = MLIB_Sub_F16(ptr->Hall.StartUp_Position_N_avg,ptr->Hall.Stall.Theta_shift);
		}
		ptr->Hall.integ.f32IAccK_1 			= MLIB_Conv_F32s(ptr->foc.Theta_el);
		ptr->Hall.integ.f16InValK_1 		= ptr->foc.Theta_el;
		ptr->Hall.Theta_el 					= ptr->foc.Theta_el;
#if HALL_PLL
		ptr->Hall.PI_PLL.f32IAccK_1 		= 0;
		ptr->Hall.integ_PLL.f32IAccK_1 		= MLIB_Conv_F32s(ptr->foc.Theta_el);
		ptr->Hall.integ_PLL.f16InValK_1 	= ptr->foc.Theta_el;
#endif
		ptr->Hall.Theta_el_PLL 				= ptr->foc.Theta_el;
	}

	// interpolation and PLL init
	ptr->Hall.integ.f32IAccK_1 			= MLIB_Conv_F32s(ptr->foc.Theta_el);
	ptr->Hall.integ.f16InValK_1 		= ptr->foc.Theta_el;
	ptr->Hall.Theta_el 					= ptr->foc.Theta_el;
#if HALL_PLL
	ptr->Hall.PI_PLL.f32IAccK_1 		= MLIB_Conv_F32s(ptr->foc.w_el);
	ptr->Hall.integ_PLL.f32IAccK_1 		= MLIB_Conv_F32s(ptr->foc.Theta_el);
	ptr->Hall.integ_PLL.f16InValK_1 	= ptr->foc.Theta_el;
#endif
	ptr->Hall.Theta_el_PLL 				= ptr->foc.Theta_el;

	// startup edges passed
	if(MLIB_Abs_F32(ptr->Hall.edge_count) >= ptr->Hall.number_of_startup_edges)
	{
		M2_auto_ctrl.start = false;
	}
	if(MLIB_Abs_F32(ptr->Hall.edge_count) >= 1)
	{
		ptr->Hall.speed_predict_OnOff = true;
	}

	// slow down to reverse to negative speed
	if((ptr->foc.w_el_Req < 0) && (ptr->foc.w_el_Req_Ramp >= M2_auto_ctrl.w_el_Req_startup))
	{
		M2_auto_ctrl.reverse 			= 1;
		M2_auto_ctrl.w_el_Req_reverse 	= ptr->foc.w_el_Req;
		ptr->foc.w_el_Req 				= M2_auto_ctrl.w_el_Req_startup;
	}
	// slow down to reverse to positive speed
	if((ptr->foc.w_el_Req > 0) && (ptr->foc.w_el_Req_Ramp <= -M2_auto_ctrl.w_el_Req_startup))
	{
		M2_auto_ctrl.reverse 			= 1;
		M2_auto_ctrl.w_el_Req_reverse 	= ptr->foc.w_el_Req;
		ptr->foc.w_el_Req 				= -M2_auto_ctrl.w_el_Req_startup;
	}
	// go to stop for reverse
	if((MLIB_Abs_F16(ptr->foc.w_el_Req_Ramp) <= M2_auto_ctrl.w_el_Req_startup)&&(M2_auto_ctrl.reverse == 1))
	{
		ptr->foc.w_el_Req = M2_auto_ctrl.w_el_Req_reverse;
		M2_auto_ctrl.State = M2_Stop;
	}

	// go to High-Speed
	if((MLIB_Abs_F16(ptr->foc.w_el)>M2_W_EL_LOW_TO_HIGH)&&(M2_auto_ctrl.start==false))
	{
		trans_Low_to_High_Speed(ptr);
	}
	// go to stop
	if(ptr->foc.w_el_Req == 0)
	{
		M2_auto_ctrl.State = M2_Stop;
	}
}



static void trans_Low_to_High_Speed(mc_t *ptr)
{
	ptr->Control_mode 						= SpeedControl;
	ptr->foc.Torque_Limiter_OnOff 			= false;
	ptr->foc.PI_w.f16InErrK_1				= 0;
	ptr->foc.PI_w.f32IAccK_1 				= MLIB_Conv_F32s(ptr->foc.i_DQ.f16Q);
	ptr->foc.i_DQ_Req.f16Q 					= ptr->foc.i_DQ.f16Q;
	ptr->Hall.speed_predict_OnOff   		= false;
	M2_auto_ctrl.State 						= M2_High_Speed;
}



static void trans_High_to_Low_Speed(mc_t *ptr)
{
	ptr->Control_mode 						= CurrentControl;
	ptr->foc.Torque_Limiter_OnOff 			= true;
	ptr->foc.PI_w.f16InErrK_1				= 0;
	ptr->foc.PI_w.f32IAccK_1 				= 0;
	ptr->foc.PI_Te_lim.f32IAccK_1			= MLIB_Conv_F32s(ptr->foc.uDQReq.f16Q);
	ptr->Hall.speed_predict_OnOff 			= true;
	M2_auto_ctrl.State 						= M2_Low_Speed;
}



static void state_High_Speed(mc_t *ptr)
{
	ptr->Control_mode 						= SpeedControl;
	ptr->foc.Torque_Limiter_OnOff 			= false;

	// stall action
	if((MLIB_Abs_F16(ptr->Hall.w_el) < M2_W_EL_MIN)||(ptr->Hall.Stall.Stall_Event==1))
	{
		ptr->Hall.w_el 						= 0;
		ptr->Hall.LPF_w_el.f16FltBfrX[0] 	= 0;
		ptr->Hall.LPF_w_el.f32FltBfrY[0] 	= 0;
		ptr->Hall.w_el_Filt 				= 0;
		ptr->foc.w_el 						= 0;

		if(ptr->foc.w_el_Req>0)
		{
			ptr->foc.Theta_el = MLIB_Add_F16(ptr->Hall.StartUp_Position_P_avg,ptr->Hall.Stall.Theta_shift);
		}
		if(ptr->foc.w_el_Req<0)
		{
			ptr->foc.Theta_el = MLIB_Sub_F16(ptr->Hall.StartUp_Position_N_avg,ptr->Hall.Stall.Theta_shift);
		}
		ptr->Hall.integ.f32IAccK_1 			= MLIB_Conv_F32s(ptr->foc.Theta_el);
		ptr->Hall.integ.f16InValK_1 		= ptr->foc.Theta_el;
		ptr->Hall.Theta_el 					= ptr->foc.Theta_el;
#if HALL_PLL
		ptr->Hall.PI_PLL.f32IAccK_1 		= 0;
		ptr->Hall.integ_PLL.f32IAccK_1 		= MLIB_Conv_F32s(ptr->foc.Theta_el);
		ptr->Hall.integ_PLL.f16InValK_1 	= ptr->foc.Theta_el;
#endif
		ptr->Hall.Theta_el_PLL 				= ptr->foc.Theta_el;

		// go to Low-Speed
		trans_High_to_Low_Speed(ptr);
	}
	else
	{
		ptr->foc.Theta_el 	= ptr->Hall.Theta_el_PLL;
		ptr->foc.w_el 	 	= ptr->Hall.w_el_Filt;
	}

	// Field-Weakening on/off
	if(MLIB_Abs_F16(ptr->foc.w_el) > M2_W_EL_FW_LIM)
	{
		ptr->foc.FW_OnOff 	= true;
	}
	else if(MLIB_Abs_F16(ptr->foc.w_el) < MLIB_Sub_F16(M2_W_EL_FW_LIM,M2_W_EL_HYSTERESIS))
	{
		ptr->foc.FW_OnOff 	= false;
	}

	// go to Low-Speed
	if(MLIB_Abs_F16(ptr->foc.w_el)<M2_W_EL_HIGH_TO_LOW)
	{
		trans_High_to_Low_Speed(ptr);
	}
}


