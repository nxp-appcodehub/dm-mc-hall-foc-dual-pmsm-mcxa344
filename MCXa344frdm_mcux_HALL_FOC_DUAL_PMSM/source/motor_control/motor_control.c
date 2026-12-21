/*
 * Copyright 2026 NXP
 * All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "motor_control.h"
#include "M1_automatic_control.h"
#include "M2_automatic_control.h"

mc_t M1;
mc_t M2;

static void Slow_State_Init(mc_t *ptr);
static void Slow_State_Ready(mc_t *ptr);
static void Slow_State_Calib(mc_t *ptr);
static void Slow_State_Motor_Identify(mc_t *ptr);
static void Slow_State_Run(mc_t *ptr);
static void Slow_State_Fault(mc_t *ptr);

pfcn_void MC_State_Machine_SLOW[] = {Slow_State_Init,
								  	 Slow_State_Ready,
									 Slow_State_Calib,
									 Slow_State_Motor_Identify,
									 Slow_State_Run,
									 Slow_State_Fault};

static void Fast_State_Init(mc_t *ptr);
static void Fast_State_Ready(mc_t *ptr);
static void Fast_State_Calib(mc_t *ptr);
static void Fast_State_Motor_Identify(mc_t *ptr);
static void Fast_State_Run(mc_t *ptr);
static void Fast_State_Fault(mc_t *ptr);

pfcn_void MC_State_Machine_FAST[] = {Fast_State_Init,
								  	 Fast_State_Ready,
									 Fast_State_Calib,
									 Fast_State_Motor_Identify,
									 Fast_State_Run,
									 Fast_State_Fault};



#pragma GCC push_options
#pragma GCC optimize ("Os")
void Slow_State_Init(mc_t *ptr)
{

}
void Slow_State_Ready(mc_t *ptr)
{

}
void Slow_State_Calib(mc_t *ptr)
{

}
void Slow_State_Motor_Identify(mc_t *ptr)
{

}
#pragma GCC pop_options
void Slow_State_Run(mc_t *ptr)
{
	// Required Speed Ramp
	ptr->foc.w_el_Req_Cmd 	= ptr->foc.w_el_Req_Frm;
	ptr->foc.w_el_Req 		= ptr->foc.w_el_Req_Cmd;
	ptr->foc.w_el_Req_Ramp  = MLIB_Conv_F16l(GFLIB_Ramp_F32(MLIB_Conv_F32s(ptr->foc.w_el_Req), &ptr->foc.Ramp_speed));

	if(ptr->foc.FW_OnOff==1)
	{
		// Field-Weakening
		ptr->foc.i_DQ_Req.f16D = AMCLIB_CtrlFluxWkng_F16(ptr->foc.i_DQ_err.f16Q, ptr->foc.uDQReq.f16Q, ptr->foc.PI_q.f16UpperLim, &ptr->foc.FW);
	}
	else
	{
		ptr->foc.i_DQ_Req.f16D = ptr->foc.i_D_Req;
	}

	if(ptr->Control_mode == SpeedControl)
	{
		// Current Vector Limit
		ptr->foc.Vector_input.f16A = ptr->foc.i_DQ_Req.f16D;
		ptr->foc.Vector_input.f16B = ptr->foc.VectorMaxAmpl;
		GFLIB_VectorLimit1_F16(&ptr->foc.Vector_input, ptr->foc.VectorMaxAmpl, &ptr->foc.Vector_Result);
		ptr->foc.PI_w.f16UpperLim  =  ptr->foc.Vector_Result.f16B;
		ptr->foc.PI_w.f16LowerLim  = -ptr->foc.Vector_Result.f16B;

		// Speed Controller
		ptr->foc.w_el_err		= MLIB_SubSat_F16(ptr->foc.w_el_Req_Ramp, ptr->foc.w_el);
		ptr->foc.i_DQ_Req.f16Q	= GFLIB_CtrlPIpAW_F16(ptr->foc.w_el_err, &ptr->foc.PI_w_StopInteg, &ptr->foc.PI_w);
	}
}
#pragma GCC push_options
#pragma GCC optimize ("Os")
void Slow_State_Fault(mc_t *ptr)
{

}
#pragma GCC pop_options



#pragma GCC push_options
#pragma GCC optimize ("Os")
void Fast_State_Init(mc_t *ptr)
{
    /* motor ID for individual setting of each motor (do not change!) */
	M1.motor_ID = 1;
	M2.motor_ID = 2;

	/* Disable PWM outputs */
    MCDRV_eFlexPwmOutDis(&ptr->eflexPwm);

	// initial measurement of current sensors offset
    /* clear offset values */
    ptr->mcdrv_adc.calib_iDC.OffsetDC   = 0U;
    ptr->mcdrv_adc.CurrSec16.OffsetPhaB = 0U;
    ptr->mcdrv_adc.CurrSec16.OffsetPhaC = 0U;
    ptr->mcdrv_adc.CurrSec23.OffsetPhaA = 0U;
    ptr->mcdrv_adc.CurrSec23.OffsetPhaC = 0U;
    ptr->mcdrv_adc.CurrSec45.OffsetPhaA = 0U;
    ptr->mcdrv_adc.CurrSec45.OffsetPhaB = 0U;
    ptr->mcdrv_adc.OffsetFiltWindow = 0;
	/* Clear offset filters */
    MCDRV_CurrCalibInit(&ptr->mcdrv_adc);
	/* set offset values */
    ptr->mcdrv_adc.SectorSVM 	= 1U;
	MCDRV_CurrCalib(&ptr->mcdrv_adc);
	ptr->mcdrv_adc.SectorSVM 	= 3U;
	MCDRV_CurrCalib(&ptr->mcdrv_adc);
	ptr->mcdrv_adc.SectorSVM 	= 5U;
	MCDRV_CurrCalib(&ptr->mcdrv_adc);
	/* Write calibrated offset values */
	MCDRV_CurrCalibSet(&ptr->mcdrv_adc);
	ptr->foc.SectorSVM 			= 1U;
	ptr->mcdrv_adc.SectorSVM 	= ptr->foc.SectorSVM;
	// number of samples for MA filter = 2^ui16OffsetFiltWindow
    // ui16OffsetFiltWindow <0;15>
	ptr->mcdrv_adc.OffsetFiltWindow = 2;
    MCDRV_CurrCalibInit(&ptr->mcdrv_adc);
    // ui16CalibCnt should be bigger then number of samples for MA filter
    ptr->mcdrv_adc.CalibCnt = 512;

    // DC-bus current filter
    // number of samples for MA filter = 2^u16Sh
    // u16Sh <0;15>
    ptr->mcdrv_adc.iDcBus_MA.u16Sh = 7;
    GDFLIB_FilterMAInit_F16((frac16_t)0, &ptr->mcdrv_adc.iDcBus_MA);

	// DC-bus voltage filter
	// number of samples for MA filter = 2^u16Sh
    // u16Sh <0;15>
    ptr->mcdrv_adc.uDCbus_MA.u16Sh = 3;
    GDFLIB_FilterMAInit_F16((frac16_t)0, &ptr->mcdrv_adc.uDCbus_MA);

	// control states
    ptr->switchAppOnOff = false;

    if(ptr->motor_ID==1)
    {
    	Init_M1_Motor_Params(&M1);
    }
    if(ptr->motor_ID==2)
    {
    	Init_M2_Motor_Params(&M2);
    }

	BOARD_INITPINS_RED_LED_GPIO->PSOR   = BOARD_INITPINS_RED_LED_PIN_MASK;// RED LED
	BOARD_INITPINS_GREEN_LED_GPIO->PCOR = BOARD_INITPINS_GREEN_LED_PIN_MASK;// GREEN LED
	BOARD_INITPINS_BLUE_LED_GPIO->PSOR  = BOARD_INITPINS_BLUE_LED_PIN_MASK;// BLUE LED

	// Initialization successfully done
	ptr->AppState = ready;
}// end of State Init
#pragma GCC pop_options



#pragma GCC push_options
#pragma GCC optimize ("Os")
void Fast_State_Ready(mc_t *ptr)
{
	if(ptr->switchAppOnOff == true)
	{
		ptr->AppState = calib;
	}

    /* Disable PWM outputs */
	MCDRV_eFlexPwmOutDis(&ptr->eflexPwm);

}// end of State Ready
#pragma GCC pop_options



void Fast_State_Calib(mc_t *ptr)
{
	ptr->mcdrv_adc.CalibStatus = false;

#if HALL_CALIB
    ptr->Hall.hall_calib.sector_array[0] = 0;
    ptr->Hall.hall_calib.sector_array[1] = 0;
    ptr->Hall.hall_calib.sector_array[2] = 0;
    ptr->Hall.hall_calib.sector_array[3] = 0;
    ptr->Hall.hall_calib.sector_array[4] = 0;
    ptr->Hall.hall_calib.sector_array[5] = 0;
#endif
#if PARAMETERS_DETECTION
    ptr->param_detect.Rs  = 0;
    ptr->param_detect.Ld  = 0;
    ptr->param_detect.Lq  = 0;
    ptr->param_detect.Vdt = 0;
#endif

	BOARD_INITPINS_RED_LED_GPIO->PSOR   = BOARD_INITPINS_RED_LED_PIN_MASK;// RED LED
	BOARD_INITPINS_GREEN_LED_GPIO->PSOR = BOARD_INITPINS_GREEN_LED_PIN_MASK;// GREEN LED
	BOARD_INITPINS_BLUE_LED_GPIO->PCOR  = BOARD_INITPINS_BLUE_LED_PIN_MASK;// BLUE LED

	/* Clear fault flags */
	ptr->eflexPwm.pPwmBaseAddress->FSTS = (ptr->eflexPwm.pPwmBaseAddress->FSTS & ~PWM_FSTS_FFLAG_MASK) | PWM_FSTS_FFLAG(0xF);

	/* Set 50% duty-cycle */
	ptr->foc.PWM_ref.f16A 	 = FRAC16(0.5F);
	ptr->foc.PWM_ref.f16B	 = FRAC16(0.5F);
	ptr->foc.PWM_ref.f16C	 = FRAC16(0.5F);
	ptr->eflexPwm.uABC.f16A  = ptr->foc.PWM_ref.f16A;
	ptr->eflexPwm.uABC.f16B  = ptr->foc.PWM_ref.f16B;
	ptr->eflexPwm.uABC.f16C  = ptr->foc.PWM_ref.f16C;
	MCDRV_eFlexPwm_FOC_Set(&ptr->eflexPwm);
    /* Enable PWM outputs */
	MCDRV_eFlexPwmOutEn(&ptr->eflexPwm);

    if(--ptr->mcdrv_adc.CalibCnt == 0U)
    {
		/* Write calibrated offset values */
    	MCDRV_CurrCalibSet(&ptr->mcdrv_adc);
    	ptr->foc.SectorSVM 			= 1U;
    	ptr->mcdrv_adc.SectorSVM 	= ptr->foc.SectorSVM;
    	ptr->mcdrv_adc.CalibStatus 	= true;
    }
    else
    {
    	ptr->mcdrv_adc.SectorSVM 	= ptr->foc.SectorSVM;
        /* Call offset measurement */
    	MCDRV_CurrCalib(&ptr->mcdrv_adc);

        /* Change SVM sector in range <1;6> to measure all ADC channel mapping combinations */
        if(++ptr->foc.SectorSVM > 6)
        {
        	ptr->foc.SectorSVM = 1;
        }
    }

    if(ptr->mcdrv_adc.CalibStatus)
    {
    	if(ptr->motor_ID==1)
    	{
			CTIMER1->TCR |= CTIMER_TCR_CRST_MASK;
			CTIMER1->TCR &= ~CTIMER_TCR_CRST_MASK;
    	}
    	if(ptr->motor_ID==2)
    	{
			CTIMER2->TCR |= CTIMER_TCR_CRST_MASK;
			CTIMER2->TCR &= ~CTIMER_TCR_CRST_MASK;
    	}
		/* Calibration successfully done */
    	if((ptr->Hall.hall_calib.Hall_Calibration_OnOff==1)||(ptr->param_detect.Parameters_detection_OnOff==1))
    	{
#if PARAMETERS_DETECTION
			ptr->param_detect.eEstimRLInitRetVal = MCAA_EstimRLInit_FLT(&ptr->param_detect.g_sEstimRLInitCfg, &ptr->param_detect.g_sEstimRLStruct, &ptr->param_detect.g_sEstimRLAdvTune);
#endif
			ptr->AppState = motor_identify;
    	}
    	else
    	{
        	ptr->AppState = run;
    	}
    }
}// end of State Calib



#pragma GCC push_options
#pragma GCC optimize ("Os")
void Fast_State_Motor_Identify(mc_t *ptr)
{
	if((ptr->switchAppOnOff == false)||\
	   ((ptr->Hall.hall_calib.Hall_Calibration_OnOff==0)&&(ptr->param_detect.Parameters_detection_OnOff==0)))
	{
		ptr->AppState = init;
	}

	GMCLIB_Clark_F16(&ptr->foc.i_phase, &ptr->foc.i_AlBe);

#if HALL_CALIB
	// Hall-Sensor to Motor-Phase Identification
    if((ptr->Hall.hall_calib.Hall_Calibration_OnOff==1)&&(ptr->param_detect.Parameters_detection_OnOff==0))
    {
    	Hall_Calibration(&ptr->Hall);
    	ptr->foc.uAlBeReq.f16Alpha = ptr->Hall.hall_calib.uAlBeReq.f16Alpha;
    	ptr->foc.uAlBeReq.f16Beta  = ptr->Hall.hall_calib.uAlBeReq.f16Beta;

    	if(ptr->Hall.hall_calib.Hall_Calibration_Done == 1)
    	{
    		ptr->AppState = init;
    	}
    }
#endif
#if PARAMETERS_DETECTION
    // Motor Parameters Identification
    if((ptr->param_detect.Parameters_detection_OnOff==1)&&(ptr->Hall.hall_calib.Hall_Calibration_OnOff==0))
    {
    	// RL circuit
        if(ptr->param_detect.eEstimRLRetVal==ESTIMRL_RET_IN_PROGRESS)
        {
        	if(ptr->motor_ID==1)
        	{
        		ptr->param_detect.uDCbus 			= MLIB_ConvSc_FLTsf(ptr->foc.uDCbus, M1_U_DCB_MAX);
        		ptr->param_detect.i_AlBe.fltAlpha   = MLIB_ConvSc_FLTsf(ptr->foc.i_AlBe.f16Alpha, M1_I_MAX);
        		ptr->param_detect.i_AlBe.fltBeta   	= MLIB_ConvSc_FLTsf(ptr->foc.i_AlBe.f16Beta, M1_I_MAX);
        		ptr->param_detect.uAlBeReq.fltAlpha = MLIB_ConvSc_FLTsf(ptr->foc.uAlBeReq.f16Alpha, M1_U_MAX);
        		ptr->param_detect.uAlBeReq.fltBeta 	= MLIB_ConvSc_FLTsf(ptr->foc.uAlBeReq.f16Beta, M1_U_MAX);
        	}
        	if(ptr->motor_ID==2)
        	{
        		ptr->param_detect.uDCbus 			= MLIB_ConvSc_FLTsf(ptr->foc.uDCbus, M2_U_DCB_MAX);
        		ptr->param_detect.i_AlBe.fltAlpha   = MLIB_ConvSc_FLTsf(ptr->foc.i_AlBe.f16Alpha, M2_I_MAX);
        		ptr->param_detect.i_AlBe.fltBeta   	= MLIB_ConvSc_FLTsf(ptr->foc.i_AlBe.f16Beta, M2_I_MAX);
        		ptr->param_detect.uAlBeReq.fltAlpha = MLIB_ConvSc_FLTsf(ptr->foc.uAlBeReq.f16Alpha, M2_U_MAX);
        		ptr->param_detect.uAlBeReq.fltBeta 	= MLIB_ConvSc_FLTsf(ptr->foc.uAlBeReq.f16Beta, M2_U_MAX);
        	}

        	ptr->param_detect.eEstimRLRetVal = MCAA_EstimRL_FLT(ptr->param_detect.uDCbus, &ptr->param_detect.i_AlBe, &ptr->param_detect.g_sEstimRLStruct, &ptr->param_detect.g_sEstimRLCtrlRun, &ptr->param_detect.g_sEstimRLAdvTune, &ptr->param_detect.uAlBeReq);

        	if(ptr->motor_ID==1)
        	{
        		ptr->foc.uAlBeReq.f16Alpha = MLIB_ConvSc_F16ff(ptr->param_detect.uAlBeReq.fltAlpha, M1_U_MAX);
        		ptr->foc.uAlBeReq.f16Beta  = MLIB_ConvSc_F16ff(ptr->param_detect.uAlBeReq.fltBeta, M1_U_MAX);
        	}
        	if(ptr->motor_ID==2)
        	{
        		ptr->foc.uAlBeReq.f16Alpha = MLIB_ConvSc_F16ff(ptr->param_detect.uAlBeReq.fltAlpha, M2_U_MAX);
        		ptr->foc.uAlBeReq.f16Beta  = MLIB_ConvSc_F16ff(ptr->param_detect.uAlBeReq.fltBeta, M2_U_MAX);
        	}
        }
        if((ptr->param_detect.eEstimRLRetVal==ESTIMRL_RET_ERROR)||(ptr->param_detect.eEstimRLRetVal==ESTIMRL_RET_DONE))
    	{
        	ptr->param_detect.Rs  = ptr->param_detect.g_sEstimRLStruct.fltR;
        	ptr->param_detect.Ld  = ptr->param_detect.g_sEstimRLStruct.fltLd;
        	ptr->param_detect.Lq  = ptr->param_detect.g_sEstimRLStruct.fltLq;
        	ptr->param_detect.Vdt = ptr->param_detect.g_sEstimRLStruct.fltUdt;

        	ptr->param_detect.Parameters_detection_OnOff = false;

        	ptr->foc.uAlBeReq.f16Alpha = 0;
        	ptr->foc.uAlBeReq.f16Beta  = 0;

        	ptr->AppState = init;
    	}
		ptr->foc.thTransform.f16Sin = GFLIB_Sin_F16(0);
		ptr->foc.thTransform.f16Cos = GFLIB_Cos_F16(0);
    }
#endif

    // DCBus Ripple Elimination
	GMCLIB_ElimDcBusRipFOC_F16(ptr->foc.uDCbus, &ptr->foc.uAlBeReq, &ptr->foc.uAlBeReq_DCbus);

	// Space Vector Modulation
	ptr->foc.SectorSVM = GMCLIB_SvmStd_F16(&ptr->foc.uAlBeReq_DCbus, &ptr->foc.PWM_ref);

	ptr->eflexPwm.uABC.f16A  = ptr->foc.PWM_ref.f16A;
	ptr->eflexPwm.uABC.f16B  = ptr->foc.PWM_ref.f16B;
	ptr->eflexPwm.uABC.f16C  = ptr->foc.PWM_ref.f16C;
	MCDRV_eFlexPwm_FOC_Set(&ptr->eflexPwm);

}// end of Fast State Motor Identify
#pragma GCC pop_options



void Fast_State_Run(mc_t *ptr)
{
	if(ptr->switchAppOnOff == false)
	{
		ptr->AppState = init;
	}

	// Stall Detection
	if(ptr->foc.w_el_Req != 0)
	{
		Hall_Stall_Detection(&ptr->Hall);
	}

	if((M1_auto_ctrl.control_OnOff==1)&&(ptr->motor_ID==1))
	{
		// M1 automatic setup of Hall-FOC inputs and modes
		M1_AUTOMATIC_CONTROL[M1_auto_ctrl.State](&M1);

		M1.foc.thTransform.f16Sin = GFLIB_Sin_F16(M1.foc.Theta_el);
		M1.foc.thTransform.f16Cos = GFLIB_Cos_F16(M1.foc.Theta_el);
	}
	else if((M2_auto_ctrl.control_OnOff==1)&&(ptr->motor_ID==2))
	{
		// M1 automatic setup of Hall-FOC inputs and modes
		M2_AUTOMATIC_CONTROL[M2_auto_ctrl.State](&M2);

		M2.foc.thTransform.f16Sin = GFLIB_Sin_F16(M2.foc.Theta_el);
		M2.foc.thTransform.f16Cos = GFLIB_Cos_F16(M2.foc.Theta_el);
	}
	else// M1 & M2 manual setup of Hall-FOC inputs
	{
		if((ptr->Control_mode == VoltageControl)&&(ptr->foc.uDQReq.f16Q==0))
		{
			ptr->foc.Theta_el = 0;
		}
		else
		{
			if(ptr->Hall.Position_AVG_OnOff == false)
			{
				ptr->foc.Theta_el = ptr->Hall.Theta_el_PLL;
			}
			else
			{
				if(ptr->Hall.Direction<0)
				{
					ptr->foc.Theta_el = ptr->Hall.StartUp_Position_N_avg;
				}
				else
				{
					ptr->foc.Theta_el = ptr->Hall.StartUp_Position_P_avg;
				}
			}
		}
		ptr->foc.w_el = ptr->Hall.w_el_Filt;
		ptr->foc.thTransform.f16Sin = GFLIB_Sin_F16(ptr->foc.Theta_el);
		ptr->foc.thTransform.f16Cos = GFLIB_Cos_F16(ptr->foc.Theta_el);
	}

	// Direct Clarke Transformation
	GMCLIB_Clark_F16(&ptr->foc.i_phase, &ptr->foc.i_AlBe);

    // Direct Park Transformation
	GMCLIB_Park_F16(&ptr->foc.i_AlBe, &ptr->foc.thTransform, &ptr->foc.i_DQ);

	if((ptr->Control_mode == CurrentControl) || (ptr->Control_mode == SpeedControl))
	{
		// D-axis current PI controller
		ptr->foc.PI_d.f16UpperLim 	= MLIB_MulSat_F16(ptr->foc.DutyCycleLimit, ptr->foc.uDCbus);
		ptr->foc.PI_d.f16LowerLim 	= MLIB_NegSat_F16(ptr->foc.PI_d.f16UpperLim);
		ptr->foc.i_DQ_err.f16D 		= MLIB_SubSat_F16(ptr->foc.i_DQ_Req.f16D, ptr->foc.i_DQ.f16D);
		ptr->foc.uDQReq.f16D 		= GFLIB_CtrlPIpAW_F16(ptr->foc.i_DQ_err.f16D, &ptr->foc.PI_d_StopInteg, &ptr->foc.PI_d);

		// Limits for Speed Control without Speed Loop
		if((ptr->foc.Torque_Limiter_OnOff==true)&&(ptr->Control_mode == CurrentControl))
		{
			ptr->foc.w_el_err = MLIB_SubSat_F16(ptr->foc.w_el_Req_Ramp, ptr->foc.w_el);
			if(ptr->foc.w_el_Req_Ramp<0)
			{
				ptr->foc.PI_q.f16LowerLim = GFLIB_CtrlPIpAW_F16(ptr->foc.w_el_err, &ptr->foc.PI_Te_lim_StopInteg, &ptr->foc.PI_Te_lim);
			}
			else
			{
				ptr->foc.PI_q.f16UpperLim = GFLIB_CtrlPIpAW_F16(ptr->foc.w_el_err, &ptr->foc.PI_Te_lim_StopInteg, &ptr->foc.PI_Te_lim);
			}
		}
		else// Limits for Speed Control with Speed Loop
		{
			ptr->foc.PI_q.f16UpperLim = GFLIB_Sqrt_F16(MLIB_SubSat_F16(MLIB_MulSat_F16(ptr->foc.PI_d.f16UpperLim, ptr->foc.PI_d.f16UpperLim),MLIB_MulSat_F16(ptr->foc.uDQReq.f16D, ptr->foc.uDQReq.f16D)));
			ptr->foc.PI_q.f16LowerLim = MLIB_NegSat_F16(ptr->foc.PI_q.f16UpperLim);
		}
		// Q-axis current controller
		ptr->foc.i_DQ_err.f16Q 	= MLIB_SubSat_F16(ptr->foc.i_DQ_Req.f16Q, ptr->foc.i_DQ.f16Q);
		ptr->foc.uDQReq.f16Q 	= GFLIB_CtrlPIpAW_F16(ptr->foc.i_DQ_err.f16Q, &ptr->foc.PI_q_StopInteg, &ptr->foc.PI_q);
	}

    // Inverse Park Transformation
    GMCLIB_ParkInv_F16(&ptr->foc.uDQReq, &ptr->foc.thTransform, &ptr->foc.uAlBeReq);

    // DC-Bus Ripple Elimination
	GMCLIB_ElimDcBusRipFOC_F16(ptr->foc.uDCbus, &ptr->foc.uAlBeReq, &ptr->foc.uAlBeReq_DCbus);

	// Space Vector Modulation
	ptr->foc.SectorSVM = GMCLIB_SvmStd_F16(&ptr->foc.uAlBeReq_DCbus, &ptr->foc.PWM_ref);

	ptr->eflexPwm.uABC.f16A  = ptr->foc.PWM_ref.f16A;
	ptr->eflexPwm.uABC.f16B  = ptr->foc.PWM_ref.f16B;
	ptr->eflexPwm.uABC.f16C  = ptr->foc.PWM_ref.f16C;
	MCDRV_eFlexPwm_FOC_Set(&ptr->eflexPwm);

}// end of State Run



#pragma GCC push_options
#pragma GCC optimize ("Os")
void Fast_State_Fault(mc_t *ptr)
{
    /* Disable PWM outputs */
	MCDRV_eFlexPwmOutDis(&ptr->eflexPwm);

	BOARD_INITPINS_RED_LED_GPIO->PCOR   = BOARD_INITPINS_RED_LED_PIN_MASK;// RED LED
	BOARD_INITPINS_GREEN_LED_GPIO->PSOR = BOARD_INITPINS_GREEN_LED_PIN_MASK;// GREEN LED
	BOARD_INITPINS_BLUE_LED_GPIO->PSOR  = BOARD_INITPINS_BLUE_LED_PIN_MASK;// BLUE LED

	ptr->switchAppOnOff = false;

	if(ptr->motor_ID==1)
	{
		M1_auto_ctrl.State = M1_Stop;
	}
	if(ptr->motor_ID==2)
	{
		M2_auto_ctrl.State = M2_Stop;
	}

    if(ptr->faults.switchFaultClear)
    {
    	ptr->temp_faults.B.Over_iDCbus_SW		= 0;
    	ptr->perm_faults.B.Over_iDCbus_SW		= 0;

    	ptr->Hall.Stall.Stall_Event 			= 0;
    	ptr->Hall.Stall.Stall_Event_off 		= 0;
    	ptr->Hall.Stall.time_cnt				= 0;

    	ptr->temp_faults.B.Over_iDCbus			= 0;
    	ptr->temp_faults.B.Over_uDCbus			= 0;
    	ptr->temp_faults.B.Under_uDCbus			= 0;
    	ptr->temp_faults.B.Over_iPhA			= 0;
    	ptr->temp_faults.B.Over_iPhB			= 0;
    	ptr->temp_faults.B.Over_iPhC			= 0;
    	ptr->temp_faults.B.Stall_Off			= 0;

    	ptr->perm_faults.B.Over_iDCbus			= 0;
    	ptr->perm_faults.B.Over_uDCbus			= 0;
    	ptr->perm_faults.B.Under_uDCbus			= 0;
    	ptr->perm_faults.B.Over_iPhA			= 0;
    	ptr->perm_faults.B.Over_iPhB			= 0;
    	ptr->perm_faults.B.Over_iPhC			= 0;
    	ptr->perm_faults.B.Stall_Off			= 0;

    	/* Clear CMP fault flag */
    	ptr->eflexPwm.pPwmBaseAddress->FSTS = (ptr->eflexPwm.pPwmBaseAddress->FSTS & ~PWM_FSTS_FFLAG_MASK) | PWM_FSTS_FFLAG(0xF);

    	ptr->faults.switchFaultClear  	= false;
    	ptr->AppState            		= init;
    }

}// end of State Fault
#pragma GCC pop_options



bool_t FaultDetection(mc_t *ptr)
{
	ptr->faults.faultDetectiontEvent = false;

	if(ptr->faults.sw_OC_faults_OnOff==true)
	{
		ptr->temp_faults.B.Over_iPhA 	= (MLIB_Abs_F16(ptr->foc.i_phase.f16A) > ptr->faults.i_Ph_over) ? true : false;
		ptr->temp_faults.B.Over_iPhB 	= (MLIB_Abs_F16(ptr->foc.i_phase.f16B) > ptr->faults.i_Ph_over) ? true : false;
		ptr->temp_faults.B.Over_iPhC 	= (MLIB_Abs_F16(ptr->foc.i_phase.f16C) > ptr->faults.i_Ph_over) ? true : false;
	}
    ptr->temp_faults.B.Over_uDCbus 		= (ptr->foc.uDCbus > ptr->faults.u_dc_over) ? true : false;
    ptr->temp_faults.B.Under_uDCbus 	= (ptr->foc.uDCbus < ptr->faults.u_dc_under) ? true : false;
	ptr->temp_faults.B.Over_iDCbus_SW 	= (ptr->foc.iDCbus > ptr->faults.i_dc_over_sw) ? true : false;
    ptr->temp_faults.B.Over_iDCbus 		= ((ptr->eflexPwm.pPwmBaseAddress->FSTS & PWM_FSTS_FFLAG_MASK) > 0) ? true : false;

    if (ptr->temp_faults.R != 0x0)
    {
    	ptr->faults.fault_cnt++;// to avoid over current faults from one spike
    	if(ptr->faults.fault_cnt>=7)// over current has to remain at least for 7 ADC cycles to detect fault
    	{
    		ptr->faults.fault_cnt 				= 0;
    		ptr->faults.faultDetectiontEvent 	= true;
    		ptr->perm_faults.B.Over_iPhA 		= ptr->temp_faults.B.Over_iPhA;
    		ptr->perm_faults.B.Over_iPhB 		= ptr->temp_faults.B.Over_iPhB;
    		ptr->perm_faults.B.Over_iPhC 		= ptr->temp_faults.B.Over_iPhC;
    		ptr->perm_faults.B.Over_uDCbus 		= ptr->temp_faults.B.Over_uDCbus;
    		ptr->perm_faults.B.Under_uDCbus 	= ptr->temp_faults.B.Under_uDCbus;
    		ptr->perm_faults.B.Over_iDCbus 		= ptr->temp_faults.B.Over_iDCbus;
    		ptr->perm_faults.B.Over_iDCbus_SW 	= ptr->temp_faults.B.Over_iDCbus_SW;
    	}
    }
    else
    {
    	ptr->faults.fault_cnt = 0;
    }

    // stall
    if(ptr->Hall.Stall.Stall_Event_off==1)
    {
    	ptr->temp_faults.B.Stall_Off 		= true;
    	ptr->perm_faults.B.Stall_Off 		= ptr->temp_faults.B.Stall_Off;
    	ptr->faults.faultDetectiontEvent	= true;
    }

    return ptr->faults.faultDetectiontEvent;

}// end of FaultDetection



#if PARAMETERS_TUNING
void Parameters_Tuning(mc_t *ptr)
{
	static frac32_t M1_Ld_old;
	static frac32_t M1_Lq_old;
	static frac32_t M1_J_old;
	static frac32_t M1_Kt_old;

	if(ptr->motor_ID==1)
	{
	    if(ptr->param_set.set_w_PI==1)
	    {
	    	frac16_t M1_J_pp_Kt = MLIB_Div1QSat_F16ll(MLIB_ShLSat_F32(ptr->motor_param.J,M1_PI_J_SHIFT),\
	    					   	  	  	  	  	  	 (frac32_t)(ptr->motor_param.pp*ptr->motor_param.Kt));

	    	if(M1_J_pp_Kt>FRAC16(0.95))
			{
				ptr->motor_param.J	= M1_J_old;
				ptr->motor_param.Kt	= M1_Kt_old;
			}
	    	else
	    	{
	    		M1_J_old  = ptr->motor_param.J;
	    		M1_Kt_old = ptr->motor_param.Kt;
	    	}

	    	ptr->foc.PI_w.a32PGain = MLIB_MulRndSat_A32(ACC32(4*FLOAT_PI*(M1_W_EL_MAX/M1_I_MAX)),\
									 MLIB_MulRndSat_A32(ptr->param_set.f_w_PI,MLIB_MulRndSat_A32(MLIB_Add_A32ss(0,M1_J_pp_Kt),ACC32(1/(M1_PP_MAX*M1_KT_MAX)))))>>M1_PI_J_SHIFT;
			ptr->foc.PI_w.a32IGain = MLIB_MulRndSat_A32(ACC32(4*FLOAT_PI*FLOAT_PI*SLOW_LOOP_TS*(M1_W_EL_MAX/M1_I_MAX)),\
									 MLIB_MulRndSat_A32(MLIB_MulRndSat_A32(ptr->param_set.f_w_PI,ptr->param_set.f_w_PI),\
									 MLIB_MulRndSat_A32(MLIB_Add_A32ss(0,M1_J_pp_Kt),ACC32(1/(M1_PP_MAX*M1_KT_MAX)))))>>M1_PI_J_SHIFT;

			ptr->foc.FW.sIqErrIIR1Param.sFltCoeff.f32B0 = MLIB_Div_F32((MLIB_Mul_F32(FRAC32(2*FLOAT_PI*SLOW_LOOP_TS), (frac32_t)ptr->param_set.f_fw_LPF)),\
											 	 	 	  MLIB_Add_F32(FRAC32(2.0/65536.0),MLIB_Mul_F32(FRAC32(2*FLOAT_PI*SLOW_LOOP_TS),(frac32_t)ptr->param_set.f_fw_LPF)))>>1;
			ptr->foc.FW.sIqErrIIR1Param.sFltCoeff.f32B1 = ptr->foc.FW.sIqErrIIR1Param.sFltCoeff.f32B0;
			ptr->foc.FW.sIqErrIIR1Param.sFltCoeff.f32A1 = -MLIB_Div_F32( MLIB_Sub_F32(MLIB_Mul_F32(FRAC32(2*FLOAT_PI*SLOW_LOOP_TS),\
											 	 	 	  (frac32_t)ptr->param_set.f_fw_LPF), FRAC32(2.0/65536.0)),\
											 	 	 	  MLIB_Add_F32(MLIB_Mul_F32(FRAC32(2*FLOAT_PI*SLOW_LOOP_TS),\
											 	 	 	  (frac32_t)ptr->param_set.f_fw_LPF), FRAC32(2.0/65536.0)))>>1;
	    }
	    else
	    {
	    	M1_J_old  = FRAC32(M1_MOTOR_J);
	    	M1_Kt_old = FRAC32(M1_KT_SCALED);
	    }
	    if(ptr->param_set.set_i_PI==1)
	    {
	    	if(MLIB_ShLSat_F32(ptr->motor_param.Ld,M1_PI_L_SHIFT)>FRAC32(0.99))
			{
	    		ptr->motor_param.Ld = M1_Ld_old;
			}
	    	else
	    	{
	    		M1_Ld_old = ptr->motor_param.Ld;
	    	}
	    	if(MLIB_ShLSat_F32(ptr->motor_param.Lq,M1_PI_L_SHIFT)>FRAC32(0.99))
			{
	    		ptr->motor_param.Lq = M1_Lq_old;
			}
	    	else
	    	{
	    		M1_Lq_old = ptr->motor_param.Lq;
	    	}
	    	ptr->foc.PI_d.a32PGain = MLIB_MulRndSat_A32(ACC32(2*FLOAT_PI*(M1_I_MAX/M1_U_MAX)),\
	    							 MLIB_MulRndSat_A32(ptr->param_set.f_i_PI,MLIB_Add_A32ss(0,MLIB_Conv_F16l(MLIB_ShLSat_F32(ptr->motor_param.Ld,M1_PI_L_SHIFT)))))>>M1_PI_L_SHIFT;
	    	ptr->foc.PI_d.a32IGain = MLIB_MulRndSat_A32(ACC32(2*FLOAT_PI*FAST_LOOP_TS*(M1_I_MAX/M1_U_MAX)),\
	    							 MLIB_MulRndSat_A32(ptr->param_set.f_i_PI,MLIB_MulRndSat_A32(MLIB_Add_A32ss(0,MLIB_Conv_F16l(ptr->motor_param.Rs)),ACC32(M1_RS_MAX))));

	    	ptr->foc.PI_q.a32PGain = MLIB_MulRndSat_A32(ACC32(2*FLOAT_PI*(M1_I_MAX/M1_U_MAX)),\
	    							 MLIB_MulRndSat_A32(ptr->param_set.f_i_PI,MLIB_Add_A32ss(0,MLIB_Conv_F16l(MLIB_ShLSat_F32(ptr->motor_param.Lq,M1_PI_L_SHIFT)))))>>M1_PI_L_SHIFT;
	    	ptr->foc.PI_q.a32IGain = ptr->foc.PI_d.a32IGain;
	    }
	    else
	    {
	    	M1_Ld_old = FRAC32(M1_MOTOR_Ld);
	    	M1_Lq_old = FRAC32(M1_MOTOR_Lq);
	    }
		if(ptr->param_set.set_Halls==1)
		{
#if HALL_PLL
			ptr->Hall.PI_PLL.a32PGain = MLIB_MulRndSat_A32(MLIB_MulRndSat_A32(ACC32(12.56637061),ptr->param_set.f_Hall_PLL),ACC32(FLOAT_PI/M1_W_EL_MAX));
			ptr->Hall.PI_PLL.a32IGain = MLIB_MulRndSat_A32(MLIB_MulRndSat_A32(ACC32(39.4784176*FAST_LOOP_TS*256),ptr->param_set.f_Hall_PLL)>>4,\
								   	    MLIB_MulRndSat_A32(ptr->param_set.f_Hall_PLL,ACC32(FLOAT_PI/M1_W_EL_MAX)))>>4;
#endif
			ptr->Hall.LPF_w_el.sFltCoeff.f32B0 = MLIB_Div_F32((MLIB_Mul_F32(FRAC32(2*FLOAT_PI*FAST_LOOP_TS), (frac32_t)ptr->param_set.f_Hall_w_LPF)),\
											 	 MLIB_Add_F32(FRAC32(2.0/65536.0),MLIB_Mul_F32(FRAC32(2*FLOAT_PI*FAST_LOOP_TS),(frac32_t)ptr->param_set.f_Hall_w_LPF)))>>1;
			ptr->Hall.LPF_w_el.sFltCoeff.f32B1 = ptr->Hall.LPF_w_el.sFltCoeff.f32B0;
			ptr->Hall.LPF_w_el.sFltCoeff.f32A1 = -MLIB_Div_F32( MLIB_Sub_F32(MLIB_Mul_F32(FRAC32(2*FLOAT_PI*FAST_LOOP_TS),\
											 	 (frac32_t)ptr->param_set.f_Hall_w_LPF), FRAC32(2.0/65536.0)),\
											 	 MLIB_Add_F32(MLIB_Mul_F32(FRAC32(2*FLOAT_PI*FAST_LOOP_TS),\
											 	 (frac32_t)ptr->param_set.f_Hall_w_LPF), FRAC32(2.0/65536.0)))>>1;

			ptr->Hall.LPF_StartUp_Position_P.sFltCoeff.f32B0 = MLIB_Div_F32((MLIB_Mul_F32(FRAC32(2*FLOAT_PI*FAST_LOOP_TS), (frac32_t)ptr->param_set.f_Hall_Th_LPF)),\
														   	   MLIB_Add_F32(FRAC32(2.0/65536.0),MLIB_Mul_F32(FRAC32(2*FLOAT_PI*FAST_LOOP_TS),(frac32_t)ptr->param_set.f_Hall_Th_LPF)))>>1;
			ptr->Hall.LPF_StartUp_Position_P.sFltCoeff.f32B1 = ptr->Hall.LPF_StartUp_Position_P.sFltCoeff.f32B0;
			ptr->Hall.LPF_StartUp_Position_P.sFltCoeff.f32A1 = -MLIB_Div_F32( MLIB_Sub_F32(MLIB_Mul_F32(FRAC32(2*FLOAT_PI*FAST_LOOP_TS),\
														   	   (frac32_t)ptr->param_set.f_Hall_Th_LPF), FRAC32(2.0/65536.0)),\
														   	   MLIB_Add_F32(MLIB_Mul_F32(FRAC32(2*FLOAT_PI*FAST_LOOP_TS),\
														   	   (frac32_t)ptr->param_set.f_Hall_Th_LPF), FRAC32(2.0/65536.0)))>>1;

			ptr->Hall.LPF_StartUp_Position_N.sFltCoeff.f32B0 = ptr->Hall.LPF_StartUp_Position_P.sFltCoeff.f32B0;
			ptr->Hall.LPF_StartUp_Position_N.sFltCoeff.f32B1 = ptr->Hall.LPF_StartUp_Position_P.sFltCoeff.f32B1;
			ptr->Hall.LPF_StartUp_Position_N.sFltCoeff.f32A1 = ptr->Hall.LPF_StartUp_Position_P.sFltCoeff.f32A1;
		}
	}

	static frac32_t M2_Ld_old;
	static frac32_t M2_Lq_old;
	static frac32_t M2_J_old;
	static frac32_t M2_Kt_old;

	if(ptr->motor_ID==2)
	{
	    if(ptr->param_set.set_w_PI==1)
	    {
	    	frac16_t M2_J_pp_Kt = MLIB_Div1QSat_F16ll(MLIB_ShLSat_F32(ptr->motor_param.J,M2_PI_J_SHIFT),\
	    					   	  	  	  	  	  	 (frac32_t)(ptr->motor_param.pp*ptr->motor_param.Kt));

	    	if(M2_J_pp_Kt>FRAC16(0.95))
			{
				ptr->motor_param.J	= M2_J_old;
				ptr->motor_param.Kt	= M2_Kt_old;
			}
	    	else
	    	{
	    		M2_J_old  = ptr->motor_param.J;
	    		M2_Kt_old = ptr->motor_param.Kt;
	    	}

	    	ptr->foc.PI_w.a32PGain = MLIB_MulRndSat_A32(ACC32(4*FLOAT_PI*(M2_W_EL_MAX/M2_I_MAX)),\
									 MLIB_MulRndSat_A32(ptr->param_set.f_w_PI,MLIB_MulRndSat_A32(MLIB_Add_A32ss(0,M2_J_pp_Kt),ACC32(1/(M2_PP_MAX*M2_KT_MAX)))))>>M2_PI_J_SHIFT;
			ptr->foc.PI_w.a32IGain = MLIB_MulRndSat_A32(ACC32(4*FLOAT_PI*FLOAT_PI*SLOW_LOOP_TS*(M2_W_EL_MAX/M2_I_MAX)),\
									 MLIB_MulRndSat_A32(MLIB_MulRndSat_A32(ptr->param_set.f_w_PI,ptr->param_set.f_w_PI),\
									 MLIB_MulRndSat_A32(MLIB_Add_A32ss(0,M2_J_pp_Kt),ACC32(1/(M2_PP_MAX*M1_KT_MAX)))))>>M2_PI_J_SHIFT;

	    	ptr->foc.FW.sIqErrIIR1Param.sFltCoeff.f32B0 = MLIB_Div_F32((MLIB_Mul_F32(FRAC32(2*FLOAT_PI*SLOW_LOOP_TS), (frac32_t)ptr->param_set.f_fw_LPF)),\
											 	 	 	  MLIB_Add_F32(FRAC32(2.0/65536.0),MLIB_Mul_F32(FRAC32(2*FLOAT_PI*SLOW_LOOP_TS),(frac32_t)ptr->param_set.f_fw_LPF)))>>1;
			ptr->foc.FW.sIqErrIIR1Param.sFltCoeff.f32B1 = ptr->foc.FW.sIqErrIIR1Param.sFltCoeff.f32B0;
			ptr->foc.FW.sIqErrIIR1Param.sFltCoeff.f32A1 = -MLIB_Div_F32( MLIB_Sub_F32(MLIB_Mul_F32(FRAC32(2*FLOAT_PI*SLOW_LOOP_TS),\
											 	 	 	  (frac32_t)ptr->param_set.f_fw_LPF), FRAC32(2.0/65536.0)),\
											 	 	 	  MLIB_Add_F32(MLIB_Mul_F32(FRAC32(2*FLOAT_PI*SLOW_LOOP_TS),\
											 	 	 	  (frac32_t)ptr->param_set.f_fw_LPF), FRAC32(2.0/65536.0)))>>1;
	    }
	    else
	    {
	    	M2_J_old  = FRAC32(M2_MOTOR_J);
	    	M2_Kt_old = FRAC32(M2_KT_SCALED);
	    }
	    if(ptr->param_set.set_i_PI==1)
	    {
	    	if(MLIB_ShLSat_F32(ptr->motor_param.Ld,M2_PI_L_SHIFT)>FRAC32(0.99))
			{
	    		ptr->motor_param.Ld = M2_Ld_old;
			}
	    	else
	    	{
	    		M2_Ld_old = ptr->motor_param.Ld;
	    	}
	    	if(MLIB_ShLSat_F32(ptr->motor_param.Lq,M2_PI_L_SHIFT)>FRAC32(0.99))
			{
	    		ptr->motor_param.Lq = M2_Lq_old;
			}
	    	else
	    	{
	    		M2_Lq_old = ptr->motor_param.Lq;
	    	}
	    	ptr->foc.PI_d.a32PGain = MLIB_MulRndSat_A32(ACC32(2*FLOAT_PI*(M2_I_MAX/M2_U_MAX)),\
	    							 MLIB_MulRndSat_A32(ptr->param_set.f_i_PI,MLIB_Add_A32ss(0,MLIB_Conv_F16l(MLIB_ShLSat_F32(ptr->motor_param.Ld,M2_PI_L_SHIFT)))))>>M2_PI_L_SHIFT;
	    	ptr->foc.PI_d.a32IGain = MLIB_MulRndSat_A32(ACC32(2*FLOAT_PI*FAST_LOOP_TS*(M2_I_MAX/M2_U_MAX)),\
	    							 MLIB_MulRndSat_A32(ptr->param_set.f_i_PI,MLIB_MulRndSat_A32(MLIB_Add_A32ss(0,MLIB_Conv_F16l(ptr->motor_param.Rs)),ACC32(M2_RS_MAX))));

	    	ptr->foc.PI_q.a32PGain = MLIB_MulRndSat_A32(ACC32(2*FLOAT_PI*(M2_I_MAX/M2_U_MAX)),\
	    							 MLIB_MulRndSat_A32(ptr->param_set.f_i_PI,MLIB_Add_A32ss(0,MLIB_Conv_F16l(MLIB_ShLSat_F32(ptr->motor_param.Lq,M2_PI_L_SHIFT)))))>>M2_PI_L_SHIFT;
	    	ptr->foc.PI_q.a32IGain = ptr->foc.PI_d.a32IGain;
	    }
	    else
	    {
	    	M2_Ld_old = FRAC32(M2_MOTOR_Ld);
	    	M2_Lq_old = FRAC32(M2_MOTOR_Lq);
	    }
		if(ptr->param_set.set_Halls==1)
		{
#if HALL_PLL
			ptr->Hall.PI_PLL.a32PGain = MLIB_MulRndSat_A32(MLIB_MulRndSat_A32(ACC32(12.56637061),ptr->param_set.f_Hall_PLL),ACC32(FLOAT_PI/M2_W_EL_MAX));
			ptr->Hall.PI_PLL.a32IGain = MLIB_MulRndSat_A32(MLIB_MulRndSat_A32(ACC32(39.4784176*FAST_LOOP_TS*256),ptr->param_set.f_Hall_PLL)>>4,\
								   	    MLIB_MulRndSat_A32(ptr->param_set.f_Hall_PLL,ACC32(FLOAT_PI/M2_W_EL_MAX)))>>4;
#endif
			ptr->Hall.LPF_w_el.sFltCoeff.f32B0 = MLIB_Div_F32((MLIB_Mul_F32(FRAC32(2*FLOAT_PI*FAST_LOOP_TS), (frac32_t)ptr->param_set.f_Hall_w_LPF)),\
											 	 MLIB_Add_F32(FRAC32(2.0/65536.0),MLIB_Mul_F32(FRAC32(2*FLOAT_PI*FAST_LOOP_TS),(frac32_t)ptr->param_set.f_Hall_w_LPF)))>>1;
			ptr->Hall.LPF_w_el.sFltCoeff.f32B1 = ptr->Hall.LPF_w_el.sFltCoeff.f32B0;
			ptr->Hall.LPF_w_el.sFltCoeff.f32A1 = -MLIB_Div_F32( MLIB_Sub_F32(MLIB_Mul_F32(FRAC32(2*FLOAT_PI*FAST_LOOP_TS),\
											 	 (frac32_t)ptr->param_set.f_Hall_w_LPF), FRAC32(2.0/65536.0)),\
											 	 MLIB_Add_F32(MLIB_Mul_F32(FRAC32(2*FLOAT_PI*FAST_LOOP_TS),\
											 	 (frac32_t)ptr->param_set.f_Hall_w_LPF), FRAC32(2.0/65536.0)))>>1;

			ptr->Hall.LPF_StartUp_Position_P.sFltCoeff.f32B0 = MLIB_Div_F32((MLIB_Mul_F32(FRAC32(2*FLOAT_PI*FAST_LOOP_TS), (frac32_t)ptr->param_set.f_Hall_Th_LPF)),\
														   	   MLIB_Add_F32(FRAC32(2.0/65536.0),MLIB_Mul_F32(FRAC32(2*FLOAT_PI*FAST_LOOP_TS),(frac32_t)ptr->param_set.f_Hall_Th_LPF)))>>1;
			ptr->Hall.LPF_StartUp_Position_P.sFltCoeff.f32B1 = ptr->Hall.LPF_StartUp_Position_P.sFltCoeff.f32B0;
			ptr->Hall.LPF_StartUp_Position_P.sFltCoeff.f32A1 = -MLIB_Div_F32( MLIB_Sub_F32(MLIB_Mul_F32(FRAC32(2*FLOAT_PI*FAST_LOOP_TS),\
														   	   (frac32_t)ptr->param_set.f_Hall_Th_LPF), FRAC32(2.0/65536.0)),\
														   	   MLIB_Add_F32(MLIB_Mul_F32(FRAC32(2*FLOAT_PI*FAST_LOOP_TS),\
														   	   (frac32_t)ptr->param_set.f_Hall_Th_LPF), FRAC32(2.0/65536.0)))>>1;

			ptr->Hall.LPF_StartUp_Position_N.sFltCoeff.f32B0 = ptr->Hall.LPF_StartUp_Position_P.sFltCoeff.f32B0;
			ptr->Hall.LPF_StartUp_Position_N.sFltCoeff.f32B1 = ptr->Hall.LPF_StartUp_Position_P.sFltCoeff.f32B1;
			ptr->Hall.LPF_StartUp_Position_N.sFltCoeff.f32A1 = ptr->Hall.LPF_StartUp_Position_P.sFltCoeff.f32A1;
		}
	}
}// end of Parameters_Tuning
#endif



#pragma GCC push_options
#pragma GCC optimize ("Os")
void Init_M1_Motor_Params(mc_t *ptr)
{
    // motor parameters
	ptr->motor_param.pp   		= (uint16_t)M1_PP_SCALED;  // #
	ptr->motor_param.Rs   		= FRAC32(M1_RS_SCALED);    // Ohm
	ptr->motor_param.Ld 		= FRAC32(M1_MOTOR_Ld);     // H
	ptr->motor_param.Lq 		= FRAC32(M1_MOTOR_Lq);     // H
	ptr->motor_param.Ke  		= FRAC32(M1_KE_SCALED);	   // Vs/rad
	ptr->motor_param.Kt  		= FRAC32(M1_KT_SCALED);	   // Nm/A
	ptr->motor_param.J   		= FRAC32(M1_MOTOR_J);      // kg*m^2

	// FreeMaster Scales
	ptr->FreeMasterScale.current_Scale		= M1_I_MAX;
	ptr->FreeMasterScale.voltage_Scale		= M1_U_MAX;
	ptr->FreeMasterScale.DCBvoltage_Scale	= M1_U_DCB_MAX;
	ptr->FreeMasterScale.w_el_to_n_mech		= M1_N_MECH_MAX;
	ptr->FreeMasterScale.w_el_s_to_n_mech_s = M1_W_EL_S_TO_N_MECH_S;
	ptr->FreeMasterScale.w_el_Scale			= M1_W_EL_MAX;
	ptr->FreeMasterScale.cTimer_TC_Scale	= M1_CTIMER_TC_MAX;
	ptr->FreeMasterScale.cTimer_time_Scale	= M1_CTIMER_TIME_MAX;
	ptr->FreeMasterScale.current_PI_Scale	= M1_I_PI;
	ptr->FreeMasterScale.speed_PI_Scale		= M1_W_PI;
	ptr->FreeMasterScale.hall_PI_Scale		= M1_PLL_PI;
	ptr->FreeMasterScale.LowSpeedRamp_Scale	= M1_LOW_SPEED_RAMP_SCALE;
	ptr->FreeMasterScale.FastLoop_Ts_Scale	= FAST_LOOP_TS;
	ptr->FreeMasterScale.pp_max_Scale		= M1_PP_MAX;
	ptr->FreeMasterScale.Rs_max_Scale		= M1_RS_MAX;
	ptr->FreeMasterScale.Ke_max_Scale		= M1_KE_MAX;
	ptr->FreeMasterScale.Kt_max_Scale		= M1_KT_MAX;

	// Faults
	ptr->faults.u_dc_under					= M1_U_DCB_UNDER;
	ptr->faults.u_dc_over					= M1_U_DCB_OVER;
	ptr->faults.i_Ph_over					= M1_I_PH_OVER;
	ptr->faults.i_dc_over_sw				= M1_I_DCB_OVER_SW;
	ptr->faults.sw_OC_faults_OnOff			= M1_SW_OC_FAULTS;
	ptr->faults.fault_cnt 					= 0;
	ptr->faults.switchFaultClear          	= false;

	ptr->Control_mode = SpeedControl;

	// foc
	ptr->foc.DutyCycleLimit					= M1_FOC_DUTY_CYCLE_LIMIT;

	// Current
	ptr->foc.i_phase.f16A					= 0;
	ptr->foc.i_phase.f16B					= 0;
	ptr->foc.i_phase.f16C					= 0;

	ptr->foc.i_AlBe.f16Alpha				= 0;
	ptr->foc.i_AlBe.f16Beta					= 0;

	ptr->foc.i_DQ.f16D						= 0;
	ptr->foc.i_DQ.f16Q						= 0;

	ptr->foc.i_DQ_Req.f16D					= 0;
	ptr->foc.i_DQ_Req.f16Q					= 0;

	ptr->foc.i_DQ_err.f16D					= 0;
	ptr->foc.i_DQ_err.f16Q					= 0;

	ptr->foc.i_D_Req						= 0;

	// Voltage
	ptr->foc.uDQReq.f16D					= 0;
	ptr->foc.uDQReq.f16Q					= 0;

	ptr->foc.uAlBeReq.f16Alpha				= 0;
	ptr->foc.uAlBeReq.f16Beta				= 0;

	ptr->foc.uAlBeReq_DCbus.f16Alpha		= 0;
	ptr->foc.uAlBeReq_DCbus.f16Beta			= 0;

	ptr->foc.PWM_ref.f16A 					= FRAC16(0.5F);
	ptr->foc.PWM_ref.f16B					= FRAC16(0.5F);
	ptr->foc.PWM_ref.f16C					= FRAC16(0.5F);

	// Position
	ptr->foc.thTransform.f16Sin				= 0;
	ptr->foc.thTransform.f16Cos				= 0;
	ptr->foc.Theta_el						= 0;

	// Speed
	ptr->foc.w_el_Req_Ramp					= 0;
	ptr->foc.w_el_Req						= 0;
	ptr->foc.w_el_Req_Cmd					= 0;
	ptr->foc.w_el_Req_Frm					= 0;
	ptr->foc.w_el							= 0;
	ptr->foc.w_el_err						= 0;

	// D-axis Current PI
	ptr->foc.PI_d.a32PGain    				= M1_KP_ID;
	ptr->foc.PI_d.a32IGain    				= M1_KI_ID;
	ptr->foc.PI_d.f16UpperLim 				= 0;
	ptr->foc.PI_d.f16LowerLim 				= 0;
	ptr->foc.PI_d.f16InErrK_1 				= 0;
	ptr->foc.PI_d.f32IAccK_1				= 0;
	ptr->foc.PI_d.bLimFlag    				= false;
	ptr->foc.PI_d_StopInteg 				= false;

	// Q-axis Current PI
	ptr->foc.PI_q.a32PGain    				= M1_KP_IQ;
	ptr->foc.PI_q.a32IGain    				= M1_KI_IQ;
	ptr->foc.PI_q.f16UpperLim 				= 0;
	ptr->foc.PI_q.f16LowerLim 				= 0;
	ptr->foc.PI_q.f16InErrK_1 				= 0;
	ptr->foc.PI_q.f32IAccK_1				= 0;
	ptr->foc.PI_q.bLimFlag    				= false;
	ptr->foc.PI_q_StopInteg 				= false;

	// Current Loop - Torque Limiter
	ptr->foc.PI_Te_lim.a32PGain    			= M1_KP_TE_LIM;
	ptr->foc.PI_Te_lim.a32IGain    			= M1_KI_TE_LIM;
	ptr->foc.PI_Te_lim.f16UpperLim 			= FRAC16(1.0);
	ptr->foc.PI_Te_lim.f16LowerLim 			= FRAC16(-1.0);
	ptr->foc.PI_Te_lim.f16InErrK_1 			= 0;
	ptr->foc.PI_Te_lim.f32IAccK_1			= 0;
	ptr->foc.PI_Te_lim.bLimFlag    			= false;
	ptr->foc.PI_Te_lim_StopInteg 			= false;
    ptr->foc.Torque_Limiter_OnOff			= false;

	// Speed PI
	ptr->foc.PI_w.a32PGain    				= M1_KP_W;
	ptr->foc.PI_w.a32IGain    				= M1_KI_W;
	ptr->foc.PI_w.f16UpperLim 				= M1_UPPER_LIM_W;
	ptr->foc.PI_w.f16LowerLim 				= M1_LOWER_LIM_W;
	ptr->foc.PI_w.f16InErrK_1 				= 0;
	ptr->foc.PI_w.f32IAccK_1				= 0;
	ptr->foc.PI_w.bLimFlag    				= false;
	ptr->foc.PI_w_StopInteg 				= false;

	// Speed Ramp
	ptr->foc.Ramp_speed.f32RampUp   		= M1_SPEED_RAMP_UP;
	ptr->foc.Ramp_speed.f32RampDown 		= M1_SPEED_RAMP_DOWN;
	ptr->foc.Ramp_speed.f32State			= 0;

	// Field-Weakening
	ptr->foc.FW_OnOff 								= false;
	ptr->foc.VectorMaxAmpl							= M1_UPPER_LIM_W;
	ptr->foc.FW.sFWPiParam.a32PGain 				= M1_KP_FW;
	ptr->foc.FW.sFWPiParam.a32IGain 				= M1_KI_FW;
	ptr->foc.FW.sFWPiParam.f16UpperLim 				= M1_UPPER_LIM_FW;
	ptr->foc.FW.sFWPiParam.f16LowerLim 				= M1_LOWER_LIM_FW;
	ptr->foc.FW.sFWPiParam.f32IAccK_1 				= 0;
	ptr->foc.FW.sFWPiParam.f16InErrK_1 				= 0;
	ptr->foc.FW.sFWPiParam.bLimFlag 				= 0;
	ptr->foc.FW.sIqErrIIR1Param.sFltCoeff.f32B0 	= M1_FW_LPF_B0;
	ptr->foc.FW.sIqErrIIR1Param.sFltCoeff.f32B1 	= M1_FW_LPF_B1;
	ptr->foc.FW.sIqErrIIR1Param.sFltCoeff.f32A1 	= M1_FW_LPF_A1;
	ptr->foc.FW.f16IqErrIIR1 						= 0;
	ptr->foc.FW.f16UFWErr 							= 0;
	ptr->foc.FW.f16FWErr 							= 0;
	ptr->foc.bStopIntegFlag 						= 0;
	ptr->foc.FW.pbStopIntegFlag 					= &ptr->foc.bStopIntegFlag;
	AMCLIB_CtrlFluxWkngInit_F16(FRAC16(0.0), &ptr->foc.FW);

	// Hall Processing
	ptr->Hall.pHall_A_gpio 						= BOARD_INITPINS_GPIO_M1_HALL_A_GPIO;
	ptr->Hall.Hall_A_pin  						= BOARD_INITPINS_GPIO_M1_HALL_A_GPIO_PIN;
	ptr->Hall.pHall_B_gpio 						= BOARD_INITPINS_GPIO_M1_HALL_B_GPIO;
	ptr->Hall.Hall_B_pin  						= BOARD_INITPINS_GPIO_M1_HALL_B_GPIO_PIN;
	ptr->Hall.pHall_C_gpio 						= BOARD_INITPINS_GPIO_M1_HALL_C_GPIO;
	ptr->Hall.Hall_C_pin  						= BOARD_INITPINS_GPIO_M1_HALL_C_GPIO_PIN;
	ptr->Hall.InA								= 0;
	ptr->Hall.InB								= 0;
	ptr->Hall.InC								= 0;
	ptr->Hall.InABC								= 0;
	ptr->Hall.sector							= 1;
	ptr->Hall.sector_old						= 1;
	ptr->Hall.sector_array[0] 					= M1_HALL_COMBINATION_0;
	ptr->Hall.sector_array[1] 					= M1_HALL_COMBINATION_1;
	ptr->Hall.sector_array[2] 					= M1_HALL_COMBINATION_2;
	ptr->Hall.sector_array[3] 					= M1_HALL_COMBINATION_3;
	ptr->Hall.sector_array[4] 					= M1_HALL_COMBINATION_4;
	ptr->Hall.sector_array[5] 					= M1_HALL_COMBINATION_5;
	ptr->Hall.Direction							= 1;
	ptr->Hall.TC_actual							= 0;
	ptr->Hall.TC_old							= 0;
	ptr->Hall.TC_delta							= 0;
	ptr->Hall.TC_delta_Req						= 0;
	ptr->Hall.SL_TC_delta						= 0;
	ptr->Hall.Time								= 0;
	ptr->Hall.Distance							= M1_HALL_DISTANCE;
	ptr->Hall.speed_predict_OnOff				= false;
	ptr->Hall.w_el								= 0;
	ptr->Hall.w_el_Filt							= 0;
	// Speed Low-Pass Filter
	ptr->Hall.LPF_w_el.sFltCoeff.f32B0  		= M1_HALL_W_EL_LPF_B0;
	ptr->Hall.LPF_w_el.sFltCoeff.f32B1  		= M1_HALL_W_EL_LPF_B1;
	ptr->Hall.LPF_w_el.sFltCoeff.f32A1  		= M1_HALL_W_EL_LPF_A1;
	GDFLIB_FilterIIR1Init_F16(&ptr->Hall.LPF_w_el);
	ptr->Hall.w_el_Req_Ramp						= 0;
	// position on the edge of Hall-sensor (positive direction)
	ptr->Hall.position_P_array[0]				= M1_POSITION_P_ARRAY_0;
	ptr->Hall.position_P_array[1]				= M1_POSITION_P_ARRAY_1;
	ptr->Hall.position_P_array[2]				= M1_POSITION_P_ARRAY_2;
	ptr->Hall.position_P_array[3]				= M1_POSITION_P_ARRAY_3;
	ptr->Hall.position_P_array[4]				= M1_POSITION_P_ARRAY_4;
	ptr->Hall.position_P_array[5]				= M1_POSITION_P_ARRAY_5;
	// position on the edge of Hall-sensor (negative direction)
	ptr->Hall.position_N_array[0]				= M1_POSITION_N_ARRAY_0;
	ptr->Hall.position_N_array[1]				= M1_POSITION_N_ARRAY_1;
	ptr->Hall.position_N_array[2]				= M1_POSITION_N_ARRAY_2;
	ptr->Hall.position_N_array[3]				= M1_POSITION_N_ARRAY_3;
	ptr->Hall.position_N_array[4]				= M1_POSITION_N_ARRAY_4;
	ptr->Hall.position_N_array[5]				= M1_POSITION_N_ARRAY_5;
	ptr->Hall.Position							= 0;
	// speed-to-position integration
	ptr->Hall.integ.a32Gain          			= M1_HALL_INTEG_GAIN;
	ptr->Hall.integ.f32IAccK_1       			= 0;
	ptr->Hall.integ.f16InValK_1      			= 0;
	ptr->Hall.dx_dt								= 0;
	ptr->Hall.Theta_el							= 0;
	ptr->Hall.Theta_shift						= 0;
	ptr->Hall.Theta_shifted						= 0;
	ptr->Hall.Theta_el_PLL						= 0;
#if HALL_PLL
	ptr->Hall.SinCos_Theta_el.f16Sin			= 0;
	ptr->Hall.SinCos_Theta_el.f16Cos			= 0;
	ptr->Hall.ThetaErr							= 0;
	ptr->Hall.w_el_PLL							= 0;
	ptr->Hall.SinCos_Theta_el_PLL.f16Sin		= 0;
	ptr->Hall.SinCos_Theta_el_PLL.f16Cos		= 0;
	// Phase-Locked Loop PI controller
	ptr->Hall.Xi_factor							= M1_HALL_PLL_ATTENUATION;
	ptr->Hall.PI_PLL.a32PGain            		= M1_HALL_PLL_KP_GAIN;
	ptr->Hall.PI_PLL.a32IGain            		= M1_HALL_PLL_KI_GAIN;
	ptr->Hall.PI_PLL.f16UpperLim         		= FRAC16(1);
	ptr->Hall.PI_PLL.f16LowerLim         		= FRAC16(-1);
	ptr->Hall.PI_PLL.f32IAccK_1					= 0;
	ptr->Hall.PI_PLL.f16InErrK_1				= 0;
	ptr->Hall.PI_PLL.bLimFlag    				= false;
	ptr->Hall.PI_PLL_StopInteg            		= false;
	// Phase-Locked Loop integration
	ptr->Hall.integ_PLL.a32Gain         		= M1_HALL_PLL_INTEG_GAIN;
	ptr->Hall.integ_PLL.f32IAccK_1       		= 0;
	ptr->Hall.integ_PLL.f16InValK_1      		= 0;
#endif
	ptr->Hall.StartUp_Shift						= M1_HALL_STARTUP_SHIFT;
	ptr->Hall.StartUp_Position_P				= 0;
	// Startup position LPF for positive direction
	ptr->Hall.LPF_StartUp_Position_P.sFltCoeff.f32B0  	= M1_HALL_STARTUP_LPF_B0;
	ptr->Hall.LPF_StartUp_Position_P.sFltCoeff.f32B1  	= M1_HALL_STARTUP_LPF_B1;
	ptr->Hall.LPF_StartUp_Position_P.sFltCoeff.f32A1  	= M1_HALL_STARTUP_LPF_A1;
	GDFLIB_FilterIIR1Init_F16(&ptr->Hall.LPF_StartUp_Position_P);
	ptr->Hall.StartUp_Position_P_avg					= 0;
	ptr->Hall.StartUp_Position_N						= 0;
	// Startup position LPF for negative direction
	ptr->Hall.LPF_StartUp_Position_N.sFltCoeff.f32B0  	= M1_HALL_STARTUP_LPF_B0;
	ptr->Hall.LPF_StartUp_Position_N.sFltCoeff.f32B1  	= M1_HALL_STARTUP_LPF_B1;
	ptr->Hall.LPF_StartUp_Position_N.sFltCoeff.f32A1  	= M1_HALL_STARTUP_LPF_A1;
	GDFLIB_FilterIIR1Init_F16(&ptr->Hall.LPF_StartUp_Position_N);
	ptr->Hall.StartUp_Position_N_avg					= 0;
	ptr->Hall.Position_AVG_OnOff 						= true;
	ptr->Hall.edge_count								= 0;
	ptr->Hall.number_of_startup_edges					= M1_STARTUP_EDGES;
	ptr->Hall.w_el_sector_adc_read						= M1_W_EL_SECTOR_ADC_READ;
#if HALL_CALIB
	// Hall Calibration
	ptr->Hall.hall_calib.Hall_Calibration_OnOff 	= 0;
	ptr->Hall.hall_calib.time_cnt 					= 0;
	ptr->Hall.hall_calib.time_cnt_Max 				= (int32_t)M1_VECTOR_ACTIVE_TIME;
	ptr->Hall.hall_calib.time_cnt_read 				= (int32_t)M1_VECTOR_READ_TIME;
	ptr->Hall.hall_calib.vector 					= 1;
	ptr->Hall.hall_calib.same_combinations 			= 0;
	ptr->Hall.hall_calib.check_result				= 0;
	ptr->Hall.hall_calib.round_number				= 1;
	ptr->Hall.hall_calib.Theta_el					= 0;
	ptr->Hall.hall_calib.thTransform.f16Sin			= 0;
	ptr->Hall.hall_calib.thTransform.f16Cos			= 0;
	ptr->Hall.hall_calib.uDQReq.f16D				= 0;
	ptr->Hall.hall_calib.uDQReq.f16Q				= 0;
	ptr->Hall.hall_calib.uAlBeReq.f16Alpha			= 0;
	ptr->Hall.hall_calib.uAlBeReq.f16Beta			= 0;
	ptr->Hall.hall_calib.Rs 						= M1_HALL_CALIB_RS;
	ptr->Hall.hall_calib.OhmScale 					= M1_OHM_SCALE;
	ptr->Hall.hall_calib.OhmScaleShift				= M1_OHM_SCALE_SHIFT;
	ptr->Hall.hall_calib.id_Max 					= M1_HALL_CALIB_ID_MAX;
	ptr->Hall.hall_calib.Hall_Calibration_Done 		= 0;
#endif
	// Stall Detection
	ptr->Hall.Stall.edge_count						= 0;
	ptr->Hall.Stall.number_of_stall_edges			= M1_STALL_EDGES;
	ptr->Hall.Stall.time_cnt						= 0;
	ptr->Hall.Stall.time_cnt_Max					= (int32_t)M1_STALL_TIME_1;
	ptr->Hall.Stall.time_cnt_Max_off				= (int32_t)M1_STALL_TIME_2;
	ptr->Hall.Stall.Theta_shift						= M1_STALL_POSITION_ADVANCE;
	ptr->Hall.Stall.Stall_Event 					= 0;
	ptr->Hall.Stall.Stall_Event_off 				= 0;

	// Parameters Detection
	ptr->param_detect.Parameters_detection_OnOff		   	= false;
#if PARAMETERS_DETECTION
	ptr->param_detect.eEstimRLRetVal 						= ESTIMRL_RET_IN_PROGRESS;
	ptr->param_detect.g_sEstimRLInitCfg.u32SamplingFreq  	= (uint32_t)FAST_LOOP_FREQ;
	ptr->param_detect.g_sEstimRLInitCfg.fltIDcMax   	    = M1_RL_ESTIM_I_REQ_MAX;  /* Maximum DC current [A]. */
	ptr->param_detect.g_sEstimRLInitCfg.fltIDcLd    	    = 0;   /* DC current used for Ld measurement [A]. */
	ptr->param_detect.g_sEstimRLInitCfg.fltIDcLq   	    	= 0;   /* DC current used for Lq measurement [A]. */
	ptr->param_detect.g_sEstimRLInitCfg.fltIDcNegMax     	= 0;   /* Maximum allowed negative d-axis DC current [A]. Note that too large negative DC current can cause permanent damage to the motor. Setting fltIDcNegMax to a safe value prevents irreversible demagnetization of the PMSM's magnets. The value of fltIDcNegMax must be negative or zero. */
	ptr->param_detect.g_sEstimRLInitCfg.u16LdqNumMeas    	= 0;   /* Number of measured d-axis DC current levels. If this parameter is not 1, the function will perform automatic measurement for a range of DC currents. Otherwise, only one measurement will be performed. */
	ptr->param_detect.g_sEstimRLStruct.fltLd  		    	= 0;   /* Estimated d-axis inductance at zero DC current [H]. */
	ptr->param_detect.g_sEstimRLStruct.fltLq  		    	= 0;   /* Estimated q-axis inductance at maximal DC current [H]. */
	ptr->param_detect.g_sEstimRLStruct.fltR  		    	= 0;   /* Estimated resistance [Ohm]. */
	ptr->param_detect.g_sEstimRLStruct.fltUdt  		    	= 0;   /* Estimated dead time voltage drop of the power stage [V]. */
	ptr->param_detect.g_sEstimRLCtrlRun.fltIDcDReq       	= 0;   /* Required DC current in the d-axis */
	ptr->param_detect.g_sEstimRLCtrlRun.fltIDcQReq      	= 0;   /* Required DC current in the q-axis */
	ptr->param_detect.g_sEstimRLCtrlRun.fltIAcReq   	    = 0;   /* Amplitude of the required AC current */
	ptr->param_detect.g_sEstimRLCtrlRun.u16FAc   	    	= 0;   /* AC current frequency */
	ptr->param_detect.g_sEstimRLCtrlRun.u8LdqSwitch      	= 0;   /* Switches between Ld (u8LdqSwitch = 0) and Lq (u8LdqSwitch = 1) measurement */
	ptr->param_detect.g_sEstimRLAdvTune = (MCAA_ESTIMRL_ADV_TUNE_T)ESTIMRL_ADV_TUNE_DEFAULT;/* Advanced tuning parameters EstimRL algorithm */
	ptr->param_detect.eEstimRLInitRetVal = MCAA_EstimRLInit_FLT(&ptr->param_detect.g_sEstimRLInitCfg, &ptr->param_detect.g_sEstimRLStruct, &ptr->param_detect.g_sEstimRLAdvTune);
#endif

	// automatic control
	M1_auto_ctrl.State 					    = M1_Stop;
	M1_auto_ctrl.w_el_Req_startup 			= M1_W_EL_REQ_STARTUP;
	M1_auto_ctrl.w_el_Req_reverse			= 0;
	M1_auto_ctrl.reverse					= 0;
	M1_auto_ctrl.control_OnOff				= true;
	M1_auto_ctrl.Ramp_Low_Speed.f32RampUp   = M1_LOW_SPEED_RAMP_UP;
	M1_auto_ctrl.Ramp_Low_Speed.f32RampDown	= M1_LOW_SPEED_RAMP_DOWN;
	M1_auto_ctrl.Ramp_Low_Speed.f32State	= 0;
	M1_auto_ctrl.startup_vQ 				= M1_LOW_SPEED_VQ_REQ;
	M1_auto_ctrl.startup_iQ 				= M1_LOW_SPEED_IQ_REQ;

}// end of Init_M1_Motor_Params
#pragma GCC pop_options



#pragma GCC push_options
#pragma GCC optimize ("Os")
void Init_M2_Motor_Params(mc_t *ptr)
{
    // motor parameters
	ptr->motor_param.pp   		= (uint16_t)M2_PP_SCALED;  // #
	ptr->motor_param.Rs   		= FRAC32(M2_RS_SCALED);    // Ohm
	ptr->motor_param.Ld 		= FRAC32(M2_MOTOR_Ld);     // H
	ptr->motor_param.Lq 		= FRAC32(M2_MOTOR_Lq);     // H
	ptr->motor_param.Ke  		= FRAC32(M2_KE_SCALED);	   // Vs/rad
	ptr->motor_param.Kt  		= FRAC32(M2_KT_SCALED);	   // Nm/A
	ptr->motor_param.J   		= FRAC32(M2_MOTOR_J);      // kg*m^2

	// FreeMaster Scales
	ptr->FreeMasterScale.current_Scale		= M2_I_MAX;
	ptr->FreeMasterScale.voltage_Scale		= M2_U_MAX;
	ptr->FreeMasterScale.DCBvoltage_Scale	= M2_U_DCB_MAX;
	ptr->FreeMasterScale.w_el_to_n_mech		= M2_N_MECH_MAX;
	ptr->FreeMasterScale.w_el_s_to_n_mech_s = M2_W_EL_S_TO_N_MECH_S;
	ptr->FreeMasterScale.w_el_Scale			= M2_W_EL_MAX;
	ptr->FreeMasterScale.cTimer_TC_Scale	= M2_CTIMER_TC_MAX;
	ptr->FreeMasterScale.cTimer_time_Scale	= M2_CTIMER_TIME_MAX;
	ptr->FreeMasterScale.current_PI_Scale	= M2_I_PI;
	ptr->FreeMasterScale.speed_PI_Scale		= M2_W_PI;
	ptr->FreeMasterScale.hall_PI_Scale		= M2_PLL_PI;
	ptr->FreeMasterScale.LowSpeedRamp_Scale	= M2_LOW_SPEED_RAMP_SCALE;
	ptr->FreeMasterScale.FastLoop_Ts_Scale	= FAST_LOOP_TS;
	ptr->FreeMasterScale.pp_max_Scale		= M2_PP_MAX;
	ptr->FreeMasterScale.Rs_max_Scale		= M2_RS_MAX;
	ptr->FreeMasterScale.Ke_max_Scale		= M2_KE_MAX;
	ptr->FreeMasterScale.Kt_max_Scale		= M2_KT_MAX;

	// Faults
	ptr->faults.u_dc_under					= M2_U_DCB_UNDER;
	ptr->faults.u_dc_over					= M2_U_DCB_OVER;
	ptr->faults.i_Ph_over					= M2_I_PH_OVER;
	ptr->faults.i_dc_over_sw				= M2_I_DCB_OVER_SW;
	ptr->faults.sw_OC_faults_OnOff			= M2_SW_OC_FAULTS;
	ptr->faults.fault_cnt 					= 0;
	ptr->faults.switchFaultClear          	= false;

	ptr->Control_mode = SpeedControl;

	// foc
	ptr->foc.DutyCycleLimit					= M2_FOC_DUTY_CYCLE_LIMIT;

	// Current
	ptr->foc.i_phase.f16A					= 0;
	ptr->foc.i_phase.f16B					= 0;
	ptr->foc.i_phase.f16C					= 0;

	ptr->foc.i_AlBe.f16Alpha				= 0;
	ptr->foc.i_AlBe.f16Beta					= 0;

	ptr->foc.i_DQ.f16D						= 0;
	ptr->foc.i_DQ.f16Q						= 0;

	ptr->foc.i_DQ_Req.f16D					= 0;
	ptr->foc.i_DQ_Req.f16Q					= 0;

	ptr->foc.i_DQ_err.f16D					= 0;
	ptr->foc.i_DQ_err.f16Q					= 0;

	ptr->foc.i_D_Req						= 0;

	// Voltage
	ptr->foc.uDQReq.f16D					= 0;
	ptr->foc.uDQReq.f16Q					= 0;

	ptr->foc.uAlBeReq.f16Alpha				= 0;
	ptr->foc.uAlBeReq.f16Beta				= 0;

	ptr->foc.uAlBeReq_DCbus.f16Alpha		= 0;
	ptr->foc.uAlBeReq_DCbus.f16Beta			= 0;

	ptr->foc.PWM_ref.f16A 					= FRAC16(0.5F);
	ptr->foc.PWM_ref.f16B					= FRAC16(0.5F);
	ptr->foc.PWM_ref.f16C					= FRAC16(0.5F);

	// Position
	ptr->foc.thTransform.f16Sin				= 0;
	ptr->foc.thTransform.f16Cos				= 0;
	ptr->foc.Theta_el						= 0;

	// Speed
	ptr->foc.w_el_Req_Ramp					= 0;
	ptr->foc.w_el_Req						= 0;
	ptr->foc.w_el_Req_Cmd					= 0;
	ptr->foc.w_el_Req_Frm					= 0;
	ptr->foc.w_el							= 0;
	ptr->foc.w_el_err						= 0;

	// D-axis Current PI
	ptr->foc.PI_d.a32PGain    				= M2_KP_ID;
	ptr->foc.PI_d.a32IGain    				= M2_KI_ID;
	ptr->foc.PI_d.f16UpperLim 				= 0;
	ptr->foc.PI_d.f16LowerLim 				= 0;
	ptr->foc.PI_d.f16InErrK_1 				= 0;
	ptr->foc.PI_d.f32IAccK_1				= 0;
	ptr->foc.PI_d.bLimFlag    				= false;
	ptr->foc.PI_d_StopInteg 				= false;

	// Q-axis Current PI
	ptr->foc.PI_q.a32PGain    				= M2_KP_IQ;
	ptr->foc.PI_q.a32IGain    				= M2_KI_IQ;
	ptr->foc.PI_q.f16UpperLim 				= 0;
	ptr->foc.PI_q.f16LowerLim 				= 0;
	ptr->foc.PI_q.f16InErrK_1 				= 0;
	ptr->foc.PI_q.f32IAccK_1				= 0;
	ptr->foc.PI_q.bLimFlag    				= false;
	ptr->foc.PI_q_StopInteg 				= false;

	// Current Loop - Torque Limiter
	ptr->foc.PI_Te_lim.a32PGain    			= M2_KP_TE_LIM;
	ptr->foc.PI_Te_lim.a32IGain    			= M2_KI_TE_LIM;
	ptr->foc.PI_Te_lim.f16UpperLim 			= FRAC16(1.0);
	ptr->foc.PI_Te_lim.f16LowerLim 			= FRAC16(-1.0);
	ptr->foc.PI_Te_lim.f16InErrK_1 			= 0;
	ptr->foc.PI_Te_lim.f32IAccK_1			= 0;
	ptr->foc.PI_Te_lim.bLimFlag    			= false;
	ptr->foc.PI_Te_lim_StopInteg 			= false;
    ptr->foc.Torque_Limiter_OnOff			= false;

	// Speed PI
	ptr->foc.PI_w.a32PGain    				= M2_KP_W;
	ptr->foc.PI_w.a32IGain    				= M2_KI_W;
	ptr->foc.PI_w.f16UpperLim 				= M2_UPPER_LIM_W;
	ptr->foc.PI_w.f16LowerLim 				= M2_LOWER_LIM_W;
	ptr->foc.PI_w.f16InErrK_1 				= 0;
	ptr->foc.PI_w.f32IAccK_1				= 0;
	ptr->foc.PI_w.bLimFlag    				= false;
	ptr->foc.PI_w_StopInteg 				= false;

	// Speed Ramp
	ptr->foc.Ramp_speed.f32RampUp   		= M2_SPEED_RAMP_UP;
	ptr->foc.Ramp_speed.f32RampDown 		= M2_SPEED_RAMP_DOWN;
	ptr->foc.Ramp_speed.f32State			= 0;

	// Field-Weakening
	ptr->foc.FW_OnOff 								= false;
	ptr->foc.VectorMaxAmpl							= M2_UPPER_LIM_W;
	ptr->foc.FW.sFWPiParam.a32PGain 				= M2_KP_FW;
	ptr->foc.FW.sFWPiParam.a32IGain 				= M2_KI_FW;
	ptr->foc.FW.sFWPiParam.f16UpperLim 				= M2_UPPER_LIM_FW;
	ptr->foc.FW.sFWPiParam.f16LowerLim 				= M2_LOWER_LIM_FW;
	ptr->foc.FW.sFWPiParam.f32IAccK_1 				= 0;
	ptr->foc.FW.sFWPiParam.f16InErrK_1 				= 0;
	ptr->foc.FW.sFWPiParam.bLimFlag 				= 0;
	ptr->foc.FW.sIqErrIIR1Param.sFltCoeff.f32B0 	= M2_FW_LPF_B0;
	ptr->foc.FW.sIqErrIIR1Param.sFltCoeff.f32B1 	= M2_FW_LPF_B1;
	ptr->foc.FW.sIqErrIIR1Param.sFltCoeff.f32A1 	= M2_FW_LPF_A1;
	ptr->foc.FW.f16IqErrIIR1 						= 0;
	ptr->foc.FW.f16UFWErr 							= 0;
	ptr->foc.FW.f16FWErr 							= 0;
	ptr->foc.bStopIntegFlag 						= 0;
	ptr->foc.FW.pbStopIntegFlag 					= &ptr->foc.bStopIntegFlag;
	AMCLIB_CtrlFluxWkngInit_F16(FRAC16(0.0), &ptr->foc.FW);

	// Hall Processing
	ptr->Hall.pHall_A_gpio 						= BOARD_INITPINS_GPIO_M2_HALL_A_GPIO;
	ptr->Hall.Hall_A_pin  						= BOARD_INITPINS_GPIO_M2_HALL_A_GPIO_PIN;
	ptr->Hall.pHall_B_gpio 						= BOARD_INITPINS_GPIO_M2_HALL_B_GPIO;
	ptr->Hall.Hall_B_pin  						= BOARD_INITPINS_GPIO_M2_HALL_B_GPIO_PIN;
	ptr->Hall.pHall_C_gpio 						= BOARD_INITPINS_GPIO_M2_HALL_C_GPIO;
	ptr->Hall.Hall_C_pin  						= BOARD_INITPINS_GPIO_M2_HALL_C_GPIO_PIN;
	ptr->Hall.InA								= 0;
	ptr->Hall.InB								= 0;
	ptr->Hall.InC								= 0;
	ptr->Hall.InABC								= 0;
	ptr->Hall.sector							= 1;
	ptr->Hall.sector_old						= 1;
	ptr->Hall.sector_array[0] 					= M2_HALL_COMBINATION_0;
	ptr->Hall.sector_array[1] 					= M2_HALL_COMBINATION_1;
	ptr->Hall.sector_array[2] 					= M2_HALL_COMBINATION_2;
	ptr->Hall.sector_array[3] 					= M2_HALL_COMBINATION_3;
	ptr->Hall.sector_array[4] 					= M2_HALL_COMBINATION_4;
	ptr->Hall.sector_array[5] 					= M2_HALL_COMBINATION_5;
	ptr->Hall.Direction							= 1;
	ptr->Hall.TC_actual							= 0;
	ptr->Hall.TC_old							= 0;
	ptr->Hall.TC_delta							= 0;
	ptr->Hall.TC_delta_Req						= 0;
	ptr->Hall.SL_TC_delta						= 0;
	ptr->Hall.Time								= 0;
	ptr->Hall.Distance							= M2_HALL_DISTANCE;
	ptr->Hall.speed_predict_OnOff				= false;
	ptr->Hall.w_el								= 0;
	ptr->Hall.w_el_Filt							= 0;
	// Speed Low-Pass Filter
	ptr->Hall.LPF_w_el.sFltCoeff.f32B0  		= M2_HALL_W_EL_LPF_B0;
	ptr->Hall.LPF_w_el.sFltCoeff.f32B1  		= M2_HALL_W_EL_LPF_B1;
	ptr->Hall.LPF_w_el.sFltCoeff.f32A1  		= M2_HALL_W_EL_LPF_A1;
	GDFLIB_FilterIIR1Init_F16(&ptr->Hall.LPF_w_el);
	ptr->Hall.w_el_Req_Ramp						= 0;
	// position on the edge of Hall-sensor (positive direction)
	ptr->Hall.position_P_array[0]				= M2_POSITION_P_ARRAY_0;
	ptr->Hall.position_P_array[1]				= M2_POSITION_P_ARRAY_1;
	ptr->Hall.position_P_array[2]				= M2_POSITION_P_ARRAY_2;
	ptr->Hall.position_P_array[3]				= M2_POSITION_P_ARRAY_3;
	ptr->Hall.position_P_array[4]				= M2_POSITION_P_ARRAY_4;
	ptr->Hall.position_P_array[5]				= M2_POSITION_P_ARRAY_5;
	// position on the edge of Hall-sensor (negative direction)
	ptr->Hall.position_N_array[0]				= M2_POSITION_N_ARRAY_0;
	ptr->Hall.position_N_array[1]				= M2_POSITION_N_ARRAY_1;
	ptr->Hall.position_N_array[2]				= M2_POSITION_N_ARRAY_2;
	ptr->Hall.position_N_array[3]				= M2_POSITION_N_ARRAY_3;
	ptr->Hall.position_N_array[4]				= M2_POSITION_N_ARRAY_4;
	ptr->Hall.position_N_array[5]				= M2_POSITION_N_ARRAY_5;
	ptr->Hall.Position							= 0;
	// speed-to-position integration
	ptr->Hall.integ.a32Gain          			= M2_HALL_INTEG_GAIN;
	ptr->Hall.integ.f32IAccK_1       			= 0;
	ptr->Hall.integ.f16InValK_1      			= 0;
	ptr->Hall.dx_dt								= 0;
	ptr->Hall.Theta_el							= 0;
	ptr->Hall.Theta_shift						= 0;
	ptr->Hall.Theta_shifted						= 0;
	ptr->Hall.Theta_el_PLL						= 0;
#if HALL_PLL
	ptr->Hall.SinCos_Theta_el.f16Sin			= 0;
	ptr->Hall.SinCos_Theta_el.f16Cos			= 0;
	ptr->Hall.ThetaErr							= 0;
	ptr->Hall.w_el_PLL							= 0;
	ptr->Hall.SinCos_Theta_el_PLL.f16Sin		= 0;
	ptr->Hall.SinCos_Theta_el_PLL.f16Cos		= 0;
	// Phase-Locked Loop PI controller
	ptr->Hall.Xi_factor							= M2_HALL_PLL_ATTENUATION;
	ptr->Hall.PI_PLL.a32PGain            		= M2_HALL_PLL_KP_GAIN;
	ptr->Hall.PI_PLL.a32IGain            		= M2_HALL_PLL_KI_GAIN;
	ptr->Hall.PI_PLL.f16UpperLim         		= FRAC16(1);
	ptr->Hall.PI_PLL.f16LowerLim         		= FRAC16(-1);
	ptr->Hall.PI_PLL.f32IAccK_1					= 0;
	ptr->Hall.PI_PLL.f16InErrK_1				= 0;
	ptr->Hall.PI_PLL.bLimFlag    				= false;
	ptr->Hall.PI_PLL_StopInteg            		= false;
	// Phase-Locked Loop integration
	ptr->Hall.integ_PLL.a32Gain         		= M2_HALL_PLL_INTEG_GAIN;
	ptr->Hall.integ_PLL.f32IAccK_1       		= 0;
	ptr->Hall.integ_PLL.f16InValK_1      		= 0;
#endif
	ptr->Hall.StartUp_Shift						= M2_HALL_STARTUP_SHIFT;
	ptr->Hall.StartUp_Position_P				= 0;
	// Startup position LPF for positive direction
	ptr->Hall.LPF_StartUp_Position_P.sFltCoeff.f32B0  	= M2_HALL_STARTUP_LPF_B0;
	ptr->Hall.LPF_StartUp_Position_P.sFltCoeff.f32B1  	= M2_HALL_STARTUP_LPF_B1;
	ptr->Hall.LPF_StartUp_Position_P.sFltCoeff.f32A1  	= M2_HALL_STARTUP_LPF_A1;
	GDFLIB_FilterIIR1Init_F16(&ptr->Hall.LPF_StartUp_Position_P);
	ptr->Hall.StartUp_Position_P_avg					= 0;
	ptr->Hall.StartUp_Position_N						= 0;
	// Startup position LPF for negative direction
	ptr->Hall.LPF_StartUp_Position_N.sFltCoeff.f32B0  	= M2_HALL_STARTUP_LPF_B0;
	ptr->Hall.LPF_StartUp_Position_N.sFltCoeff.f32B1  	= M2_HALL_STARTUP_LPF_B1;
	ptr->Hall.LPF_StartUp_Position_N.sFltCoeff.f32A1  	= M2_HALL_STARTUP_LPF_A1;
	GDFLIB_FilterIIR1Init_F16(&ptr->Hall.LPF_StartUp_Position_N);
	ptr->Hall.StartUp_Position_N_avg					= 0;
	ptr->Hall.Position_AVG_OnOff 						= true;
	ptr->Hall.edge_count								= 0;
	ptr->Hall.number_of_startup_edges					= M2_STARTUP_EDGES;
	ptr->Hall.w_el_sector_adc_read						= M2_W_EL_SECTOR_ADC_READ;
#if HALL_CALIB
	// Hall Calibration
	ptr->Hall.hall_calib.Hall_Calibration_OnOff 	= 0;
	ptr->Hall.hall_calib.time_cnt 					= 0;
	ptr->Hall.hall_calib.time_cnt_Max 				= (int32_t)M2_VECTOR_ACTIVE_TIME;
	ptr->Hall.hall_calib.time_cnt_read 				= (int32_t)M2_VECTOR_READ_TIME;
	ptr->Hall.hall_calib.vector 					= 1;
	ptr->Hall.hall_calib.same_combinations 			= 0;
	ptr->Hall.hall_calib.check_result				= 0;
	ptr->Hall.hall_calib.round_number				= 1;
	ptr->Hall.hall_calib.Theta_el					= 0;
	ptr->Hall.hall_calib.thTransform.f16Sin			= 0;
	ptr->Hall.hall_calib.thTransform.f16Cos			= 0;
	ptr->Hall.hall_calib.uDQReq.f16D				= 0;
	ptr->Hall.hall_calib.uDQReq.f16Q				= 0;
	ptr->Hall.hall_calib.uAlBeReq.f16Alpha			= 0;
	ptr->Hall.hall_calib.uAlBeReq.f16Beta			= 0;
	ptr->Hall.hall_calib.Rs 						= M2_HALL_CALIB_RS;
	ptr->Hall.hall_calib.OhmScale 					= M2_OHM_SCALE;
	ptr->Hall.hall_calib.OhmScaleShift				= M2_OHM_SCALE_SHIFT;
	ptr->Hall.hall_calib.id_Max 					= M2_HALL_CALIB_ID_MAX;
	ptr->Hall.hall_calib.Hall_Calibration_Done 		= 0;
#endif
	// Stall Detection
	ptr->Hall.Stall.edge_count						= 0;
	ptr->Hall.Stall.number_of_stall_edges			= M2_STALL_EDGES;
	ptr->Hall.Stall.time_cnt						= 0;
	ptr->Hall.Stall.time_cnt_Max					= (int32_t)M2_STALL_TIME_1;
	ptr->Hall.Stall.time_cnt_Max_off				= (int32_t)M2_STALL_TIME_2;
	ptr->Hall.Stall.Theta_shift						= M2_STALL_POSITION_ADVANCE;
	ptr->Hall.Stall.Stall_Event 					= 0;
	ptr->Hall.Stall.Stall_Event_off 				= 0;

	// Parameters Detection
	ptr->param_detect.Parameters_detection_OnOff		   	= false;
#if PARAMETERS_DETECTION
	ptr->param_detect.eEstimRLRetVal 						= ESTIMRL_RET_IN_PROGRESS;
	ptr->param_detect.g_sEstimRLInitCfg.u32SamplingFreq  	= (uint32_t)FAST_LOOP_FREQ;
	ptr->param_detect.g_sEstimRLInitCfg.fltIDcMax   	    = M2_RL_ESTIM_I_REQ_MAX;  /* Maximum DC current [A]. */
	ptr->param_detect.g_sEstimRLInitCfg.fltIDcLd    	    = 0;   /* DC current used for Ld measurement [A]. */
	ptr->param_detect.g_sEstimRLInitCfg.fltIDcLq   	    	= 0;   /* DC current used for Lq measurement [A]. */
	ptr->param_detect.g_sEstimRLInitCfg.fltIDcNegMax     	= 0;   /* Maximum allowed negative d-axis DC current [A]. Note that too large negative DC current can cause permanent damage to the motor. Setting fltIDcNegMax to a safe value prevents irreversible demagnetization of the PMSM's magnets. The value of fltIDcNegMax must be negative or zero. */
	ptr->param_detect.g_sEstimRLInitCfg.u16LdqNumMeas    	= 0;   /* Number of measured d-axis DC current levels. If this parameter is not 1, the function will perform automatic measurement for a range of DC currents. Otherwise, only one measurement will be performed. */
	ptr->param_detect.g_sEstimRLStruct.fltLd  		    	= 0;   /* Estimated d-axis inductance at zero DC current [H]. */
	ptr->param_detect.g_sEstimRLStruct.fltLq  		    	= 0;   /* Estimated q-axis inductance at maximal DC current [H]. */
	ptr->param_detect.g_sEstimRLStruct.fltR  		    	= 0;   /* Estimated resistance [Ohm]. */
	ptr->param_detect.g_sEstimRLStruct.fltUdt  		    	= 0;   /* Estimated dead time voltage drop of the power stage [V]. */
	ptr->param_detect.g_sEstimRLCtrlRun.fltIDcDReq       	= 0;   /* Required DC current in the d-axis */
	ptr->param_detect.g_sEstimRLCtrlRun.fltIDcQReq      	= 0;   /* Required DC current in the q-axis */
	ptr->param_detect.g_sEstimRLCtrlRun.fltIAcReq   	    = 0;   /* Amplitude of the required AC current */
	ptr->param_detect.g_sEstimRLCtrlRun.u16FAc   	    	= 0;   /* AC current frequency */
	ptr->param_detect.g_sEstimRLCtrlRun.u8LdqSwitch      	= 0;   /* Switches between Ld (u8LdqSwitch = 0) and Lq (u8LdqSwitch = 1) measurement */
	ptr->param_detect.g_sEstimRLAdvTune = (MCAA_ESTIMRL_ADV_TUNE_T)ESTIMRL_ADV_TUNE_DEFAULT;/* Advanced tuning parameters EstimRL algorithm */
	ptr->param_detect.eEstimRLInitRetVal = MCAA_EstimRLInit_FLT(&ptr->param_detect.g_sEstimRLInitCfg, &ptr->param_detect.g_sEstimRLStruct, &ptr->param_detect.g_sEstimRLAdvTune);
#endif

	// automatic control
	M2_auto_ctrl.State 					    = M2_Stop;
	M2_auto_ctrl.w_el_Req_startup 			= M2_W_EL_REQ_STARTUP;
	M2_auto_ctrl.w_el_Req_reverse			= 0;
	M2_auto_ctrl.reverse					= 0;
	M2_auto_ctrl.control_OnOff				= true;
	M2_auto_ctrl.Ramp_Low_Speed.f32RampUp   = M2_LOW_SPEED_RAMP_UP;
	M2_auto_ctrl.Ramp_Low_Speed.f32RampDown	= M2_LOW_SPEED_RAMP_DOWN;
	M2_auto_ctrl.Ramp_Low_Speed.f32State	= 0;
	M2_auto_ctrl.startup_vQ 				= M2_LOW_SPEED_VQ_REQ;
	M2_auto_ctrl.startup_iQ 				= M2_LOW_SPEED_IQ_REQ;

}// end of Init_M2_Motor_Params
#pragma GCC pop_options


