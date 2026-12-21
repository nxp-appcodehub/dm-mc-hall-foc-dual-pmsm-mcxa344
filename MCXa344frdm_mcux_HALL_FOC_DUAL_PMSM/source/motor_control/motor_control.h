/*
 * Copyright 2026 NXP
 * All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef _MOTOR_CONTROL_H_
#define _MOTOR_CONTROL_H_

#include "amclib.h"
#include "mcdrv_eFlex_pwm.h"
#include "mcdrv_adc.h"
#include "Hall.h"
#if PARAMETERS_DETECTION
#include "mcaa_lib_fp.h"
#endif



typedef struct
{
    uint16_t  pp;   // #
    frac32_t  Rs;   // Ohm
    frac32_t  Ld;   // H
    frac32_t  Lq;   // H
    frac32_t  Ke; 	// Vs/rad
    frac32_t  Kt;  	// Nm/A
    frac32_t  J;    // kg*m^2

}motor_param_t;



typedef struct
{
#if PARAMETERS_TUNING
	bool_t   	set_w_PI;		// on/off speed loop tuning
	acc32_t 	f_w_PI;			// BW of speed PI in Hz
	acc32_t 	f_fw_LPF;		// BW of field-weakening LPF in Hz

	bool_t    	set_i_PI;		// on/off current loop tuning
	acc32_t 	f_i_PI;			// BW of current PI in Hz

	bool_t   	set_Halls;		// on/off hall processing tuning
	acc32_t  	f_Hall_PLL;		// BW of phase-locked loop PI in Hz
	acc32_t 	f_Hall_w_LPF;	// BW of speed LPF in Hz
	acc32_t 	f_Hall_Th_LPF;	// BW of startup position LPF in Hz
#endif
}param_set_t;



typedef struct
{
	bool_t							Parameters_detection_OnOff;
#if PARAMETERS_DETECTION
	MCAA_ESTIMRL_INIT_RET_T_FLT  	eEstimRLInitRetVal;   /* Return value of the MCAA_EstimRLInit() */
	MCAA_ESTIMRL_INIT_T_FLT 		g_sEstimRLInitCfg;    /* RL estimation initialization structure */
	MCAA_ESTIMRL_T_FLT 	  			g_sEstimRLStruct;     /* RL estimation configuration structure */
	MCAA_ESTIMRL_RET_T_FLT 	  		eEstimRLRetVal;       /* Return value of the MCAA_EstimRL() */
	MCAA_ESTIMRL_RUN_T_FLT  		g_sEstimRLCtrlRun;
	MCAA_ESTIMRL_ADV_TUNE_T			g_sEstimRLAdvTune;
	float_t 						Rs;
	float_t 						Ld;
	float_t 						Lq;
	float_t 						Vdt;
	GMCLIB_2COOR_ALBE_T_FLT			i_AlBe;
	GMCLIB_2COOR_ALBE_T_FLT			uAlBeReq;
	float_t 						uDCbus;
#endif
}param_detect_t;



typedef struct
{
	GMCLIB_3COOR_T_F16 			i_phase;
	GMCLIB_2COOR_ALBE_T_F16		i_AlBe;
	GMCLIB_2COOR_DQ_T_F16		i_DQ;
	GMCLIB_2COOR_DQ_T_F16		i_DQ_Req;
	GMCLIB_2COOR_DQ_T_F16		i_DQ_err;
	frac16_t 					i_D_Req;

	GMCLIB_2COOR_SINCOS_T_F16	thTransform;
	frac16_t 					Theta_el;

    frac16_t					w_el_Req_Frm;
    frac16_t 					w_el_Req_Cmd;
    frac16_t 					w_el_Req;
    frac16_t 					w_el_Req_Ramp;
    GFLIB_RAMP_T_F32			Ramp_speed;
    frac16_t 					w_el_err;
	frac16_t 					w_el;

    GFLIB_CTRL_PI_P_AW_T_A32 	PI_w;
    bool_t 						PI_w_StopInteg;

    bool_t						FW_OnOff;
	AMCLIB_CTRL_FLUX_WKNG_T_A32 FW;
	bool_t 						bStopIntegFlag;

    GFLIB_VECTORLIMIT_T_F16 	Vector_input;
    GFLIB_VECTORLIMIT_T_F16 	Vector_Result;
    frac16_t 					VectorMaxAmpl;

	GFLIB_CTRL_PI_P_AW_T_A32 	PI_d;
    bool_t 						PI_d_StopInteg;

    GFLIB_CTRL_PI_P_AW_T_A32 	PI_q;
    bool_t 						PI_q_StopInteg;

    GFLIB_CTRL_PI_P_AW_T_A32 	PI_Te_lim;
    bool_t 						PI_Te_lim_StopInteg;
    bool_t 						Torque_Limiter_OnOff;

	frac16_t 					DutyCycleLimit;

	frac16_t 					uDCbus;
	frac16_t 					iDCbus;

	GMCLIB_2COOR_DQ_T_F16		uDQReq;
	GMCLIB_2COOR_ALBE_T_F16		uAlBeReq;
	GMCLIB_2COOR_ALBE_T_F16		uAlBeReq_DCbus;

	GMCLIB_3COOR_T_F16 			PWM_ref;
	uint16_t 					SectorSVM;

}foc_t;



typedef enum
{
	VoltageControl			=0,
	CurrentControl			=1,
	SpeedControl			=2
}Control_mode_t;



typedef struct
{
	float	current_Scale;
	float	voltage_Scale;
	float	DCBvoltage_Scale;
	float	w_el_to_n_mech;
	float	w_el_s_to_n_mech_s;
	float	w_el_Scale;
	float	cTimer_TC_Scale;
	float	cTimer_time_Scale;
	float	current_PI_Scale;
	float	speed_PI_Scale;
	float	hall_PI_Scale;
	float	LowSpeedRamp_Scale;
	float	FastLoop_Ts_Scale;
	float	pp_max_Scale;
	float	Rs_max_Scale;
	float	Ke_max_Scale;
	float	Kt_max_Scale;
}FreeMasterScale_t;



typedef struct
{
    frac16_t  		u_dc_under;
    frac16_t  		u_dc_over;
    frac16_t  		i_Ph_over;
    frac16_t  		i_dc_over_sw;
    bool_t    		sw_OC_faults_OnOff;
	bool_t 			faultDetectiontEvent;
	uint32_t 		fault_cnt;
	bool_t      	switchFaultClear;
}faults_t;



typedef union
{
	uint16_t R;
    struct
    {
		uint16_t Over_iDCbus			:1;
		uint16_t Over_uDCbus			:1;
		uint16_t Under_uDCbus			:1;
		uint16_t Over_iPhA				:1;
		uint16_t Over_iPhB				:1;
		uint16_t Over_iPhC				:1;
		uint16_t Stall_Off				:1;
		uint16_t Over_iDCbus_SW			:1;
		uint16_t : 8;/* RESERVED */
    }B;
}temp_faults_t;



typedef union
{
	volatile uint16_t R;
    struct
    {
		volatile uint16_t Over_iDCbus			:1;
		volatile uint16_t Over_uDCbus			:1;
		volatile uint16_t Under_uDCbus			:1;
		volatile uint16_t Over_iPhA				:1;
		volatile uint16_t Over_iPhB				:1;
		volatile uint16_t Over_iPhC				:1;
		volatile uint16_t Stall_Off				:1;
		volatile uint16_t Over_iDCbus_SW		:1;
		uint16_t : 8;/* RESERVED */
    }B;
}perm_faults_t;



typedef enum {
    init            = 0,
    ready           = 1,
    calib           = 2,
    motor_identify  = 3,
    run             = 4,
    fault           = 5
}AppStates_t;



typedef struct
{
	AppStates_t 				AppState;			// state machine control
	bool_t						switchAppOnOff;		// application On/Off
	uint8_t						motor_ID;			// motor ID
	motor_param_t				motor_param;		// motor parameters
	mcdrv_eflexPwm_t			eflexPwm;			// FOC to eflexPwm
	mcdrv_adc_t 				mcdrv_adc;			// ADC to FOC driver
	FreeMasterScale_t			FreeMasterScale;	// FreeMaster Scales
	faults_t					faults;				// faults
	temp_faults_t				temp_faults;		// faults indication
	perm_faults_t				perm_faults;		// faults indication remaining until fault clear
	foc_t 						foc;				// field-oriented control
	Control_mode_t				Control_mode;		// control modes: voltage/current/speed
	Hall_t 						Hall;				// Hall Sensor for FOC
	param_detect_t				param_detect;		// detection of motor parameters
	param_set_t 				param_set;			// adjustment of control parameters

}mc_t;

extern mc_t M1;
extern mc_t M2;

typedef void (*pfcn_void)(mc_t *ptr);

extern pfcn_void MC_State_Machine_SLOW[];
extern pfcn_void MC_State_Machine_FAST[];

void Init_M1_Motor_Params(mc_t *ptr);
void Init_M2_Motor_Params(mc_t *ptr);
bool_t FaultDetection(mc_t *ptr);
#if PARAMETERS_DETECTION
void Parameters_Detection(mc_t *ptr);
#endif
#if PARAMETERS_TUNING
void Parameters_Tuning(mc_t *ptr);
#endif

#endif /* _MOTOR_CONTROL_H_ */
