/*
 * Copyright 2026 NXP
 * All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef _APPCONFIG_M2_H_
#define _APPCONFIG_M2_H_



#define M2_HW_HCLV	0

#if(M2_HW_HCLV == 1)
// HCLV rev.3 interposer needs change of zero resistances:
// DNP R67 (default) - conflict to PWM
// DNP R66 (default) - conflict to PWM
// DNP R44 (default) - conflict to uart
// DNP R45 (default) - conflict to iC
// DNP R53 - conflict to iA
// DNP R30, R31, R32, R34
// populate R33 - p1_13 hall_A trigIn_3
// populate R35 - p3_31 hall_B trigIn_10
// populate R36 - p4_7  hall_C trigIn_5
#endif

// Motor Parameters - Linix 45ZWN24-40
//////////////////////////////////////
// phase A (white)
// phase B (blue)
// phase C (green)
//////////////////////////////////////
// Hall A (white)
// Hall B (blue)
// Hall C (green)
//////////////////////////////////////
#define M2_MOTOR_PP 	(2)								// number of pole-pairs
#define M2_MOTOR_Rs 	(0.47)							// Ohm
#define M2_MOTOR_Ld 	(0.000385)						// H
#define M2_MOTOR_Lq 	(0.00043)						// H
#define M2_MOTOR_Ke 	(0.0152)						// Vs/rad
#define M2_MOTOR_Kt		(1.5F*M2_MOTOR_PP*M2_MOTOR_Ke)	// Nm/A
#define M2_MOTOR_J  	(0.00001)						// kg*m^2

// scaled motor parameters
#define M2_PP_MAX			(M2_MOTOR_PP)
#define M2_RS_MAX			(M2_MOTOR_Rs*2)
#define M2_KE_MAX			(M2_MOTOR_Ke*2)
#define M2_KT_MAX			(1.5F * M2_MOTOR_PP * M2_KE_MAX)
#define M2_PP_SCALED 		(M2_MOTOR_PP / M2_PP_MAX)
#define M2_RS_SCALED 		(M2_MOTOR_Rs / M2_RS_MAX)
#define M2_KE_SCALED 		(M2_MOTOR_Ke / M2_KE_MAX)
#define M2_KT_SCALED 		(M2_MOTOR_Kt / M2_KT_MAX)
#define M2_PI_L_SHIFT_IN	((uint16_t)(1/(M2_MOTOR_Lq*32.0F)))
#define M2_PI_L_SHIFT 		((uint16_t)MLIB_Log2_U16(M2_PI_L_SHIFT_IN))// inductance shift for current PI
#define M2_PI_J_SHIFT_IN	((uint16_t)((M2_MOTOR_Kt / (M2_KT_MAX * M2_MOTOR_J)) / 16.0F))
#define M2_PI_J_SHIFT 		((uint16_t)MLIB_Log2_U16(M2_PI_J_SHIFT_IN))// inertia shift for speed PI

// el. scales
#if(M2_HW_HCLV == 1)
#define M2_I_MAX 					(206.25F)// Amps
#define M2_U_DCB_MAX 				(39.3F)// Volts
#endif
#if(M2_HW_HCLV == 0)
#define M2_I_MAX 					(8.25F)// Amps
#define M2_U_DCB_MAX 				(60.8F)// Volts
#endif
#define M2_M_INDEX 					(1.154F)// SVM with 3. harmonic (SVM_std) = 2/sqrt(3)
#define M2_U_MAX 					(M2_U_DCB_MAX*(M2_M_INDEX/2.0F))
// Duty-Cycle limit 1.0 = 100 %
#define M2_FOC_DUTY_CYCLE_LIMIT 	FRAC16(1.0);

// speed scales
#define M2_N_MECH_MAX 				(32768.0F)// max. speed in mechanical rpm (32768.0F max. of frac16)
#define M2_W_EL_S_TO_N_MECH_S		(M2_N_MECH_MAX/SLOW_LOOP_TS)
#define M2_N_MECH_TO_W_EL			((2*FLOAT_PI*M2_MOTOR_PP)/60)
#define M2_W_EL_MAX					(M2_N_MECH_MAX*M2_N_MECH_TO_W_EL)// 2*pi*N_MECH_MAX*MOTOR_PP / 60

// cTimer scales
#define M2_CTIMER_TC_MAX 			(4294967295)// maximum of 32-bit counter register
#define M2_CTIMER_f 				CLOCK_GetCTimerClkFreq(2)// Ctimer clock frequency
#define M2_CTIMER_TIME_MAX 			(M2_CTIMER_TC_MAX/M2_CTIMER_f)// maximal time at maximum of counter register

// PI scales
#define M2_I_PI 					(M2_I_MAX/M2_U_MAX)
#define M2_W_PI 					(M2_W_EL_MAX/M2_I_MAX)
#define M2_PLL_PI 					(FLOAT_PI/M2_W_EL_MAX)

// Fault
#define M2_U_DCB_UNDER     			FRAC16(8.0/M2_U_DCB_MAX)// set in Volts
#define M2_U_DCB_OVER     	 		FRAC16(30.0/M2_U_DCB_MAX)// set in Volts
#define M2_I_PH_OVER       			FRAC16(5.0/M2_I_MAX)// set in Amps
#define M2_I_DCB_OVER_SW      		FRAC16(6.0/M2_I_MAX)// set in Amps
#if(M2_HW_HCLV == 1)
#define M2_I_DCB_OVER      			(12.0F)// set in Amps
#endif
#if(M2_HW_HCLV == 0)
#define M2_I_DCB_OVER      			(6.0F)// set in Amps
#endif
#define M2_I_DCB_OVER_DAC     		(uint8_t)(((M2_I_DCB_OVER/(M2_I_MAX*2))*256)+128)
#define M2_SW_OC_FAULTS	 			1// SW faults on/off

// low speed limit equal to stall
#define M2_W_EL_MIN					FRAC16((10*M2_N_MECH_TO_W_EL)/M2_W_EL_MAX)// set value in rpm
// minimal required speed at the startup
#define M2_W_EL_REQ_STARTUP 		FRAC16((100*M2_N_MECH_TO_W_EL)/M2_W_EL_MAX)// set value in rpm
// speed limit for sector ADC read
#define M2_W_EL_SECTOR_ADC_READ 	FRAC16((10000*M2_N_MECH_TO_W_EL)/M2_W_EL_MAX)// set value in rpm
// transient limit
#define M2_W_EL_LOW_TO_HIGH 		FRAC16((500*M2_N_MECH_TO_W_EL)/M2_W_EL_MAX)// set value in rpm
#define M2_W_EL_HIGH_TO_LOW 		FRAC16((400*M2_N_MECH_TO_W_EL)/M2_W_EL_MAX)// set value in rpm
// speed switch hysteresis
#define M2_W_EL_HYSTERESIS 			FRAC16((50*M2_N_MECH_TO_W_EL)/M2_W_EL_MAX)// set value in rpm
// speed limit for field-weakening
#define M2_W_EL_FW_LIM 				FRAC16((2300*M2_N_MECH_TO_W_EL)/M2_W_EL_MAX)// set value in rpm

// setting of parameters tuning
#define M2_F_SPEED_PI	 			ACC32(0.5)// set in Hz
#define M2_F_FW_LPF	 				ACC32(300.0)// set in Hz
#define M2_F_CURRENT_PI	 			ACC32(50.0)// set in Hz
#define M2_F_HALL_PLL_PI	 		ACC32(100.0)// set in Hz
#define M2_F_HALL_SPEED_LPF	 		ACC32(30.0)// set in Hz
#define M2_F_HALL_TH_LPF	 		ACC32(300.0)// set in Hz

// Current Loop
#define M2_KP_ID     				ACC32(1.2092   *(M2_I_MAX/M2_U_MAX))
#define M2_KI_ID     				ACC32(0.121984 *(M2_I_MAX/M2_U_MAX))
#define M2_KP_IQ     				ACC32(1.35078  *(M2_I_MAX/M2_U_MAX))
#define M2_KI_IQ     				ACC32(0.121984 *(M2_I_MAX/M2_U_MAX))
// Current Loop - Torque Limiter
#define M2_KP_TE_LIM     			ACC32(1.5)
#define M2_KI_TE_LIM     			ACC32(0.003)
// Speed Loop
#define M2_KP_W    					ACC32(0.00460195  *(M2_W_EL_MAX/M2_I_MAX))
#define M2_KI_W    					ACC32(0.000048205 *(M2_W_EL_MAX/M2_I_MAX))
#define M2_UPPER_LIM_W    			FRAC16(3.0/M2_I_MAX)// set in Amps
#define M2_LOWER_LIM_W    			FRAC16(-3.0/M2_I_MAX)// set in Amps
// Speed Ramp
#define M2_SPEED_RAMP_UP   			FRAC32(1000.0F/M2_W_EL_S_TO_N_MECH_S)// set in rpm/s
#define M2_SPEED_RAMP_DOWN 			FRAC32(1000.0F/M2_W_EL_S_TO_N_MECH_S)// set in rpm/s
// Field-Weakening
#define M2_KP_FW    				ACC32(0.5)
#define M2_KI_FW    				ACC32(0.005)
#define M2_UPPER_LIM_FW    			FRAC16(0.0/M2_I_MAX)
#define M2_LOWER_LIM_FW    			FRAC16(-2.0/M2_I_MAX)// maximal value of required negative id current set in Amps
#define M2_FW_LPF_B0 				FRAC32(0.439897 / 2.0);
#define M2_FW_LPF_B1 				FRAC32(0.439897 / 2.0);
#define M2_FW_LPF_A1 				FRAC32(0.120206 / 2.0);

// maximal required current for RL parameters estimation
#define M2_RL_ESTIM_I_REQ_MAX 		(3.0)// set in Amps

// Low-Speed
#define M2_LOW_SPEED_VQ_REQ			FRAC16(1.0/M2_U_MAX)// set in Volts
#define M2_LOW_SPEED_IQ_REQ			FRAC16(3.0/M2_I_MAX)// set in Amps
#define M2_LOW_SPEED_RAMP_SCALE 	(M2_I_MAX*FAST_LOOP_FREQ)// set M1_I_MAX or M1_U_MAX
#define M2_LOW_SPEED_RAMP_UP   		FRAC32(5.0F/M2_LOW_SPEED_RAMP_SCALE)// set in Amps/s or Volt/s based on M1_LOW_SPEED_RAMP_SCALE
#define M2_LOW_SPEED_RAMP_DOWN 		FRAC32(5.0F/M2_LOW_SPEED_RAMP_SCALE)// set in Amps/s or Volt/s based on M1_LOW_SPEED_RAMP_SCALE

// Stall Detection
#define M2_STALL_TIME_1 	 		(0.5/FAST_LOOP_TS)// set in seconds
#define M2_STALL_TIME_2 			(5.0/FAST_LOOP_TS)// set in seconds
#define M2_STALL_POSITION_ADVANCE 	FRAC16(30.0/180.0)// position advancing during the stall
#define M2_STALL_EDGES				3// number of stall edges
// Hall Processing
#define M2_HALL_DISTANCE			FRAC32((1.047197551)/(M2_W_EL_MAX*M2_CTIMER_TIME_MAX))// 60 * (pi/180)
// Speed Low-Pass Filter
#define M2_HALL_W_EL_LPF_B0 		FRAC32(0.00520651 /2)
#define M2_HALL_W_EL_LPF_B1 		FRAC32(0.00520651 /2)
#define M2_HALL_W_EL_LPF_A1 		FRAC32(0.989587 /2)
// speed-to-position integration
#define M2_HALL_INTEG_GAIN 			ACC32(FAST_LOOP_TS*(M2_W_EL_MAX/FLOAT_PI))
// position on the edge of Hall-sensor (positive direction)
#define M2_POSITION_P_ARRAY_0 		FRAC16(-30.0F/180.0F)
#define M2_POSITION_P_ARRAY_1 		FRAC16(30.0F/180.0F)
#define M2_POSITION_P_ARRAY_2 		FRAC16(90.0F/180.0F)
#define M2_POSITION_P_ARRAY_3 		FRAC16(150.0F/180.0F)
#define M2_POSITION_P_ARRAY_4 		FRAC16(-150.0F/180.0F)
#define M2_POSITION_P_ARRAY_5 		FRAC16(-90.0F/180.0F)
// position on the edge of Hall-sensor (negative direction)
#define M2_POSITION_N_ARRAY_0 		FRAC16(30.0F/180.0F)
#define M2_POSITION_N_ARRAY_1 		FRAC16(90.0F/180.0F)
#define M2_POSITION_N_ARRAY_2 		FRAC16(150.0F/180.0F)
#define M2_POSITION_N_ARRAY_3 		FRAC16(-150.0F/180.0F)
#define M2_POSITION_N_ARRAY_4 		FRAC16(-90.0F/180.0F)
#define M2_POSITION_N_ARRAY_5 		FRAC16(-30.0F/180.0F)
// Phase-Locked Loop PI controller
#define M2_HALL_PLL_ATTENUATION 	FRAC16(0.1F)
#define M2_HALL_PLL_KP_GAIN 		ACC32(628.333 *(FLOAT_PI/M2_W_EL_MAX))
#define M2_HALL_PLL_KI_GAIN 		ACC32(8.2     *(FLOAT_PI/M2_W_EL_MAX))
#define M2_HALL_PLL_INTEG_GAIN 		ACC32(FAST_LOOP_TS*(M2_W_EL_MAX/FLOAT_PI))
// Startup Position
#define M2_HALL_STARTUP_SHIFT		FRAC16(0.0F/180.0F)
#define M2_HALL_STARTUP_LPF_B0 		FRAC32(0.0497484 /2)
#define M2_HALL_STARTUP_LPF_B1 		FRAC32(0.0497484 /2)
#define M2_HALL_STARTUP_LPF_A1 		FRAC32(0.900503 /2)
// number of startup edges
#define M2_STARTUP_EDGES			18
// Hall Calibration
#define M2_OHM_RATIO				(M2_I_MAX * M2_RS_MAX / M2_U_MAX)
#define M2_OHM_SCALE_SHIFT_RAW 		MLIB_Log2_U16((uint16_t)M2_OHM_RATIO)
#define M2_OHM_SCALE_SHIFT 			(uint16_t)(M2_OHM_SCALE_SHIFT_RAW + (((1U << M2_OHM_SCALE_SHIFT_RAW) < M2_OHM_RATIO) ? 1U : 0U))
/* M2_OHM_SCALE_SHIFT must satisfy:
 * (M2_OHM_RATIO / 2^M2_OHM_SCALE_SHIFT) < 1
 */
#define M2_OHM_SCALE				FRAC16(M2_OHM_RATIO/(1U << M2_OHM_SCALE_SHIFT))
#define M2_HALL_CALIB_RS			FRAC16(M2_RS_SCALED)// motor stator resistance of one phase
#define M2_HALL_CALIB_ID_MAX		FRAC16(1.5/M2_I_MAX)// max id current for halls calibration set in Amps
#define M2_VECTOR_ACTIVE_TIME 	 	(2.0/FAST_LOOP_TS)// set in seconds
#define M2_VECTOR_READ_TIME 		(1.5/FAST_LOOP_TS)// set in seconds
// Hall sector assignment to halls combination
#define M2_HALL_COMBINATION_0		4
#define M2_HALL_COMBINATION_1		2
#define M2_HALL_COMBINATION_2		3
#define M2_HALL_COMBINATION_3		6
#define M2_HALL_COMBINATION_4		5
#define M2_HALL_COMBINATION_5		1



#endif /* _APPCONFIG_M2_H_ */
