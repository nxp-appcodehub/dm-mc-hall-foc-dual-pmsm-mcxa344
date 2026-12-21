/*
 * Copyright 2026 NXP
 *
 * NXP Proprietary. This software is owned or controlled by NXP and may
 * only be used strictly in accordance with the applicable license terms.
 * By expressly accepting such terms or by downloading, installing,
 * activating and/or otherwise using the software, you are agreeing that
 * you have read, and that you agree to comply with and are bound by,
 * such license terms. If you do not agree to be bound by the applicable
 * license terms, then you may not retain, install, activate or otherwise
 * use the software.
 */
#ifndef _PERIPH_GET_IN_H_
#define _PERIPH_GET_IN_H_

#include "amclib.h"
#include "fsl_ctimer.h"

#define HALL_CALIB	1
#define HALL_PLL	1

typedef struct
{
	int32_t 		edge_count;
	int32_t			number_of_stall_edges;
	int32_t			time_cnt;
	int32_t			time_cnt_Max;
	int32_t			time_cnt_Max_off;
	frac16_t		Theta_shift;
	bool_t 			Stall_Event;
	bool_t			Stall_Event_off;

}Stall_t;

typedef struct
{
	bool_t						Hall_Calibration_OnOff;
#if HALL_CALIB
	int32_t						time_cnt;
	int32_t						time_cnt_Max;
	int32_t						time_cnt_read;
	uint16_t					vector;
    uint16_t 					sector_array[6];
    uint16_t					same_combinations;
	bool_t						check_result;
	uint16_t					round_number;
	frac16_t 					Theta_el;
	GMCLIB_2COOR_SINCOS_T_F16	thTransform;
	GMCLIB_2COOR_DQ_T_F16		uDQReq;
	GMCLIB_2COOR_ALBE_T_F16		uAlBeReq;
	frac16_t  					Rs;
	frac16_t  					OhmScale;
	uint16_t  					OhmScaleShift;
	frac16_t  					id_Max;
	bool_t						Hall_Calibration_Done;
#endif
}hall_calib_t;

typedef struct
{
    GPIO_Type 					*pHall_A_gpio;// input - GPIO base Hall A
    GPIO_Type 					*pHall_B_gpio;// input - GPIO base Hall B
    GPIO_Type 					*pHall_C_gpio;// input - GPIO base Hall C
    uint8_t 					Hall_A_pin;// input - GPIO pin Hall A
    uint8_t 					Hall_B_pin;// input - GPIO pin Hall B
    uint8_t 					Hall_C_pin;// input - GPIO pin Hall C

    int32_t 					InA;
    int32_t 					InB;
    int32_t 					InC;
    int32_t 					InABC;
    uint16_t 					sector;// output - actual sector determined from Hall sensors
    uint16_t 					sector_old;
    uint16_t 					sector_array[6];

    int32_t 					Direction;// output - determined direction of rotation
    uint32_t 					TC_actual;
    uint32_t 					TC_old;
    uint32_t 					TC_delta;
    uint32_t 					TC_delta_Req;
    uint32_t 					SL_TC_delta;
    frac32_t 					Time;// output - time between consecutive edges
    frac32_t 					Distance;
	bool_t						speed_predict_OnOff;// input - speed prediction On/Off
    frac16_t 					w_el;// output - estimated rotor speed in electrical rad/s
	frac16_t                    w_el_Filt;// output - estimated rotor speed in electrical rad/s filtered
    GDFLIB_FILTER_IIR1_T_F32    LPF_w_el;
	frac16_t 					w_el_Req_Ramp;// input - required speed in electrical rad/s
    frac16_t 					position_P_array[6];
    frac16_t 					position_N_array[6];
    frac16_t 					Position;
	GFLIB_INTEGRATOR_T_A32     	integ;
    frac16_t 					dx_dt;
	frac16_t 					Theta_el;// output - interpolated rotor position in electrical rad
    frac16_t 					Theta_shift;// input - arbitrary position shift in PLL for Theta_el_PLL
    frac16_t 					Theta_shifted;
    frac16_t 					Theta_el_PLL;// output - estimated rotor position in electrical rad
#if HALL_PLL
	GMCLIB_2COOR_SINCOS_T_F16	SinCos_Theta_el;
    frac16_t 					ThetaErr;
    frac16_t 					w_el_PLL;
    GMCLIB_2COOR_SINCOS_T_F16	SinCos_Theta_el_PLL;
    frac16_t 					Xi_factor;
    GFLIB_CTRL_PI_P_AW_T_A32   	PI_PLL;
    bool_t                     	PI_PLL_StopInteg;
    GFLIB_INTEGRATOR_T_A32     	integ_PLL;
#endif
    frac16_t 					StartUp_Shift;// input - arbitrary startup position shift
    frac16_t 					StartUp_Position_P;// output - six-step position for positive direction
    GDFLIB_FILTER_IIR1_T_F32    LPF_StartUp_Position_P;
    frac16_t 					StartUp_Position_P_avg;// output - six-step position for positive direction (smooth transient)
    frac16_t 					StartUp_Position_N;// output - six-step position for negative direction
    GDFLIB_FILTER_IIR1_T_F32    LPF_StartUp_Position_N;
    frac16_t 					StartUp_Position_N_avg;// output - six-step position for negative direction (smooth transient)
    bool_t                     	Position_AVG_OnOff;// auxiliary variable not used in the Hall driver

    uint32_t					edge_count;
    uint32_t					number_of_startup_edges;// input - the edge_count counter counts up to this value

    frac16_t                    w_el_sector_adc_read;// input - the sector is obtained only from timer ISR above this speed limit

	hall_calib_t				hall_calib;
	Stall_t						Stall;

}Hall_t;

extern int32_t sector_array[6];
extern frac16_t position_P_array[6];
extern frac16_t position_N_array[6];
extern frac16_t startUp_position_P_array[6];
extern frac16_t startUp_position_N_array[6];

// hall stall-detection should be called from the fast ISR prior the control algorithm
bool_t Hall_Stall_Detection(Hall_t *pHall);

#if HALL_CALIB
// hall calibration should be called from the fast ISR, when new motor is connected or motor-phases/halls are reordered
bool_t Hall_Calibration(Hall_t *pHall);
#endif

// hall cTimer capture should be called from cTimer ISR
// the second input is pointer to cTimer base
bool_t Hall_cTimer_Capture(Hall_t *pHall, CTIMER_Type *pTimer);

// hall fast-loop should be called from the fast ISR prior the control algorithm
bool_t Hall_Fast_Loop(Hall_t *pHall);

// hall slow-loop should be called from the slow control loop prior the speed controller
// the second input is required speed, the third input is pointer to cTimer base
bool_t Hall_Slow_Loop(Hall_t *pHall, frac16_t *p_w_el_Req, CTIMER_Type *pTimer);

#endif /* _PERIPH_GET_IN_H_  */
