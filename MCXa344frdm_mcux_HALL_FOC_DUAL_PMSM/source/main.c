/*
 * Copyright 2016-2026 NXP
 * All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "mc_periph_init.h"
#include "motor_control.h"

/* Hall-FOC 3-shunt dual-motor
 *
 * version 0.0.1
 *
 * MCXa344
 *
 * MCUXpresso IDE v25.6.136
 * SDK 26.03.00
 * MCUXpresso Config Tools 26.09: clocks init, pins init, uart with FreeMaster, AOi Halls to cTimer, AOi ADC trig out for debug
 * other peripherals are initialized in mc_periph_init.c
 * whole project is in fractional arithmetics except the motor parameters estimation
 *
 * HW switch in appconfig.h:
 * NXP Low-Voltage inverter (FRDM-MC-LVPMSM)
 * NXP High-Current Low-Voltage inverter (HCLV)
*/



int main(void){

    uint32_t ui32PrimaskReg;

    /* Disable all interrupts before peripherals are initialized */
    ui32PrimaskReg = DisableGlobalIRQ();

    /* peripherals initialization */
    reset_peripherals();
    BOARD_InitBootClocks();
    BOARD_InitBootPins();
    BOARD_InitBootPeripherals();
    MCDRV_Init();

    /* ADC base address */
    ADC_get.pAdc0Base = ADC0;
    ADC_get.pAdc1Base = ADC1;

    /* eFlexPWM base address */
    M1.eflexPwm.pPwmBaseAddress = FLEXPWM0;
    M1.eflexPwm.PhASubNum = 0U; /* PWMA phase A sub-module number */
    M1.eflexPwm.PhBSubNum = 1U; /* PWMA phase B sub-module number */
    M1.eflexPwm.PhCSubNum = 2U; /* PWMA phase C sub-module number */
    M2.eflexPwm.pPwmBaseAddress = FLEXPWM1;
    M2.eflexPwm.PhASubNum = 0U; /* PWMA phase A sub-module number */
    M2.eflexPwm.PhBSubNum = 1U; /* PWMA phase B sub-module number */
    M2.eflexPwm.PhCSubNum = 2U; /* PWMA phase C sub-module number */

    /* Start eFlexPWM counter */
    M1.eflexPwm.pPwmBaseAddress->MCTRL = (M1.eflexPwm.pPwmBaseAddress->MCTRL & ~PWM_MCTRL_RUN_MASK) | PWM_MCTRL_RUN(0xF);
    M2.eflexPwm.pPwmBaseAddress->MCTRL = (M2.eflexPwm.pPwmBaseAddress->MCTRL & ~PWM_MCTRL_RUN_MASK) | PWM_MCTRL_RUN(0xF);

	/* Disable PWM outputs */
    MCDRV_eFlexPwmOutDis(&M1.eflexPwm);
    MCDRV_eFlexPwmOutDis(&M2.eflexPwm);

	/* Clear CMP fault flag */
    M1.eflexPwm.pPwmBaseAddress->FSTS = (M1.eflexPwm.pPwmBaseAddress->FSTS & ~PWM_FSTS_FFLAG_MASK) | PWM_FSTS_FFLAG(0xF);
    M2.eflexPwm.pPwmBaseAddress->FSTS = (M2.eflexPwm.pPwmBaseAddress->FSTS & ~PWM_FSTS_FFLAG_MASK) | PWM_FSTS_FFLAG(0xF);

    /* motor ID for individual setting of each motor (do not change!) */
	M1.motor_ID = 1;
	M2.motor_ID = 2;

	/* Application starts from init state */
	M1.AppState = init;
	M2.AppState = init;

	/* control states */
    M1.switchAppOnOff = false;
    M2.switchAppOnOff = false;

	/* LED Off */
	BOARD_INITPINS_RED_LED_GPIO->PSOR   = BOARD_INITPINS_RED_LED_PIN_MASK;// RED LED
	BOARD_INITPINS_GREEN_LED_GPIO->PSOR = BOARD_INITPINS_GREEN_LED_PIN_MASK;// GREEN LED
	BOARD_INITPINS_BLUE_LED_GPIO->PSOR  = BOARD_INITPINS_BLUE_LED_PIN_MASK;// BLUE LED

	/* init parameters variables based on appconfig.h */
	Init_M1_Motor_Params(&M1);
	Init_M2_Motor_Params(&M2);

#if PARAMETERS_TUNING
    // set Control Loops in RunTime
    //////////////////////////////////////////////////////////////////////////////////////////
    // speed PI
	M1.param_set.set_w_PI	 	= false;
	M1.param_set.f_w_PI 		= M1_F_SPEED_PI;
	M1.param_set.f_fw_LPF		= M1_F_FW_LPF;
    // current PI
	M1.param_set.set_i_PI		= false;
	M1.param_set.f_i_PI 		= M1_F_CURRENT_PI;
    // set Halls
	M1.param_set.set_Halls		= false;
	M1.param_set.f_Hall_PLL		= M1_F_HALL_PLL_PI;
	M1.param_set.f_Hall_w_LPF	= M1_F_HALL_SPEED_LPF;
	M1.param_set.f_Hall_Th_LPF	= M1_F_HALL_TH_LPF;
    //////////////////////////////////////////////////////////////////////////////////////////
    // speed PI
	M2.param_set.set_w_PI	 	= false;
	M2.param_set.f_w_PI 		= M2_F_SPEED_PI;
	M2.param_set.f_fw_LPF		= M2_F_FW_LPF;
    // current PI
	M2.param_set.set_i_PI		= false;
	M2.param_set.f_i_PI 		= M2_F_CURRENT_PI;
    // set Halls
	M2.param_set.set_Halls		= false;
	M2.param_set.f_Hall_PLL		= M2_F_HALL_PLL_PI;
	M2.param_set.f_Hall_w_LPF	= M2_F_HALL_SPEED_LPF;
	M2.param_set.f_Hall_Th_LPF	= M2_F_HALL_TH_LPF;
    //////////////////////////////////////////////////////////////////////////////////////////
#endif

	/* Enable interrupts */
	EnableGlobalIRQ(ui32PrimaskReg);

    while(1)
    {

#if PARAMETERS_TUNING
	// Runtime Motor-Tuning
	Parameters_Tuning(&M1);
	Parameters_Tuning(&M2);
#endif

        /* FreeMASTER Polling function */
        FMSTR_Poll();
    }
}



void CTIMER1_IRQHandler(void)
{
	Hall_cTimer_Capture(&M1.Hall, CTIMER1);

	if(M1.switchAppOnOff==0)
	{
		M1.Hall.w_el 					= 0;
		M1.Hall.LPF_w_el.f16FltBfrX[0] 	= 0;
		M1.Hall.LPF_w_el.f32FltBfrY[0] 	= 0;
		M1.Hall.w_el_Filt 				= 0;
		M1.Hall.integ.f32IAccK_1 		= 0;
		M1.Hall.integ.f16InValK_1 		= 0;
		M1.Hall.Theta_el 				= 0;
#if HALL_PLL
		M1.Hall.PI_PLL.f32IAccK_1		= 0;
		M1.Hall.PI_PLL.f16InErrK_1		= 0;
		M1.Hall.integ_PLL.f32IAccK_1 	= 0;
		M1.Hall.integ_PLL.f16InValK_1 	= 0;
#endif
		M1.Hall.Theta_el_PLL 			= 0;
		M1.Hall.edge_count 				= 0;
	}
    /* Clear the Capture interrupt flag */
	CTIMER1->IR |= CTIMER_IR_CR0INT_MASK;
	CTIMER1->IR |= CTIMER_IR_CR1INT_MASK;
	CTIMER1->IR |= CTIMER_IR_CR2INT_MASK;
}



void CTIMER2_IRQHandler(void)
{
	Hall_cTimer_Capture(&M2.Hall, CTIMER2);

	if(M2.switchAppOnOff==0)
	{
		M2.Hall.w_el 					= 0;
		M2.Hall.LPF_w_el.f16FltBfrX[0] 	= 0;
		M2.Hall.LPF_w_el.f32FltBfrY[0] 	= 0;
		M2.Hall.w_el_Filt 				= 0;
		M2.Hall.integ.f32IAccK_1 		= 0;
		M2.Hall.integ.f16InValK_1 		= 0;
		M2.Hall.Theta_el 				= 0;
#if HALL_PLL
		M2.Hall.PI_PLL.f32IAccK_1		= 0;
		M2.Hall.PI_PLL.f16InErrK_1		= 0;
		M2.Hall.integ_PLL.f32IAccK_1 	= 0;
		M2.Hall.integ_PLL.f16InValK_1 	= 0;
#endif
		M2.Hall.Theta_el_PLL 			= 0;
		M2.Hall.edge_count 				= 0;
	}
    /* Clear the Capture interrupt flag */
	CTIMER2->IR |= CTIMER_IR_CR0INT_MASK;
	CTIMER2->IR |= CTIMER_IR_CR1INT_MASK;
	CTIMER2->IR |= CTIMER_IR_CR2INT_MASK;
}



void CTIMER0_IRQHandler(void)
{
	// Motor-1 Hall FeedBack
	Hall_Slow_Loop(&M1.Hall, &M1.foc.w_el_Req_Ramp, CTIMER1);
	// Motor-2 Hall FeedBack
	Hall_Slow_Loop(&M2.Hall, &M2.foc.w_el_Req_Ramp, CTIMER2);

	// Slow-Loop State-Machine
	MC_State_Machine_SLOW[M1.AppState](&M1);
	MC_State_Machine_SLOW[M2.AppState](&M2);

    /* Clear the match interrupt flag. */
    CTIMER0->IR |= CTIMER_IR_MR0INT_MASK;
    /* empty instructions for correct interrupt flag clearing */
    __DSB();
    __ISB();
}



void ADC0_IRQHandler(void)
{
	// pin for execution time measurement
	BOARD_INITPINS_M1_EXECUTION_TIME_GPIO->PSOR = BOARD_INITPINS_M1_EXECUTION_TIME_PIN_MASK;

	bool_t M1_Fault_Status;

	// read ADCs FIFOs
	ADC_Get_M1(&ADC_get);

	// Mux ADC0 to variables
	M1.mcdrv_adc.iABC_raw.f16A 	= ADC_get.result_adc0_cmd_1;
	M1.mcdrv_adc.iDcBus_raw 	= ADC_get.result_adc0_cmd_2;
	M1.mcdrv_adc.uDcBus 		= ADC_get.result_adc0_cmd_3;
	// Mux ADC1 to variables
	M1.mcdrv_adc.iABC_raw.f16B 	= ADC_get.result_adc1_cmd_1;
	M1.mcdrv_adc.iABC_raw.f16C 	= ADC_get.result_adc1_cmd_2;

	// Get Motor-1 ADC for FOC
	M1.mcdrv_adc.SectorSVM = M1.foc.SectorSVM;
	MCDRV_PhaseCurr_3shunt_DcBus_Get(&M1.mcdrv_adc);
	M1.foc.i_phase.f16A = M1.mcdrv_adc.iABC.f16A;
	M1.foc.i_phase.f16B = M1.mcdrv_adc.iABC.f16B;
	M1.foc.i_phase.f16C = M1.mcdrv_adc.iABC.f16C;
	M1.foc.iDCbus 		= M1.mcdrv_adc.iDcBus_filt;
	M1.foc.uDCbus 		= M1.mcdrv_adc.uDcBus_filt;

	// Motor-1 Hall FeedBack
    Hall_Fast_Loop(&M1.Hall);

	// Motor-1 Fast-Loop State-Machine
    MC_State_Machine_FAST[M1.AppState](&M1);

    /* Fault Detection */
    M1_Fault_Status = FaultDetection(&M1);
    if(M1_Fault_Status)
    {
    	M1.AppState = fault;
    }

    /* Call FreeMASTER recorder */
    FMSTR_Recorder(0);

    // pin for execution time measurement
    BOARD_INITPINS_M1_EXECUTION_TIME_GPIO->PCOR = BOARD_INITPINS_M1_EXECUTION_TIME_PIN_MASK;

    /* Clear the TCOMP INT flag */
    ADC0->STAT |= ADC_STAT_TCOMP_INT_MASK;
    /* empty instructions for correct interrupt flag clearing */
    __DSB();
    __ISB();
}



void ADC1_IRQHandler(void)
{
	// pin for execution time measurement
	BOARD_INITPINS_M2_EXECUTION_TIME_GPIO->PSOR = BOARD_INITPINS_M2_EXECUTION_TIME_PIN_MASK;

	bool_t M2_Fault_Status;

	// read ADCs FIFOs
	ADC_Get_M2(&ADC_get);

	// Mux ADC0 to variables
	M2.mcdrv_adc.iABC_raw.f16A 	= ADC_get.result_adc0_cmd_5;
	M2.mcdrv_adc.iDcBus_raw 	= ADC_get.result_adc0_cmd_6;
	M2.mcdrv_adc.uDcBus 		= ADC_get.result_adc0_cmd_7;
	// Mux ADC1 to variables
	M2.mcdrv_adc.iABC_raw.f16B 	= ADC_get.result_adc1_cmd_3;
	M2.mcdrv_adc.iABC_raw.f16C 	= ADC_get.result_adc1_cmd_4;

	// Get Motor-2 ADC for FOC
	M2.mcdrv_adc.SectorSVM = M2.foc.SectorSVM;
	MCDRV_PhaseCurr_3shunt_DcBus_Get(&M2.mcdrv_adc);
	M2.foc.i_phase.f16A = M2.mcdrv_adc.iABC.f16A;
	M2.foc.i_phase.f16B = M2.mcdrv_adc.iABC.f16B;
	M2.foc.i_phase.f16C = M2.mcdrv_adc.iABC.f16C;
	M2.foc.iDCbus 		= M2.mcdrv_adc.iDcBus_filt;
	M2.foc.uDCbus 		= M2.mcdrv_adc.uDcBus_filt;

	// Motor-2 Hall FeedBack
    Hall_Fast_Loop(&M2.Hall);

	// Motor-2 Fast-Loop State-Machine
    MC_State_Machine_FAST[M2.AppState](&M2);

    /* Fault Detection */
    M2_Fault_Status = FaultDetection(&M2);
    if(M2_Fault_Status)
    {
    	M2.AppState = fault;
    }

    // pin for execution time measurement
    BOARD_INITPINS_M2_EXECUTION_TIME_GPIO->PCOR = BOARD_INITPINS_M2_EXECUTION_TIME_PIN_MASK;

    /* Clear the TCOMP INT flag */
    ADC1->STAT |= ADC_STAT_TCOMP_INT_MASK;
    /* empty instructions for correct interrupt flag clearing */
    __DSB();
    __ISB();
}


