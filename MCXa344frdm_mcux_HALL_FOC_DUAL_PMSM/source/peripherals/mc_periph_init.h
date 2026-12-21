/*
 * Copyright 2026 NXP
 * All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef _MC_PERIPH_INIT_H_
#define _MC_PERIPH_INIT_H_

#include "clock_config.h"
#include "peripherals.h"
#include "pin_mux.h"
#include "fsl_clock.h"
#include "fsl_spc.h"
#include "fsl_device_registers.h"
#include "fsl_port.h"
#include "fsl_gpio.h"
#include "fsl_lpadc.h"
#include "fsl_opamp.h"
#include "fsl_inputmux.h"
#include "fsl_ctimer.h"
#include "fsl_lpcmp.h"
#include "appconfig_M1.h"
#include "appconfig_M2.h"
#include "ADC_get.h"
#include "amclib.h"

/******************************************************************************
 * Clocks
 ******************************************************************************/
typedef struct _clock_setup
{
    uint32_t ui32FastPeripheralClock;
    uint32_t ui32CpuFrequency;
    uint32_t ui32BusClock;
    uint32_t ui32SysPllClock;
    uint16_t ui16PwmFreq;
    uint16_t ui16PwmModulo;
    uint16_t ui16PwmDeadTime;
} clock_setup_t;

extern clock_setup_t g_sClockSetup;

/******************************************************************************
 * Timing
 ******************************************************************************/
#define PWM_FREQ 		        (24000)/* PWM frequency */
#define FOC_FREQ_VS_PWM_FREQ 	(2)/* FOC calculation is called every n-th PWM reload */
#define TRIGGER_PRIOR_RELOAD	(1)/* should be set to 1 if FOC_FREQ_VS_PWM_FREQ>1, enables trigger prior the reload */
#define ADDITIONAL_DELAY		(0U)/* arbitrary delay in nanoseconds, applies only if FOC_FREQ_VS_PWM_FREQ > 1 */
#define PWM_DEADTIME 		    (600)/* Output PWM deadtime value in nanoseconds */
#define FAST_VS_SLOW 		    (10)/* Ratio between fast-loop and slow-loop */
#define FAST_LOOP_FREQ       	(PWM_FREQ / FOC_FREQ_VS_PWM_FREQ)/* Fast loop frequency in Hz */
#define FAST_LOOP_TS 			((float_t)1.0 / (float_t)FAST_LOOP_FREQ)/* Fast loop period in seconds */
#define SLOW_LOOP_FREQ       	(FAST_LOOP_FREQ / FAST_VS_SLOW)/* Slow loop frequency in Hz */
#define SLOW_LOOP_TS       		(FAST_LOOP_TS*FAST_VS_SLOW)/* Slow loop period in seconds */

/* ADC delay
 * applies only if FOC_FREQ_VS_PWM_FREQ > 1
 *
 * ADC delay[s] = (2^ADC_TDLY)*(1/AdcClkFreq[Hz])
 *
 * ADC_TDLY >= ceil(log2(AdcClkFreq[Hz] * ((PWM_DEADTIME[s]/2)+ADDITIONAL_DELAY[s]) ))
 *
 */
#define ADC_DELAY_TICKS	((uint16_t)(((CLOCK_GetAdcClkFreq(0)/1000000U) * ((PWM_DEADTIME/2U)+ADDITIONAL_DELAY)) / 1000U))
#define ADC_TDLY_RAW 	MLIB_Log2_U16(ADC_DELAY_TICKS)
#define ADC_TDLY 		(ADC_TDLY_RAW + (((1U << ADC_TDLY_RAW) < ADC_DELAY_TICKS) ? 1U : 0U))

/* offset for ADC trigger in eFlexPWM VALx register
 * applies only if FOC_FREQ_VS_PWM_FREQ != 1
 *
 * PWM_VAL_ADC_TRIG_OFFSET = round((2^ADC_TDLY) - (AdcClkFreq[Hz] * (PWM_DEADTIME[s]/2)))
 *
 */
#define PWM_VAL_ADC_TRIG_OFFSET	((1<<ADC_TDLY)-ADC_DELAY_TICKS)

/******************************************************************************
 * ADC channels
 ******************************************************************************/
// M1
#define M1_CUR_A_CHANNEL_NUMBER  		7U//  ADC0 A7
#define M1_CUR_B_CHANNEL_NUMBER  		8U//  ADC1 A8
#define M1_CUR_C_CHANNEL_NUMBER  		21U// ADC1 A21
#define M1_CUR_DCB_CHANNEL_NUMBER  		1U//  ADC0 A1
#define M1_VOLT_DCB_CHANNEL_NUMBER 		20U// ADC0 A20
#define M1_FREE_CHANNEL_NUMBER 			2U//  ADC0 A2
// M2
#define M2_CUR_A_CHANNEL_NUMBER  		22U// ADC0 A22
#define M2_CUR_B_CHANNEL_NUMBER  		12U// ADC1 A12
#define M2_CUR_C_CHANNEL_NUMBER  		1U//  ADC1 A1
#define M2_CUR_DCB_CHANNEL_NUMBER  		21U// ADC0 A21
#define M2_VOLT_DCB_CHANNEL_NUMBER 		19U// ADC0 A19
#define M2_FREE_CHANNEL_NUMBER 			2U//  ADC1 A2

#define PARAMETERS_DETECTION 	1
#define PARAMETERS_TUNING		1

void MCDRV_Init(void);
void reset_peripherals(void);

#endif /* _MC_PERIPH_INIT_H_  */
