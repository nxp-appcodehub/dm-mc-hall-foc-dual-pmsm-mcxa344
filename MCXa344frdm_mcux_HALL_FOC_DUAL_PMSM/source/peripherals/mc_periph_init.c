/*
 * Copyright 2026 NXP
 * All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "mc_periph_init.h"

static void Init_Clock(void);
static void Init_FlexPWM0(void);
static void Init_FlexPWM1(void);
static void Init_ADC(void);
static void Init_iOpAmp(void);
static void Init_Inputmux(void);
static void Init_CT0(void);
static void Init_CT1(void);
static void Init_CT2(void);
static void Init_CMP1(void);
static void Init_CMP2(void);

clock_setup_t g_sClockSetup;



#pragma GCC push_options
#pragma GCC optimize ("Os")
void reset_peripherals(void)
{
    RESET_PeripheralReset(kFLEXPWM0_RST_SHIFT_RSTn);
    RESET_PeripheralReset(kFLEXPWM1_RST_SHIFT_RSTn);
    RESET_PeripheralReset(kADC0_RST_SHIFT_RSTn);
    RESET_PeripheralReset(kADC1_RST_SHIFT_RSTn);
    RESET_PeripheralReset(kOPAMP0_RST_SHIFT_RSTn);
    RESET_PeripheralReset(kOPAMP1_RST_SHIFT_RSTn);
    RESET_PeripheralReset(kOPAMP2_RST_SHIFT_RSTn);
    RESET_PeripheralReset(kINPUTMUX0_RST_SHIFT_RSTn);
    RESET_PeripheralReset(kCTIMER0_RST_SHIFT_RSTn);
    RESET_PeripheralReset(kCTIMER1_RST_SHIFT_RSTn);
    RESET_PeripheralReset(kCTIMER2_RST_SHIFT_RSTn);
    RESET_PeripheralReset(kPORT0_RST_SHIFT_RSTn);
    RESET_PeripheralReset(kPORT1_RST_SHIFT_RSTn);
    RESET_PeripheralReset(kPORT2_RST_SHIFT_RSTn);
    RESET_PeripheralReset(kPORT3_RST_SHIFT_RSTn);
    RESET_PeripheralReset(kPORT4_RST_SHIFT_RSTn);
    RESET_PeripheralReset(kGPIO0_RST_SHIFT_RSTn);
    RESET_PeripheralReset(kGPIO1_RST_SHIFT_RSTn);
    RESET_PeripheralReset(kGPIO2_RST_SHIFT_RSTn);
    RESET_PeripheralReset(kGPIO3_RST_SHIFT_RSTn);
    RESET_PeripheralReset(kGPIO4_RST_SHIFT_RSTn);

    RESET_ReleasePeripheralReset(kFLEXPWM0_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kFLEXPWM1_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kADC0_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kADC1_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kOPAMP0_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kOPAMP1_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kOPAMP2_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kINPUTMUX0_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kCTIMER0_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kCTIMER1_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kCTIMER2_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kPORT0_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kPORT1_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kPORT2_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kPORT3_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kPORT4_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kGPIO0_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kGPIO1_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kGPIO2_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kGPIO3_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kGPIO4_RST_SHIFT_RSTn);

    CLOCK_EnableClock(kCLOCK_GatePORT0);
    CLOCK_EnableClock(kCLOCK_GatePORT1);
    CLOCK_EnableClock(kCLOCK_GatePORT2);
    CLOCK_EnableClock(kCLOCK_GatePORT3);
    CLOCK_EnableClock(kCLOCK_GatePORT4);

    CLOCK_EnableClock(kCLOCK_GateGPIO0);
    CLOCK_EnableClock(kCLOCK_GateGPIO1);
    CLOCK_EnableClock(kCLOCK_GateGPIO2);
    CLOCK_EnableClock(kCLOCK_GateGPIO3);
    CLOCK_EnableClock(kCLOCK_GateGPIO4);
}
#pragma GCC pop_options



#pragma GCC push_options
#pragma GCC optimize ("Os")
void MCDRV_Init(void)
{
    /* clocks init */
    Init_Clock();

    /* 6-channel PWM peripheral init */
    Init_FlexPWM0();

    /* 6-channel PWM peripheral init */
    Init_FlexPWM1();

    /* ADC init */
    Init_ADC();

    /* iOpAmp init */
    Init_iOpAmp();

    /* signal multiplexing init */
    Init_Inputmux();

    /* CTimer0 init */
    Init_CT0();

    /* CTimer1 init */
    Init_CT1();

    /* CTimer2 init */
    Init_CT2();

    /* Comparator CMP init */
    Init_CMP1();

    /* Comparator CMP init */
    Init_CMP2();
}



static void Init_Clock(void)
{
    /* Decreasing CPU load (setting is different as recommendation) */
    FMU0->FCTRL = FMU_FCTRL_RWSC(0x1);

    uint32_t ui32CyclesNumber = 0U;

    /* Calculate clock dependant variables for PMSM control algorithm */
    g_sClockSetup.ui32FastPeripheralClock = CLOCK_GetFreq(kCLOCK_MainClk);
    g_sClockSetup.ui32CpuFrequency = CLOCK_GetFreq(kCLOCK_CoreSysClk);

    /* Parameters for eFlexPWM */
    g_sClockSetup.ui16PwmFreq = PWM_FREQ;
    g_sClockSetup.ui16PwmModulo = (g_sClockSetup.ui32FastPeripheralClock) / g_sClockSetup.ui16PwmFreq;
    ui32CyclesNumber = ((PWM_DEADTIME * (g_sClockSetup.ui32FastPeripheralClock / 1000000U)) / 1000U);
    g_sClockSetup.ui16PwmDeadTime = ui32CyclesNumber;
}



static void Init_FlexPWM0(void)
{
    PWM_Type *PWMBase = (PWM_Type *)FLEXPWM0;

    CLOCK_EnableClock(kCLOCK_GateFLEXPWM0);

    // Enable Submodules 0 - 2 clocks
    SYSCON->PWM0SUBCTL |= SYSCON_PWM0SUBCTL_CLK0_EN_MASK |
                          SYSCON_PWM0SUBCTL_CLK1_EN_MASK |
                          SYSCON_PWM0SUBCTL_CLK2_EN_MASK;

    /* Compare Mode On (PWM edges are produced when the counter is equal to or greater than VAL*) */
    PWMBase->SM[0].CTRL |= PWM_CTRL_COMPMODE_MASK;
    PWMBase->SM[1].CTRL |= PWM_CTRL_COMPMODE_MASK;
    PWMBase->SM[2].CTRL |= PWM_CTRL_COMPMODE_MASK;

    /* Full cycle reload On */
    PWMBase->SM[0].CTRL |= PWM_CTRL_FULL_MASK;
    PWMBase->SM[1].CTRL |= PWM_CTRL_FULL_MASK;
    PWMBase->SM[2].CTRL |= PWM_CTRL_FULL_MASK;

    /* Master reload is generated every n opportunity */
    PWMBase->SM[0].CTRL = (PWMBase->SM[0].CTRL & ~PWM_CTRL_LDFQ_MASK) | PWM_CTRL_LDFQ(FOC_FREQ_VS_PWM_FREQ - 1);
    PWMBase->SM[1].CTRL = (PWMBase->SM[1].CTRL & ~PWM_CTRL_LDFQ_MASK) | PWM_CTRL_LDFQ(FOC_FREQ_VS_PWM_FREQ - 1);
    PWMBase->SM[2].CTRL = (PWMBase->SM[2].CTRL & ~PWM_CTRL_LDFQ_MASK) | PWM_CTRL_LDFQ(FOC_FREQ_VS_PWM_FREQ - 1);

    /* Double Switching Disabled */
    PWMBase->SM[0].CTRL &= ~PWM_CTRL_DBLEN_MASK;
    PWMBase->SM[1].CTRL &= ~PWM_CTRL_DBLEN_MASK;
    PWMBase->SM[2].CTRL &= ~PWM_CTRL_DBLEN_MASK;

    /* Modules one and two gets clock from module zero */
    PWMBase->SM[1].CTRL2 = (PWMBase->SM[1].CTRL2 & ~PWM_CTRL2_CLK_SEL_MASK) | PWM_CTRL2_CLK_SEL(0x2);
    PWMBase->SM[2].CTRL2 = (PWMBase->SM[2].CTRL2 & ~PWM_CTRL2_CLK_SEL_MASK) | PWM_CTRL2_CLK_SEL(0x2);

	/* Master reload signal from SM0 is used to reload registers of SM1 & SM2*/
	PWMBase->SM[1].CTRL2 |= PWM_CTRL2_RELOAD_SEL_MASK;
	PWMBase->SM[1].CTRL2 |= PWM_CTRL2_FORCE_SEL(1U);
	PWMBase->SM[2].CTRL2 |= PWM_CTRL2_RELOAD_SEL_MASK;
	PWMBase->SM[2].CTRL2 |= PWM_CTRL2_FORCE_SEL(1U);

	/* Master sync active for modules one and two*/
	PWMBase->SM[1].CTRL2 = (PWMBase->SM[1].CTRL2 & ~PWM_CTRL2_INIT_SEL_MASK) | PWM_CTRL2_INIT_SEL(0x2);
	PWMBase->SM[2].CTRL2 = (PWMBase->SM[2].CTRL2 & ~PWM_CTRL2_INIT_SEL_MASK) | PWM_CTRL2_INIT_SEL(0x2);

    /* Set dead-time register */
    PWMBase->SM[0].DTCNT0 = PWM_DTCNT0_DTCNT0(g_sClockSetup.ui16PwmDeadTime);
    PWMBase->SM[1].DTCNT0 = PWM_DTCNT0_DTCNT0(g_sClockSetup.ui16PwmDeadTime);
    PWMBase->SM[2].DTCNT0 = PWM_DTCNT0_DTCNT0(g_sClockSetup.ui16PwmDeadTime);
    PWMBase->SM[0].DTCNT1 = PWM_DTCNT1_DTCNT1(g_sClockSetup.ui16PwmDeadTime);
    PWMBase->SM[1].DTCNT1 = PWM_DTCNT1_DTCNT1(g_sClockSetup.ui16PwmDeadTime);
    PWMBase->SM[2].DTCNT1 = PWM_DTCNT1_DTCNT1(g_sClockSetup.ui16PwmDeadTime);

    /* Channels A and B disabled when fault 0 occurs */
    PWMBase->SM[0].DISMAP[0] = ((PWMBase->SM[0].DISMAP[0] & ~PWM_DISMAP_DIS0A_MASK) | PWM_DISMAP_DIS0A(0x1));
    PWMBase->SM[1].DISMAP[0] = ((PWMBase->SM[1].DISMAP[0] & ~PWM_DISMAP_DIS0A_MASK) | PWM_DISMAP_DIS0A(0x1));
    PWMBase->SM[2].DISMAP[0] = ((PWMBase->SM[2].DISMAP[0] & ~PWM_DISMAP_DIS0A_MASK) | PWM_DISMAP_DIS0A(0x1));
    PWMBase->SM[0].DISMAP[0] = ((PWMBase->SM[0].DISMAP[0] & ~PWM_DISMAP_DIS0B_MASK) | PWM_DISMAP_DIS0B(0x1));
    PWMBase->SM[1].DISMAP[0] = ((PWMBase->SM[1].DISMAP[0] & ~PWM_DISMAP_DIS0B_MASK) | PWM_DISMAP_DIS0B(0x1));
    PWMBase->SM[2].DISMAP[0] = ((PWMBase->SM[2].DISMAP[0] & ~PWM_DISMAP_DIS0B_MASK) | PWM_DISMAP_DIS0B(0x1));

    /* Fault 0 active in logic level one */
    PWMBase->FCTRL = (PWMBase->FCTRL & ~PWM_FCTRL_FLVL_MASK) | PWM_FCTRL_FLVL(0x1);

    /* Clear fault flags */
    PWMBase->FSTS = (PWMBase->FSTS & ~PWM_FSTS_FFLAG_MASK) | PWM_FSTS_FFLAG(0xF);

    /* PWMs are re-enabled at PWM full cycle */
    PWMBase->FSTS = (PWMBase->FSTS & ~PWM_FSTS_FFULL_MASK) | PWM_FSTS_FFULL(0x1);

    /* PWM fault filter - 5 Fast peripheral clocks sample rate, 5 agreeing samples to activate */
    PWMBase->FFILT = (PWMBase->FFILT & ~PWM_FFILT_FILT_PER_MASK) | PWM_FFILT_FILT_PER(5);
    PWMBase->FFILT = (PWMBase->FFILT & ~PWM_FFILT_FILT_CNT_MASK) | PWM_FFILT_FILT_CNT(5);

    /* Value register initial values, duty cycle 50% */
    PWMBase->SM[0].INIT = PWM_INIT_INIT((uint16_t)(-(g_sClockSetup.ui16PwmModulo / 2)));
    PWMBase->SM[1].INIT = PWM_INIT_INIT((uint16_t)(-(g_sClockSetup.ui16PwmModulo / 2)));
    PWMBase->SM[2].INIT = PWM_INIT_INIT((uint16_t)(-(g_sClockSetup.ui16PwmModulo / 2)));

    PWMBase->SM[0].VAL0 = PWM_VAL0_VAL0((uint16_t)(0));
    PWMBase->SM[1].VAL0 = PWM_VAL0_VAL0((uint16_t)(0));
    PWMBase->SM[2].VAL0 = PWM_VAL0_VAL0((uint16_t)(0));

    PWMBase->SM[0].VAL1 = PWM_VAL1_VAL1((uint16_t)((g_sClockSetup.ui16PwmModulo / 2) - 1));
    PWMBase->SM[1].VAL1 = PWM_VAL1_VAL1((uint16_t)((g_sClockSetup.ui16PwmModulo / 2) - 1));
    PWMBase->SM[2].VAL1 = PWM_VAL1_VAL1((uint16_t)((g_sClockSetup.ui16PwmModulo / 2) - 1));

    PWMBase->SM[0].VAL2 = PWM_VAL2_VAL2((uint16_t)(-(g_sClockSetup.ui16PwmModulo / 4)));
    PWMBase->SM[1].VAL2 = PWM_VAL2_VAL2((uint16_t)(-(g_sClockSetup.ui16PwmModulo / 4)));
    PWMBase->SM[2].VAL2 = PWM_VAL2_VAL2((uint16_t)(-(g_sClockSetup.ui16PwmModulo / 4)));

    PWMBase->SM[0].VAL3 = PWM_VAL3_VAL3((uint16_t)(g_sClockSetup.ui16PwmModulo / 4));
    PWMBase->SM[1].VAL3 = PWM_VAL3_VAL3((uint16_t)(g_sClockSetup.ui16PwmModulo / 4));
    PWMBase->SM[2].VAL3 = PWM_VAL3_VAL3((uint16_t)(g_sClockSetup.ui16PwmModulo / 4));

    /* Trigger for ADC synchronization */
    PWMBase->SM[0].VAL4 = PWM_VAL4_VAL4((uint16_t)(0));
    PWMBase->SM[1].VAL4 = PWM_VAL4_VAL4((uint16_t)(-(g_sClockSetup.ui16PwmModulo / 2) + (g_sClockSetup.ui16PwmDeadTime/2)));
    PWMBase->SM[2].VAL4 = PWM_VAL4_VAL4((uint16_t)(-(g_sClockSetup.ui16PwmModulo / 2) + (g_sClockSetup.ui16PwmDeadTime/2)));

    PWMBase->SM[0].VAL5 = PWM_VAL5_VAL5((uint16_t)(0));
    PWMBase->SM[1].VAL5 = PWM_VAL5_VAL5((uint16_t)(0));
    PWMBase->SM[2].VAL5 = PWM_VAL5_VAL5((uint16_t)(0));

	/* PWM sub-module 0 trigger on VAL4 enabled for PWM1 synchronization */
	PWMBase->SM[0].TCTRL |= PWM_TCTRL_OUT_TRIG_EN(1 << 4) | PWM_TCTRL_TRGFRQ(0);

    if(FOC_FREQ_VS_PWM_FREQ>1)
    {
    	if(TRIGGER_PRIOR_RELOAD==1)
    	{
			PWMBase->SM[1].VAL4 = PWM_VAL4_VAL4((uint16_t)((g_sClockSetup.ui16PwmModulo / 2) - PWM_VAL_ADC_TRIG_OFFSET));
			PWMBase->SM[2].VAL4 = PWM_VAL4_VAL4((uint16_t)((g_sClockSetup.ui16PwmModulo / 2) - PWM_VAL_ADC_TRIG_OFFSET));
		}
		/* PWM sub-module 1 trigger on VAL4 enabled for ADC synchronization */
        PWMBase->SM[1].TCTRL |= PWM_TCTRL_OUT_TRIG_EN(1 << 4) | PWM_TCTRL_TRGFRQ(1);
		/* PWM sub-module 2 trigger on VAL4 enabled for ADC synchronization */
        PWMBase->SM[2].TCTRL |= PWM_TCTRL_OUT_TRIG_EN(1 << 4) | PWM_TCTRL_TRGFRQ(1);
    }
    else
    {
    	/* PWM sub-module 1 trigger on VAL4 enabled for ADC synchronization */
		PWMBase->SM[1].TCTRL |= PWM_TCTRL_OUT_TRIG_EN(1 << 4) | PWM_TCTRL_TRGFRQ(0);
		/* PWM sub-module 2 trigger on VAL4 enabled for ADC synchronization */
		PWMBase->SM[2].TCTRL |= PWM_TCTRL_OUT_TRIG_EN(1 << 4) | PWM_TCTRL_TRGFRQ(0);
    }

    /* Set PWMs Load OK Flags */
    PWMBase->MCTRL = (PWMBase->MCTRL & ~PWM_MCTRL_CLDOK_MASK) | PWM_MCTRL_CLDOK(0xF);
    PWMBase->MCTRL = (PWMBase->MCTRL & ~PWM_MCTRL_LDOK_MASK) | PWM_MCTRL_LDOK(0xF);
}



static void Init_FlexPWM1(void)
{
    PWM_Type *PWMBase = (PWM_Type *)FLEXPWM1;

    CLOCK_EnableClock(kCLOCK_GateFLEXPWM1);

    /* Enable Submodules 0 - 2 clocks */
    SYSCON->PWM1SUBCTL |= SYSCON_PWM1SUBCTL_CLK0_EN_MASK |
                          SYSCON_PWM1SUBCTL_CLK1_EN_MASK |
                          SYSCON_PWM1SUBCTL_CLK2_EN_MASK;

    /* Compare Mode On (PWM edges are produced when the counter is equal to or greater than VAL*) */
    PWMBase->SM[0].CTRL |= PWM_CTRL_COMPMODE_MASK;
    PWMBase->SM[1].CTRL |= PWM_CTRL_COMPMODE_MASK;
    PWMBase->SM[2].CTRL |= PWM_CTRL_COMPMODE_MASK;

    /* Full cycle reload On */
    PWMBase->SM[0].CTRL |= PWM_CTRL_FULL_MASK;
    PWMBase->SM[1].CTRL |= PWM_CTRL_FULL_MASK;
    PWMBase->SM[2].CTRL |= PWM_CTRL_FULL_MASK;

    /* Master reload is generated every n opportunity */
    PWMBase->SM[0].CTRL = (PWMBase->SM[0].CTRL & ~PWM_CTRL_LDFQ_MASK) | PWM_CTRL_LDFQ(FOC_FREQ_VS_PWM_FREQ - 1);
    PWMBase->SM[1].CTRL = (PWMBase->SM[1].CTRL & ~PWM_CTRL_LDFQ_MASK) | PWM_CTRL_LDFQ(FOC_FREQ_VS_PWM_FREQ - 1);
    PWMBase->SM[2].CTRL = (PWMBase->SM[2].CTRL & ~PWM_CTRL_LDFQ_MASK) | PWM_CTRL_LDFQ(FOC_FREQ_VS_PWM_FREQ - 1);

    /* Double Switching Disabled */
    PWMBase->SM[0].CTRL &= ~PWM_CTRL_DBLEN_MASK;
    PWMBase->SM[1].CTRL &= ~PWM_CTRL_DBLEN_MASK;
    PWMBase->SM[2].CTRL &= ~PWM_CTRL_DBLEN_MASK;

    /* Modules one and two gets clock from module zero */
    PWMBase->SM[1].CTRL2 = (PWMBase->SM[1].CTRL2 & ~PWM_CTRL2_CLK_SEL_MASK) | PWM_CTRL2_CLK_SEL(0x2);
    PWMBase->SM[2].CTRL2 = (PWMBase->SM[2].CTRL2 & ~PWM_CTRL2_CLK_SEL_MASK) | PWM_CTRL2_CLK_SEL(0x2);

	/* Master reload signal from SM0 is used to reload registers of SM1 & SM2 */
	PWMBase->SM[1].CTRL2 |= PWM_CTRL2_RELOAD_SEL_MASK;
	PWMBase->SM[1].CTRL2 |= PWM_CTRL2_FORCE_SEL(1U);
	PWMBase->SM[2].CTRL2 |= PWM_CTRL2_RELOAD_SEL_MASK;
	PWMBase->SM[2].CTRL2 |= PWM_CTRL2_FORCE_SEL(1U);

	/* Master sync active for modules one and two */
	PWMBase->SM[0].CTRL2 = (PWMBase->SM[0].CTRL2 & ~PWM_CTRL2_INIT_SEL_MASK) | PWM_CTRL2_INIT_SEL(0x3);// external trigger from PWM0
	PWMBase->SM[1].CTRL2 = (PWMBase->SM[1].CTRL2 & ~PWM_CTRL2_INIT_SEL_MASK) | PWM_CTRL2_INIT_SEL(0x2);
	PWMBase->SM[2].CTRL2 = (PWMBase->SM[2].CTRL2 & ~PWM_CTRL2_INIT_SEL_MASK) | PWM_CTRL2_INIT_SEL(0x2);

    /* Set dead-time register */
    PWMBase->SM[0].DTCNT0 = PWM_DTCNT0_DTCNT0(g_sClockSetup.ui16PwmDeadTime);
    PWMBase->SM[1].DTCNT0 = PWM_DTCNT0_DTCNT0(g_sClockSetup.ui16PwmDeadTime);
    PWMBase->SM[2].DTCNT0 = PWM_DTCNT0_DTCNT0(g_sClockSetup.ui16PwmDeadTime);
    PWMBase->SM[0].DTCNT1 = PWM_DTCNT1_DTCNT1(g_sClockSetup.ui16PwmDeadTime);
    PWMBase->SM[1].DTCNT1 = PWM_DTCNT1_DTCNT1(g_sClockSetup.ui16PwmDeadTime);
    PWMBase->SM[2].DTCNT1 = PWM_DTCNT1_DTCNT1(g_sClockSetup.ui16PwmDeadTime);

    /* Channels A and B disabled when fault 0 occurs */
    PWMBase->SM[0].DISMAP[0] = ((PWMBase->SM[0].DISMAP[0] & ~PWM_DISMAP_DIS0A_MASK) | PWM_DISMAP_DIS0A(0x1));
    PWMBase->SM[1].DISMAP[0] = ((PWMBase->SM[1].DISMAP[0] & ~PWM_DISMAP_DIS0A_MASK) | PWM_DISMAP_DIS0A(0x1));
    PWMBase->SM[2].DISMAP[0] = ((PWMBase->SM[2].DISMAP[0] & ~PWM_DISMAP_DIS0A_MASK) | PWM_DISMAP_DIS0A(0x1));
    PWMBase->SM[0].DISMAP[0] = ((PWMBase->SM[0].DISMAP[0] & ~PWM_DISMAP_DIS0B_MASK) | PWM_DISMAP_DIS0B(0x1));
    PWMBase->SM[1].DISMAP[0] = ((PWMBase->SM[1].DISMAP[0] & ~PWM_DISMAP_DIS0B_MASK) | PWM_DISMAP_DIS0B(0x1));
    PWMBase->SM[2].DISMAP[0] = ((PWMBase->SM[2].DISMAP[0] & ~PWM_DISMAP_DIS0B_MASK) | PWM_DISMAP_DIS0B(0x1));

    /* Fault 0 active in logic level one */
    PWMBase->FCTRL = (PWMBase->FCTRL & ~PWM_FCTRL_FLVL_MASK) | PWM_FCTRL_FLVL(0x1);

    /* Clear fault flags */
    PWMBase->FSTS = (PWMBase->FSTS & ~PWM_FSTS_FFLAG_MASK) | PWM_FSTS_FFLAG(0xF);

    /* PWMs are re-enabled at PWM full cycle */
    PWMBase->FSTS = (PWMBase->FSTS & ~PWM_FSTS_FFULL_MASK) | PWM_FSTS_FFULL(0x1);

    /* PWM fault filter - 5 Fast peripheral clocks sample rate, 5 agreeing samples to activate */
    PWMBase->FFILT = (PWMBase->FFILT & ~PWM_FFILT_FILT_PER_MASK) | PWM_FFILT_FILT_PER(5);
    PWMBase->FFILT = (PWMBase->FFILT & ~PWM_FFILT_FILT_CNT_MASK) | PWM_FFILT_FILT_CNT(5);

    /* Value register initial values, duty cycle 50% */
    PWMBase->SM[0].INIT = PWM_INIT_INIT((uint16_t)(-(g_sClockSetup.ui16PwmModulo / 2)));
    PWMBase->SM[1].INIT = PWM_INIT_INIT((uint16_t)(-(g_sClockSetup.ui16PwmModulo / 2)));
    PWMBase->SM[2].INIT = PWM_INIT_INIT((uint16_t)(-(g_sClockSetup.ui16PwmModulo / 2)));

    PWMBase->SM[0].VAL0 = PWM_VAL0_VAL0((uint16_t)(0));
    PWMBase->SM[1].VAL0 = PWM_VAL0_VAL0((uint16_t)(0));
    PWMBase->SM[2].VAL0 = PWM_VAL0_VAL0((uint16_t)(0));

    PWMBase->SM[0].VAL1 = PWM_VAL1_VAL1((uint16_t)((g_sClockSetup.ui16PwmModulo / 2) - 1));
    PWMBase->SM[1].VAL1 = PWM_VAL1_VAL1((uint16_t)((g_sClockSetup.ui16PwmModulo / 2) - 1));
    PWMBase->SM[2].VAL1 = PWM_VAL1_VAL1((uint16_t)((g_sClockSetup.ui16PwmModulo / 2) - 1));

    PWMBase->SM[0].VAL2 = PWM_VAL2_VAL2((uint16_t)(-(g_sClockSetup.ui16PwmModulo / 4)));
    PWMBase->SM[1].VAL2 = PWM_VAL2_VAL2((uint16_t)(-(g_sClockSetup.ui16PwmModulo / 4)));
    PWMBase->SM[2].VAL2 = PWM_VAL2_VAL2((uint16_t)(-(g_sClockSetup.ui16PwmModulo / 4)));

    PWMBase->SM[0].VAL3 = PWM_VAL3_VAL3((uint16_t)(g_sClockSetup.ui16PwmModulo / 4));
    PWMBase->SM[1].VAL3 = PWM_VAL3_VAL3((uint16_t)(g_sClockSetup.ui16PwmModulo / 4));
    PWMBase->SM[2].VAL3 = PWM_VAL3_VAL3((uint16_t)(g_sClockSetup.ui16PwmModulo / 4));

    /* Trigger for ADC synchronization */
    PWMBase->SM[0].VAL4 = PWM_VAL4_VAL4((uint16_t)(0));
    PWMBase->SM[1].VAL4 = PWM_VAL4_VAL4((uint16_t)(-(g_sClockSetup.ui16PwmModulo / 2) + (g_sClockSetup.ui16PwmDeadTime/2)));
    PWMBase->SM[2].VAL4 = PWM_VAL4_VAL4((uint16_t)(-(g_sClockSetup.ui16PwmModulo / 2) + (g_sClockSetup.ui16PwmDeadTime/2)));

    PWMBase->SM[0].VAL5 = PWM_VAL5_VAL5((uint16_t)(0));
    PWMBase->SM[1].VAL5 = PWM_VAL5_VAL5((uint16_t)(0));
    PWMBase->SM[2].VAL5 = PWM_VAL5_VAL5((uint16_t)(0));

    if(FOC_FREQ_VS_PWM_FREQ>1)
    {
    	if(TRIGGER_PRIOR_RELOAD==1)
    	{
    		PWMBase->SM[1].VAL4 = PWM_VAL4_VAL4((uint16_t)((g_sClockSetup.ui16PwmModulo / 2) - PWM_VAL_ADC_TRIG_OFFSET));
    		PWMBase->SM[2].VAL4 = PWM_VAL4_VAL4((uint16_t)((g_sClockSetup.ui16PwmModulo / 2) - PWM_VAL_ADC_TRIG_OFFSET));
    	}
		/* PWM sub-module 1 trigger on VAL4 enabled for ADC synchronization */
        PWMBase->SM[1].TCTRL |= PWM_TCTRL_OUT_TRIG_EN(1 << 4) | PWM_TCTRL_TRGFRQ(1);
		/* PWM sub-module 2 trigger on VAL4 enabled for ADC synchronization */
        PWMBase->SM[2].TCTRL |= PWM_TCTRL_OUT_TRIG_EN(1 << 4) | PWM_TCTRL_TRGFRQ(1);
    }
    else
    {
		/* PWM sub-module 1 trigger on VAL4 enabled for ADC synchronization */
		PWMBase->SM[1].TCTRL |= PWM_TCTRL_OUT_TRIG_EN(1 << 4) | PWM_TCTRL_TRGFRQ(0);
    	/* PWM sub-module 2 trigger on VAL4 enabled for ADC synchronization */
		PWMBase->SM[2].TCTRL |= PWM_TCTRL_OUT_TRIG_EN(1 << 4) | PWM_TCTRL_TRGFRQ(0);
    }

    /* Set PWMs Load OK Flags */
    PWMBase->MCTRL = (PWMBase->MCTRL & ~PWM_MCTRL_CLDOK_MASK) | PWM_MCTRL_CLDOK(0xF);
    PWMBase->MCTRL = (PWMBase->MCTRL & ~PWM_MCTRL_LDOK_MASK)  | PWM_MCTRL_LDOK(0xF);
}



static void Init_ADC(void)
{
    lpadc_conv_trigger_config_t lpadcTriggerConfig;
    lpadc_conv_command_config_t lpadcCommandConfig;
    lpadc_config_t lpadcConfig;

    CLOCK_EnableClock(kCLOCK_GateADC0);
    CLOCK_EnableClock(kCLOCK_GateADC1);

    // Init the lpadcConfig struct
    LPADC_GetDefaultConfig(&lpadcConfig);
    lpadcConfig.enableAnalogPreliminary = true;
    lpadcConfig.referenceVoltageSource = kLPADC_ReferenceVoltageAlt3;
    lpadcConfig.conversionAverageMode = kLPADC_ConversionAverage1024;

    LPADC_Init(ADC0, &lpadcConfig);
    LPADC_Init(ADC1, &lpadcConfig);

    LPADC_DoOffsetCalibration(ADC0);
    LPADC_DoAutoCalibration(ADC0);
    LPADC_DoOffsetCalibration(ADC1);
    LPADC_DoAutoCalibration(ADC1);
    
    LPADC_GetDefaultConvCommandConfig(&lpadcCommandConfig);
    lpadcCommandConfig.sampleChannelMode = kLPADC_SampleChannelSingleEndSideA;
    lpadcCommandConfig.conversionResolutionMode = kLPADC_ConversionResolutionStandard;
    lpadcCommandConfig.sampleTimeMode = kLPADC_SampleTimeADCK3;

    /* M1 ADC0 channels. */
    lpadcCommandConfig.channelNumber = M1_CUR_A_CHANNEL_NUMBER;
    lpadcCommandConfig.chainedNextCommandNumber = 2U;
    LPADC_SetConvCommandConfig( ADC0, 1U, &lpadcCommandConfig );

    lpadcCommandConfig.channelNumber = M1_CUR_DCB_CHANNEL_NUMBER;
    lpadcCommandConfig.chainedNextCommandNumber = 3U;
    LPADC_SetConvCommandConfig( ADC0, 2U, &lpadcCommandConfig );

    lpadcCommandConfig.channelNumber = M1_VOLT_DCB_CHANNEL_NUMBER;
    lpadcCommandConfig.chainedNextCommandNumber = 4U;
    LPADC_SetConvCommandConfig( ADC0, 3U, &lpadcCommandConfig );

    lpadcCommandConfig.channelNumber = M1_FREE_CHANNEL_NUMBER;
    lpadcCommandConfig.chainedNextCommandNumber = 0U;
    LPADC_SetConvCommandConfig( ADC0, 4U, &lpadcCommandConfig );

    /* M1 ADC0 triggers */
    LPADC_GetDefaultConvTriggerConfig(&lpadcTriggerConfig);
    lpadcTriggerConfig.enableHardwareTrigger = true;
    lpadcTriggerConfig.targetCommandId = 1U;
    if((FOC_FREQ_VS_PWM_FREQ>1)&&(TRIGGER_PRIOR_RELOAD==1))
    {
        lpadcTriggerConfig.delayPower = ADC_TDLY;
    }
    else
    {
        lpadcTriggerConfig.delayPower = 0;
    }
    LPADC_SetConvTriggerConfig(ADC0, 0U, &lpadcTriggerConfig);

    /* M1 ADC1 channels. */
    lpadcCommandConfig.channelNumber = M1_CUR_B_CHANNEL_NUMBER;
    lpadcCommandConfig.chainedNextCommandNumber = 2U;
    LPADC_SetConvCommandConfig( ADC1, 1U, &lpadcCommandConfig );

    lpadcCommandConfig.channelNumber = M1_CUR_C_CHANNEL_NUMBER;
    lpadcCommandConfig.chainedNextCommandNumber = 0U;
    LPADC_SetConvCommandConfig( ADC1, 2U, &lpadcCommandConfig );

    /* M1 ADC1 triggers */
    LPADC_GetDefaultConvTriggerConfig(&lpadcTriggerConfig);
    lpadcTriggerConfig.enableHardwareTrigger = true;
    lpadcTriggerConfig.targetCommandId = 1U;
    if((FOC_FREQ_VS_PWM_FREQ>1)&&(TRIGGER_PRIOR_RELOAD==1))
    {
        lpadcTriggerConfig.delayPower = ADC_TDLY;
    }
    else
    {
        lpadcTriggerConfig.delayPower = 0;
    }
    LPADC_SetConvTriggerConfig(ADC1, 0U, &lpadcTriggerConfig);

    /* M2 ADC0 channels. */
    lpadcCommandConfig.channelNumber = M2_CUR_A_CHANNEL_NUMBER;
    lpadcCommandConfig.chainedNextCommandNumber = 6U;
    LPADC_SetConvCommandConfig( ADC0, 5U, &lpadcCommandConfig );

    lpadcCommandConfig.channelNumber = M2_CUR_DCB_CHANNEL_NUMBER;
    lpadcCommandConfig.chainedNextCommandNumber = 7U;
    LPADC_SetConvCommandConfig( ADC0, 6U, &lpadcCommandConfig );

    lpadcCommandConfig.channelNumber = M2_VOLT_DCB_CHANNEL_NUMBER;
    lpadcCommandConfig.chainedNextCommandNumber = 0U;
    LPADC_SetConvCommandConfig( ADC0, 7U, &lpadcCommandConfig );

    /* M2 ADC0 triggers */
    LPADC_GetDefaultConvTriggerConfig(&lpadcTriggerConfig);
    lpadcTriggerConfig.enableHardwareTrigger = true;
    lpadcTriggerConfig.targetCommandId = 5U;
    if((FOC_FREQ_VS_PWM_FREQ>1)&&(TRIGGER_PRIOR_RELOAD==1))
    {
        lpadcTriggerConfig.delayPower = ADC_TDLY;
    }
    else
    {
        lpadcTriggerConfig.delayPower = 0;
    }
    LPADC_SetConvTriggerConfig(ADC0, 1U, &lpadcTriggerConfig);

    /* M2 ADC1 channels. */
    lpadcCommandConfig.channelNumber = M2_CUR_B_CHANNEL_NUMBER;
    lpadcCommandConfig.chainedNextCommandNumber = 4U;
    LPADC_SetConvCommandConfig( ADC1, 3U, &lpadcCommandConfig );

    lpadcCommandConfig.channelNumber = M2_CUR_C_CHANNEL_NUMBER;
    lpadcCommandConfig.chainedNextCommandNumber = 5U;
    LPADC_SetConvCommandConfig( ADC1, 4U, &lpadcCommandConfig );

    lpadcCommandConfig.channelNumber = M2_FREE_CHANNEL_NUMBER;
    lpadcCommandConfig.chainedNextCommandNumber = 6U;
    LPADC_SetConvCommandConfig( ADC1, 5U, &lpadcCommandConfig );

    lpadcCommandConfig.channelNumber = M2_FREE_CHANNEL_NUMBER;
    lpadcCommandConfig.chainedNextCommandNumber = 7U;
    LPADC_SetConvCommandConfig( ADC1, 6U, &lpadcCommandConfig );

    lpadcCommandConfig.channelNumber = M2_FREE_CHANNEL_NUMBER;
    lpadcCommandConfig.chainedNextCommandNumber = 0U;
    LPADC_SetConvCommandConfig( ADC1, 7U, &lpadcCommandConfig );

    /* M2 ADC1 triggers */
    LPADC_GetDefaultConvTriggerConfig(&lpadcTriggerConfig);
    lpadcTriggerConfig.enableHardwareTrigger = true;
    lpadcTriggerConfig.targetCommandId = 3U;
    if((FOC_FREQ_VS_PWM_FREQ>1)&&(TRIGGER_PRIOR_RELOAD==1))
    {
        lpadcTriggerConfig.delayPower = ADC_TDLY;
    }
    else
    {
        lpadcTriggerConfig.delayPower = 0;
    }
    LPADC_SetConvTriggerConfig(ADC1, 1U, &lpadcTriggerConfig);

    /* Enable TCOMP interrupt. */
    LPADC_EnableInterrupts(ADC0, kLPADC_Trigger0CompletionInterruptEnable);
    NVIC_SetPriority(ADC0_IRQn, 0U);
    NVIC_EnableIRQ(ADC0_IRQn);

    /* Enable TCOMP interrupt. */
    LPADC_EnableInterrupts(ADC1, kLPADC_Trigger1CompletionInterruptEnable);
    NVIC_SetPriority(ADC1_IRQn, 0U);
	NVIC_EnableIRQ(ADC1_IRQn);
}



void Init_iOpAmp(void)
{
    CLOCK_EnableClock(kCLOCK_GateOPAMP0);
    CLOCK_EnableClock(kCLOCK_GateOPAMP1);
    CLOCK_EnableClock(kCLOCK_GateOPAMP2);

    SPC_EnableActiveModeAnalogModules(SPC0, (kSPC_controlOpamp0 | kSPC_controlOpamp1 | kSPC_controlOpamp2));
    opamp_config_t opampConfig;

    /* OPAMP0 peripheral is released from reset */
    RESET_ReleasePeripheralReset(kOPAMP0_RST_SHIFT_RSTn);
    OPAMP_GetDefaultConfig(&opampConfig);
    opampConfig.compCap     = kOPAMP_FitGain4x;
    opampConfig.biasCurrent = kOPAMP_ChangeToDouble;
    OPAMP_Init(OPAMP0, &opampConfig);
    OPAMP_Enable(OPAMP0, true);


    /* OPAMP1 peripheral is released from reset */
    RESET_ReleasePeripheralReset(kOPAMP1_RST_SHIFT_RSTn);
    OPAMP_GetDefaultConfig(&opampConfig);
    opampConfig.compCap     = kOPAMP_FitGain4x;
    opampConfig.biasCurrent = kOPAMP_ChangeToDouble;
    OPAMP_Init(OPAMP1, &opampConfig);
    OPAMP_Enable(OPAMP1, true);


    /* OPAMP2 peripheral is released from reset */
    RESET_ReleasePeripheralReset(kOPAMP2_RST_SHIFT_RSTn);
    OPAMP_GetDefaultConfig(&opampConfig);
    opampConfig.compCap     = kOPAMP_FitGain4x;
    opampConfig.biasCurrent = kOPAMP_ChangeToDouble;
    OPAMP_Init(OPAMP2, &opampConfig);
    OPAMP_Enable(OPAMP2, true);
 }



static void Init_Inputmux(void)
{
    CLOCK_EnableClock(kCLOCK_InputMux);

    /* PWM0_SM1_OUT_TRIG0 is selected as trigger input for ADC0 M1 */
    INPUTMUX_AttachSignal(INPUTMUX0, 0U, kINPUTMUX_Pwm0Sm1OutTrig0ToAdc0Trigger);
    /* PWM0_SM2_OUT_TRIG0 is selected as trigger input for ADC1 M1 */
    INPUTMUX_AttachSignal(INPUTMUX0, 0U, kINPUTMUX_Pwm0Sm2OutTrig0ToAdc1Trigger);

    /* PWM1_SM1_OUT_TRIG0 is selected as trigger input for ADC0 M2 */
    INPUTMUX_AttachSignal(INPUTMUX0, 1U, kINPUTMUX_Pwm1Sm1OutTrig0ToAdc0Trigger);
    /* PWM1_SM2_OUT_TRIG0 is selected as trigger input for ADC1 M2 */
    INPUTMUX_AttachSignal(INPUTMUX0, 1U, kINPUTMUX_Pwm1Sm2OutTrig0ToAdc1Trigger);

    /* PWM0_SM0_OUT_TRIG0 is selected as external trigger for PWM1 M2 */
    INPUTMUX_AttachSignal(INPUTMUX0, 0U, kINPUTMUX_Pwm0Sm0OutTrig0ToFlexPwm1Sm0Extsync0);
}



void Init_CT0(void)
{
    CLOCK_EnableClock(kCLOCK_GateCTIMER0);

    /* Configure match control register. */
    CTIMER0->MCR |= CTIMER_MCR_MR0R(1U)  |   /* Enable reset of TC after it matches with MR0. */
                    CTIMER_MCR_MR0I(1U);     /* Enable interrupt generation after TC matches with MR0. */

    /* Configure match register. */
    CTIMER0->MR[0] = (CLOCK_GetCTimerClkFreq(0)) /* Get CTimer0 frequency for correct set Match register value. */
                     / (SLOW_LOOP_FREQ);         /* Set slow control loop frequency in Hz. */

    /* Configure interrupt register. */
    CTIMER0->IR = CTIMER_IR_MR0INT_MASK;     /* Set interrupt flag for match channel 0. */

    /* Enable timer interrupt */
    NVIC_EnableIRQ(CTIMER0_IRQn);            /* Enable LEVEL1 interrupt and update the call back function. */
    NVIC_ClearPendingIRQ(CTIMER0_IRQn);
    NVIC_SetPriority(CTIMER0_IRQn, 2U);

    /* Configure timer control register. */
    CTIMER0->TCR |= CTIMER_TCR_CEN_MASK;     /* Start the timer counter. */
}



static void Init_CT1(void)
{
    CLOCK_EnableClock(kCLOCK_GateCTIMER1);

    CTIMER1->CCR |= CTIMER_CCR_CAP0RE_MASK;
    CTIMER1->CCR |= CTIMER_CCR_CAP0FE_MASK;
    CTIMER1->CCR |= CTIMER_CCR_CAP0I_MASK;

    CTIMER1->CCR |= CTIMER_CCR_CAP1RE_MASK;
    CTIMER1->CCR |= CTIMER_CCR_CAP1FE_MASK;
    CTIMER1->CCR |= CTIMER_CCR_CAP1I_MASK;

    CTIMER1->CCR |= CTIMER_CCR_CAP2RE_MASK;
    CTIMER1->CCR |= CTIMER_CCR_CAP2FE_MASK;
    CTIMER1->CCR |= CTIMER_CCR_CAP2I_MASK;

	/* Enable timer interrupt */
	NVIC_EnableIRQ(CTIMER1_IRQn);
	NVIC_ClearPendingIRQ(CTIMER1_IRQn);
	NVIC_SetPriority(CTIMER1_IRQn, 1U);

    /* Configure timer control register. */
	CTIMER1->TCR |= CTIMER_TCR_CEN_MASK;     /* Start the timer counter. */
}



static void Init_CT2(void)
{
    CLOCK_EnableClock(kCLOCK_GateCTIMER2);

    CTIMER2->CCR |= CTIMER_CCR_CAP0RE_MASK;
    CTIMER2->CCR |= CTIMER_CCR_CAP0FE_MASK;
    CTIMER2->CCR |= CTIMER_CCR_CAP0I_MASK;

    CTIMER2->CCR |= CTIMER_CCR_CAP1RE_MASK;
    CTIMER2->CCR |= CTIMER_CCR_CAP1FE_MASK;
    CTIMER2->CCR |= CTIMER_CCR_CAP1I_MASK;

    CTIMER2->CCR |= CTIMER_CCR_CAP2RE_MASK;
    CTIMER2->CCR |= CTIMER_CCR_CAP2FE_MASK;
    CTIMER2->CCR |= CTIMER_CCR_CAP2I_MASK;

	/* Enable timer interrupt */
	NVIC_EnableIRQ(CTIMER2_IRQn);
	NVIC_ClearPendingIRQ(CTIMER2_IRQn);
	NVIC_SetPriority(CTIMER2_IRQn, 1U);

    /* Configure timer control register. */
    CTIMER2->TCR |= CTIMER_TCR_CEN_MASK;     /* Start the timer counter. */
}



static void Init_CMP1(void)
{
    lpcmp_config_t mLpcmpConfigStruct;
    lpcmp_dac_config_t mLpcmpDacConfigStruct;

    CLOCK_EnableClock(kCLOCK_GateCMP1);

    /* enable CMP1 and CMP1_DAC */
    SPC_EnableActiveModeAnalogModules(SPC0, (kSPC_controlCmp1 | kSPC_controlCmp1Dac));

    /* Get default configuration */
    LPCMP_GetDefaultConfig(&mLpcmpConfigStruct);

    /* Init the LPCMP module. */
    LPCMP_Init(CMP1, &mLpcmpConfigStruct);

    /* Configure the internal DAC to output half of reference voltage. */
    mLpcmpDacConfigStruct.enableLowPowerMode     = false;
    mLpcmpDacConfigStruct.referenceVoltageSource = kLPCMP_VrefSourceVin1;
    mLpcmpDacConfigStruct.DACValue = M2_I_DCB_OVER_DAC;/* Over-current threshold */
    LPCMP_SetDACConfig(CMP1, &mLpcmpDacConfigStruct);

    /* Configure LPCMP input channels. */
    LPCMP_SetInputChannels(CMP1, 2U, 7U);
}



static void Init_CMP2(void)
{
    lpcmp_config_t mLpcmpConfigStruct;
    lpcmp_dac_config_t mLpcmpDacConfigStruct;

    CLOCK_EnableClock(kCLOCK_GateCMP2);

    /* enable CMP2 and CMP2_DAC */
    SPC_EnableActiveModeAnalogModules(SPC0, (kSPC_controlCmp2 | kSPC_controlCmp2Dac));

    /* Get default configuration */
    LPCMP_GetDefaultConfig(&mLpcmpConfigStruct);

    /* Init the LPCMP module. */
    LPCMP_Init(CMP2, &mLpcmpConfigStruct);

    /* Configure the internal DAC to output half of reference voltage. */
    mLpcmpDacConfigStruct.enableLowPowerMode     = false;
    mLpcmpDacConfigStruct.referenceVoltageSource = kLPCMP_VrefSourceVin1;
    mLpcmpDacConfigStruct.DACValue = M1_I_DCB_OVER_DAC;/* Over-current threshold */
    LPCMP_SetDACConfig(CMP2, &mLpcmpDacConfigStruct);

    /* Configure LPCMP input channels. */
    LPCMP_SetInputChannels(CMP2, 0U, 7U);
}
#pragma GCC pop_options


