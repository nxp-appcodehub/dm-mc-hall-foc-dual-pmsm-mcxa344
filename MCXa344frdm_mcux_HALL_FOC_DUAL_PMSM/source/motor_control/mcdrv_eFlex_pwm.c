/*
 * Copyright 2026 NXP
 * All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "mcdrv_eFlex_pwm.h"



void MCDRV_eFlexPwm_FOC_Set(mcdrv_eflexPwm_t *this)
{
    frac16_t f16DutyCycle, f16DutyCycleTemp, f16ModuloTemp;

    f16ModuloTemp = this->pPwmBaseAddress->SM[this->PhASubNum].VAL1 + 1;

    /* phase A */
    f16DutyCycle         	 						= MLIB_Mul_F16(f16ModuloTemp, this->uABC.f16A);
    f16DutyCycleTemp      							= MLIB_Neg_F16(f16DutyCycle);
    this->pPwmBaseAddress->SM[this->PhASubNum].VAL2 = f16DutyCycleTemp;
    this->pPwmBaseAddress->SM[this->PhASubNum].VAL3 = f16DutyCycle;

    /* phase B */
    f16DutyCycle          							= MLIB_Mul_F16(f16ModuloTemp, this->uABC.f16B);
    f16DutyCycleTemp      							= MLIB_Neg_F16(f16DutyCycle);
    this->pPwmBaseAddress->SM[this->PhBSubNum].VAL2 = f16DutyCycleTemp;
    this->pPwmBaseAddress->SM[this->PhBSubNum].VAL3 = f16DutyCycle;

    /* phase C */
    f16DutyCycle                                    = MLIB_Mul_F16(f16ModuloTemp, this->uABC.f16C);
    f16DutyCycleTemp                                = MLIB_Neg_F16(f16DutyCycle);
    this->pPwmBaseAddress->SM[this->PhCSubNum].VAL2 = f16DutyCycleTemp;
    this->pPwmBaseAddress->SM[this->PhCSubNum].VAL3 = f16DutyCycle;

    /* set LDOK bits */
    this->pPwmBaseAddress->MCTRL |= PWM_MCTRL_LDOK_MASK;
}



void MCDRV_eFlexPwmOutEn(mcdrv_eflexPwm_t *this)
{

    uint8_t ui8MaskTemp = 0U;

    ui8MaskTemp = (1U << (this->PhASubNum)) | (1U << (this->PhBSubNum)) | (1U << (this->PhCSubNum));

    /* PWM outputs of sub-modules 0,1 and 2 enabled */
    /* PWM_A output */
    uint16_t outen = this->pPwmBaseAddress->OUTEN;
    this->pPwmBaseAddress->OUTEN = (outen & ~(uint16_t)PWM_OUTEN_PWMA_EN_MASK) |
                                    PWM_OUTEN_PWMA_EN(ui8MaskTemp) | (outen);


    /* PWM_B output */
    outen = this->pPwmBaseAddress->OUTEN;
    this->pPwmBaseAddress->OUTEN = (outen & ~(uint16_t)PWM_OUTEN_PWMB_EN_MASK) |
                                    PWM_OUTEN_PWMB_EN(ui8MaskTemp) | (outen);

}



void MCDRV_eFlexPwmOutDis(mcdrv_eflexPwm_t *this)
{

    uint32_t ui32MaskTemp  = 0U;
    uint16_t ui16PhSubTemp = 0U;

    ui16PhSubTemp = ~((1U << (this->PhASubNum)) | (1U << (this->PhBSubNum)) | (1U << (this->PhCSubNum)));

    /* PWM outputs of used PWM sub-modules disabled */
    /* PWM_A output */
    ui32MaskTemp =
        ((this->pPwmBaseAddress->OUTEN & PWM_OUTEN_PWMA_EN_MASK) >> PWM_OUTEN_PWMA_EN_SHIFT) & ui16PhSubTemp;

    this->pPwmBaseAddress->OUTEN =
        (this->pPwmBaseAddress->OUTEN & ~(uint16_t)PWM_OUTEN_PWMA_EN_MASK) | PWM_OUTEN_PWMA_EN(ui32MaskTemp);

    /* PWM_B output */
    ui32MaskTemp =
        ((this->pPwmBaseAddress->OUTEN & PWM_OUTEN_PWMB_EN_MASK) >> PWM_OUTEN_PWMB_EN_SHIFT) & ui16PhSubTemp;

    this->pPwmBaseAddress->OUTEN =
        (this->pPwmBaseAddress->OUTEN & ~(uint16_t)PWM_OUTEN_PWMB_EN_MASK) | PWM_OUTEN_PWMB_EN(ui32MaskTemp);

}


