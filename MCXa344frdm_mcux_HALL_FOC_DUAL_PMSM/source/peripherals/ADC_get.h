/*
 * Copyright 2026 NXP
 * All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef _ADC_GET_H_
#define _ADC_GET_H_

#include "fsl_lpadc.h"
#include "amclib.h"

typedef struct
{
	ADC_Type *pAdc0Base;
	ADC_Type *pAdc1Base;

    lpadc_conv_result_t ADC0_ResultStructure;
    lpadc_conv_result_t ADC1_ResultStructure;

	frac16_t result_adc0_cmd_1;
	frac16_t result_adc0_cmd_2;
	frac16_t result_adc0_cmd_3;
	frac16_t result_adc0_cmd_4;
	frac16_t result_adc0_cmd_5;
	frac16_t result_adc0_cmd_6;
	frac16_t result_adc0_cmd_7;

	frac16_t result_adc1_cmd_1;
	frac16_t result_adc1_cmd_2;
	frac16_t result_adc1_cmd_3;
	frac16_t result_adc1_cmd_4;
	frac16_t result_adc1_cmd_5;
	frac16_t result_adc1_cmd_6;
	frac16_t result_adc1_cmd_7;

}ADC_get_t;

extern ADC_get_t	ADC_get;

void ADC_Get_M1(ADC_get_t *pADC_get);
void ADC_Get_M2(ADC_get_t *pADC_get);

#endif /* _ADC_GET_H_ */
