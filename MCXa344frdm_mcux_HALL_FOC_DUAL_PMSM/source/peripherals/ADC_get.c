/*
 * Copyright 2026 NXP
 * All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "ADC_get.h"

ADC_get_t	ADC_get;



void ADC_Get_M1(ADC_get_t *pADC_get)
{
    while( LPADC_GetConvResult(pADC_get->pAdc0Base, &pADC_get->ADC0_ResultStructure) )
    {
		switch( pADC_get->ADC0_ResultStructure.commandIdSource )
		{
			case 1U:
				pADC_get->result_adc0_cmd_1 = (frac16_t)(pADC_get->ADC0_ResultStructure.convValue);
				break;
			case 2U:
				pADC_get->result_adc0_cmd_2 = (frac16_t)(pADC_get->ADC0_ResultStructure.convValue);
				break;
			case 3U:
				pADC_get->result_adc0_cmd_3 = (frac16_t)(pADC_get->ADC0_ResultStructure.convValue);
				break;
			case 4U:
				pADC_get->result_adc0_cmd_4 = (frac16_t)(pADC_get->ADC0_ResultStructure.convValue);
				break;
			default:
				break;
		}
    }
    while( LPADC_GetConvResult(pADC_get->pAdc1Base, &pADC_get->ADC1_ResultStructure) )
    {
		switch( pADC_get->ADC1_ResultStructure.commandIdSource )
		{
			case 1U:
				pADC_get->result_adc1_cmd_1 = (frac16_t)(pADC_get->ADC1_ResultStructure.convValue);
				break;
			case 2U:
				pADC_get->result_adc1_cmd_2 = (frac16_t)(pADC_get->ADC1_ResultStructure.convValue);
				break;
			default:
				break;
		}
    }
}



void ADC_Get_M2(ADC_get_t *pADC_get)
{
    while( LPADC_GetConvResult(pADC_get->pAdc0Base, &pADC_get->ADC0_ResultStructure) )
    {
		switch( pADC_get->ADC0_ResultStructure.commandIdSource )
		{
			case 5U:
				pADC_get->result_adc0_cmd_5 = (frac16_t)(pADC_get->ADC0_ResultStructure.convValue);
				break;
			case 6U:
				pADC_get->result_adc0_cmd_6 = (frac16_t)(pADC_get->ADC0_ResultStructure.convValue);
				break;
			case 7U:
				pADC_get->result_adc0_cmd_7 = (frac16_t)(pADC_get->ADC0_ResultStructure.convValue);
				break;
			default:
				break;
		}
    }
    while( LPADC_GetConvResult(pADC_get->pAdc1Base, &pADC_get->ADC1_ResultStructure) )
    {
		switch( pADC_get->ADC1_ResultStructure.commandIdSource )
		{
			case 3U:
				pADC_get->result_adc1_cmd_3 = (frac16_t)(pADC_get->ADC1_ResultStructure.convValue);
				break;
			case 4U:
				pADC_get->result_adc1_cmd_4 = (frac16_t)(pADC_get->ADC1_ResultStructure.convValue);
				break;
			case 5U:
				pADC_get->result_adc1_cmd_5 = (frac16_t)(pADC_get->ADC1_ResultStructure.convValue);
				break;
			case 6U:
				pADC_get->result_adc1_cmd_6 = (frac16_t)(pADC_get->ADC1_ResultStructure.convValue);
				break;
			case 7U:
				pADC_get->result_adc1_cmd_7 = (frac16_t)(pADC_get->ADC1_ResultStructure.convValue);
				break;
			default:
				break;
		}
    }
}


