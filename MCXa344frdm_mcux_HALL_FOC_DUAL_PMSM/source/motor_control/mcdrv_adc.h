/*
 * Copyright 2026 NXP
 * All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */
#ifndef _MCDRV_ADC_H_
#define _MCDRV_ADC_H_

#include "mc_periph_init.h"



typedef struct
{
    GDFLIB_FILTER_MA_T_A32 FiltPhaA; /* phase A offset filter */
    GDFLIB_FILTER_MA_T_A32 FiltPhaB; /* phase B offset filter */
    frac16_t CalibPhaA;              /* phase A offset calibration */
    frac16_t CalibPhaB;              /* phase B offset calibration */
    frac16_t OffsetPhaA;             /* phase A offset result */
    frac16_t OffsetPhaB;             /* phase B offset result */

} pha_ab_t;

typedef struct
{
    GDFLIB_FILTER_MA_T_A32 FiltPhaB; /* phase B offset filter */
    GDFLIB_FILTER_MA_T_A32 FiltPhaC; /* phase B offset filter */
    frac16_t CalibPhaB;              /* phase B offset calibration */
    frac16_t CalibPhaC;              /* phase B offset calibration */
    frac16_t OffsetPhaB;             /* phase B offset result */
    frac16_t OffsetPhaC;             /* phase B offset result */

} pha_bc_t;

typedef struct
{
    GDFLIB_FILTER_MA_T_A32 FiltPhaA; /* phase A offset filter */
    GDFLIB_FILTER_MA_T_A32 FiltPhaC; /* phase B offset filter */

    frac16_t CalibPhaA;  /* phase A offset calibration */
    frac16_t CalibPhaC;  /* phase B offset calibration */
    frac16_t OffsetPhaA; /* phase A offset result */
    frac16_t OffsetPhaC; /* phase B offset result */

} pha_ac_t;



typedef struct
{
    GDFLIB_FILTER_MA_T_A32 FiltDC; 	/* offset filter */
    frac16_t iDc;  					/* offset calibration */
    frac16_t OffsetDC; 				/* offset result */

} calib_iDC_t;



typedef struct
{
    uint16_t SectorSVM; 				/* SVM sector */

    GDFLIB_FILTER_MA_T_A32 	uDCbus_MA;	/* DC Bus voltage filter */
    frac16_t uDcBus;     				/* DC Bus voltage variable */
    frac16_t uDcBus_filt;     			/* DC Bus voltage variable */

    uint16_t OffsetFiltWindow;			/* ADC Offset filter window */
    uint16_t CalibCnt;					/* ADC Offset calibration counter */
    bool_t CalibStatus;					/* ADC Offset calibration status */

    calib_iDC_t calib_iDC;      	  	/* ADC calibration setting */
    frac16_t iDcBus_raw;   	  		    /* DC Bus current */
    frac16_t iDcBus;   	  		        /* DC Bus current */
    GDFLIB_FILTER_MA_T_A32 iDcBus_MA;	/* DC Bus current filter */
    frac16_t iDcBus_filt;     	        /* DC Bus current variable */
    
    pha_bc_t CurrSec16;        			/* ADC setting for SVM sectors 1&6 */
    pha_ac_t CurrSec23;        			/* ADC setting for SVM sectors 2&3 */
    pha_ab_t CurrSec45;        			/* ADC setting for SVM sectors 4&5 */

    GMCLIB_3COOR_T_F16 iABC_raw; 		/* 3-phase currents */
    GMCLIB_3COOR_T_F16 iABC; 			/* 3-phase currents */

} mcdrv_adc_t;



void MCDRV_PhaseCurr_3shunt_DcBus_Get(mcdrv_adc_t *this);

void MCDRV_CurrCalibInit(mcdrv_adc_t *this);

void MCDRV_CurrCalib(mcdrv_adc_t *this);

void MCDRV_CurrCalibSet(mcdrv_adc_t *this);

#endif /* _MCDRV_ADC_H_ */
