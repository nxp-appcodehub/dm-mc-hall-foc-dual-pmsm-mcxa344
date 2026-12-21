/*
 * Copyright 2026 NXP
 * All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "mcdrv_adc.h"



void MCDRV_PhaseCurr_3shunt_DcBus_Get(mcdrv_adc_t *this)
{
	this->uDcBus_filt = GDFLIB_FilterMA_F16(this->uDcBus, &this->uDCbus_MA);

    this->iDcBus = MLIB_Sh1LSat_F16(MLIB_SubSat_F16(this->iDcBus_raw,this->calib_iDC.OffsetDC));
    this->iDcBus_filt = GDFLIB_FilterMA_F16(this->iDcBus, &this->iDcBus_MA);

    switch(this->SectorSVM)
    {
        case 2:
        case 3:
            /* direct sensing of phase A and C, calculation of B */
        	this->iABC.f16A = MLIB_ShLBiSat_F16(MLIB_SubSat_F16(this->iABC_raw.f16A,this->CurrSec23.OffsetPhaA), 1);
        	this->iABC.f16C = MLIB_ShLBiSat_F16(MLIB_SubSat_F16(this->iABC_raw.f16C,this->CurrSec23.OffsetPhaC), 1);
        	this->iABC.f16B = MLIB_NegSat_F16(MLIB_AddSat_F16(this->iABC.f16A, this->iABC.f16C));
            break;
        case 4:
        case 5:
            /* direct sensing of phase A and B, calculation of C */
        	this->iABC.f16A = MLIB_ShLBiSat_F16(MLIB_SubSat_F16(this->iABC_raw.f16A,this->CurrSec45.OffsetPhaA), 1);
        	this->iABC.f16B = MLIB_ShLBiSat_F16(MLIB_SubSat_F16(this->iABC_raw.f16B,this->CurrSec45.OffsetPhaB), 1);
        	this->iABC.f16C = MLIB_NegSat_F16(MLIB_AddSat_F16(this->iABC.f16A, this->iABC.f16B));
            break;
        case 1:
        case 6:
        default:
            /* direct sensing of phase B and C, calculation of A */
        	this->iABC.f16B = MLIB_ShLBiSat_F16(MLIB_SubSat_F16(this->iABC_raw.f16B,this->CurrSec16.OffsetPhaB), 1);
        	this->iABC.f16C = MLIB_ShLBiSat_F16(MLIB_SubSat_F16(this->iABC_raw.f16C,this->CurrSec16.OffsetPhaC), 1);
        	this->iABC.f16A = MLIB_NegSat_F16(MLIB_AddSat_F16(this->iABC.f16B, this->iABC.f16C));
            break;
    }
}



void MCDRV_CurrCalibInit(mcdrv_adc_t *this)
{
    this->calib_iDC.iDc = 0;

    this->calib_iDC.FiltDC.u16Sh = this->OffsetFiltWindow;

    GDFLIB_FilterMAInit_F16((frac16_t)0, &this->calib_iDC.FiltDC);

    this->CurrSec16.CalibPhaB = 0U;
    this->CurrSec16.CalibPhaC = 0U;
    this->CurrSec23.CalibPhaA = 0U;
    this->CurrSec23.CalibPhaC = 0U;
    this->CurrSec45.CalibPhaA = 0U;
    this->CurrSec45.CalibPhaB = 0U;

    /* initialize offset filters */
    this->CurrSec16.FiltPhaB.u16Sh = this->OffsetFiltWindow;
    this->CurrSec16.FiltPhaC.u16Sh = this->OffsetFiltWindow;
    this->CurrSec23.FiltPhaA.u16Sh = this->OffsetFiltWindow;
    this->CurrSec23.FiltPhaC.u16Sh = this->OffsetFiltWindow;
    this->CurrSec45.FiltPhaA.u16Sh = this->OffsetFiltWindow;
    this->CurrSec45.FiltPhaB.u16Sh = this->OffsetFiltWindow;

    GDFLIB_FilterMAInit_F16((frac16_t)0, &this->CurrSec16.FiltPhaB);
    GDFLIB_FilterMAInit_F16((frac16_t)0, &this->CurrSec16.FiltPhaC);
    GDFLIB_FilterMAInit_F16((frac16_t)0, &this->CurrSec23.FiltPhaA);
    GDFLIB_FilterMAInit_F16((frac16_t)0, &this->CurrSec23.FiltPhaC);
    GDFLIB_FilterMAInit_F16((frac16_t)0, &this->CurrSec45.FiltPhaA);
    GDFLIB_FilterMAInit_F16((frac16_t)0, &this->CurrSec45.FiltPhaB);
}



void MCDRV_CurrCalib(mcdrv_adc_t *this)
{
	this->calib_iDC.iDc = GDFLIB_FilterMA_F16(this->iDcBus_raw, &this->calib_iDC.FiltDC);

    switch(this->SectorSVM)
    {
        case 2:
        case 3:
            /* sensing of offset IA, IC*/
            this->CurrSec23.CalibPhaA = GDFLIB_FilterMA_F16(this->iABC_raw.f16A, &this->CurrSec23.FiltPhaA);
            this->CurrSec23.CalibPhaC = GDFLIB_FilterMA_F16(this->iABC_raw.f16C, &this->CurrSec23.FiltPhaC);
            break;
        case 4:
        case 5:
            /* sensing of offset IA, IB*/
            this->CurrSec45.CalibPhaA = GDFLIB_FilterMA_F16(this->iABC_raw.f16A, &this->CurrSec45.FiltPhaA);
            this->CurrSec45.CalibPhaB = GDFLIB_FilterMA_F16(this->iABC_raw.f16B, &this->CurrSec45.FiltPhaB);
            break;
        case 1:
        case 6:
        default:
            /* sensing of offset IB, IC*/
            this->CurrSec16.CalibPhaB = GDFLIB_FilterMA_F16(this->iABC_raw.f16B, &this->CurrSec16.FiltPhaB);
            this->CurrSec16.CalibPhaC = GDFLIB_FilterMA_F16(this->iABC_raw.f16C, &this->CurrSec16.FiltPhaC);
            break;
    }
}



void MCDRV_CurrCalibSet(mcdrv_adc_t *this)
{
    this->calib_iDC.OffsetDC = this->calib_iDC.iDc;

    /* pass calibration data for sector 1 and 6 */
    this->CurrSec16.OffsetPhaB = this->CurrSec16.CalibPhaB;
    this->CurrSec16.OffsetPhaC = this->CurrSec16.CalibPhaC;

    /* pass calibration data for sector 2 and 3 */
    this->CurrSec23.OffsetPhaA = this->CurrSec23.CalibPhaA;
    this->CurrSec23.OffsetPhaC = this->CurrSec23.CalibPhaC;

    /* pass calibration data for sector 4 and 5 */
    this->CurrSec45.OffsetPhaA = this->CurrSec45.CalibPhaA;
    this->CurrSec45.OffsetPhaB = this->CurrSec45.CalibPhaB;
}


