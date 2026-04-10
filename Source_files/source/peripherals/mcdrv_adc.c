/*
 * Copyright 2025-2026 NXP
 * All rights reserved.
 *
 */

#include "mcdrv_adc.h"

/*******************************************************************************
 * Definitions
 ******************************************************************************/


/*******************************************************************************
 * Variables
 ******************************************************************************/
const uint8_t sector[7] = {
    ADC_CH_I_A | ADC_CH_I_B | ADC_CH_I_C | ADC_CH_U_DC,  // sec 0
    ADC_CH_I_B | ADC_CH_I_C | ADC_CH_U_DC,               // sec 1
    ADC_CH_I_A | ADC_CH_I_C | ADC_CH_U_DC,               // sec 2
    ADC_CH_I_A | ADC_CH_I_C | ADC_CH_U_DC,               // sec 3
    ADC_CH_I_A | ADC_CH_I_B | ADC_CH_U_DC,               // sec 4
    ADC_CH_I_A | ADC_CH_I_B | ADC_CH_U_DC,               // sec 5
    ADC_CH_I_B | ADC_CH_I_C | ADC_CH_U_DC                // sec 6
};

/*******************************************************************************
 * Code
 ******************************************************************************/

/*!
 * @brief Reads and processes ADC values for phase currents and DC bus measurements.
 *
 * This function reads raw ADC values from predefined channels:
 * - Ch0: Phase A current
 * - Ch1: Phase B current
 * - Ch2: Phase C current
 * - Ch3: DC bus current
 * - Ch7: DC bus voltage
 *
 * It calculates the actual phase currents based on the current sector and
 * subtracts calibration offsets. It also converts the fixed-point values to
 * floating-point using scaling factors.
 *
 * @param this Pointer to the ADC module structure.
 *
 * @return none
 */
void MCDRV_AdcGet(adc_sensor_t *this)
{    
    /* Calculate ABC currents */
    switch (this->u16Sector) 
    {
    case 2:
    case 3:
        /* direct sensing of phase A and C, calculation of B */  
        this->a32_iA_raw = (acc32_t)((ADC_RES & ADC->PCDR[ADC_CH_I_A_IDX]));
        this->a32_iC_raw = (acc32_t)((ADC_RES & ADC->PCDR[ADC_CH_I_C_IDX]));

        this->a32_iA = (this->a32_iA_raw - (acc32_t)(this->sCurrSec23.ui16OffsetPhaA));
        this->a32_iC = (this->a32_iC_raw - (acc32_t)(this->sCurrSec23.ui16OffsetPhaC));
        this->a32_iB = -(this->a32_iA + this->a32_iC);
        break;

    case 4:
    case 5:
        /* direct sensing of phase A and B, calculation of C *//* Read ADC values */
        this->a32_iA_raw = (acc32_t)((ADC_RES & ADC->PCDR[ADC_CH_I_A_IDX]));
        this->a32_iB_raw = (acc32_t)((ADC_RES & ADC->PCDR[ADC_CH_I_B_IDX]));

        this->a32_iA = (this->a32_iA_raw - (acc32_t)(this->sCurrSec45.ui16OffsetPhaA));
        this->a32_iB = (this->a32_iB_raw - (acc32_t)(this->sCurrSec45.ui16OffsetPhaB));            
        this->a32_iC = -(this->a32_iA + this->a32_iB);
        break;

    case 1:
    case 6:
    default:
        /* direct sensing of phase B and C, calculation of A *//* Read ADC values */
        this->a32_iB_raw = (acc32_t)((ADC_RES & ADC->PCDR[ADC_CH_I_B_IDX]));
        this->a32_iC_raw = (acc32_t)((ADC_RES & ADC->PCDR[ADC_CH_I_C_IDX]));

        this->a32_iB = (this->a32_iB_raw - (acc32_t)(this->sCurrSec16.ui16OffsetPhaB));
        this->a32_iC = (this->a32_iC_raw - (acc32_t)(this->sCurrSec16.ui16OffsetPhaC));            
        this->a32_iA = -(this->a32_iB + this->a32_iC);
        break;
    }
        
    /* Convert acc32 to float */
    this->flt_iA = MLIB_ConvSc_FLTaf(this->a32_iA, this->flt_i_Max_Scale);
    this->flt_iB = MLIB_ConvSc_FLTaf(this->a32_iB, this->flt_i_Max_Scale);
    this->flt_iC = MLIB_ConvSc_FLTaf(this->a32_iC, this->flt_i_Max_Scale);
        
    /* read DC-bus voltage sample from defined ADCx result register */
    this->f16_uDCbus_raw = (frac16_t)(ADC_RES & ADC->PCDR[ADC_CH_U_DC_IDX]);

    /* Convert voltages from fractional measured values to float */
    this->flt_uDCbus = MLIB_ConvSc_FLTsf(this->f16_uDCbus_raw, this->flt_uDCbus_Max_Scale);
}

void MCDRV_CalibInit(adc_sensor_t *this)
{    
    /* clear offset values */
    this->sCurrSec16.ui16OffsetPhaB = ADC_OFFSET;
    this->sCurrSec16.ui16OffsetPhaC = ADC_OFFSET;
    this->sCurrSec23.ui16OffsetPhaA = ADC_OFFSET;
    this->sCurrSec23.ui16OffsetPhaC = ADC_OFFSET;
    this->sCurrSec45.ui16OffsetPhaA = ADC_OFFSET;
    this->sCurrSec45.ui16OffsetPhaB = ADC_OFFSET;

    this->sCurrSec16.ui16CalibPhaB = 0U;
    this->sCurrSec16.ui16CalibPhaC = 0U;
    this->sCurrSec23.ui16CalibPhaA = 0U;
    this->sCurrSec23.ui16CalibPhaC = 0U;
    this->sCurrSec45.ui16CalibPhaA = 0U;
    this->sCurrSec45.ui16CalibPhaB = 0U;

    /* initialize offset filters */
    this->sCurrSec16.ui16FiltPhaB.u16Sh = this->ui16OffsetFiltWindow;
    this->sCurrSec16.ui16FiltPhaC.u16Sh = this->ui16OffsetFiltWindow;
    this->sCurrSec23.ui16FiltPhaA.u16Sh = this->ui16OffsetFiltWindow;
    this->sCurrSec23.ui16FiltPhaC.u16Sh = this->ui16OffsetFiltWindow;
    this->sCurrSec45.ui16FiltPhaA.u16Sh = this->ui16OffsetFiltWindow;
    this->sCurrSec45.ui16FiltPhaB.u16Sh = this->ui16OffsetFiltWindow;

    GDFLIB_FilterMAInit_F16((frac16_t)0, &this->sCurrSec16.ui16FiltPhaB);
    GDFLIB_FilterMAInit_F16((frac16_t)0, &this->sCurrSec16.ui16FiltPhaC);
    GDFLIB_FilterMAInit_F16((frac16_t)0, &this->sCurrSec23.ui16FiltPhaA);
    GDFLIB_FilterMAInit_F16((frac16_t)0, &this->sCurrSec23.ui16FiltPhaC);
    GDFLIB_FilterMAInit_F16((frac16_t)0, &this->sCurrSec45.ui16FiltPhaA);
    GDFLIB_FilterMAInit_F16((frac16_t)0, &this->sCurrSec45.ui16FiltPhaB);
}

/*!
 * @brief Function reads current samples and filter them based on SVM sector
 *
 * @param this   Pointer to the current object
 *
 * @return none
 */
void MCDRV_Curr3Ph2ShCalib(adc_sensor_t *this)
{    
    switch (this->u16Sector)
    {
        case 2:
        case 3:
            this->ui16AdcCurrA   = (frac16_t)((ADC_RES & ADC->PCDR[ADC_CH_I_A_IDX]));
            this->ui16AdcCurrC   = (frac16_t)((ADC_RES & ADC->PCDR[ADC_CH_I_C_IDX]));

            /* sensing of offset IA, IC*/
            this->sCurrSec23.ui16CalibPhaA =
                GDFLIB_FilterMA_F16((frac16_t)(this->ui16AdcCurrA), &this->sCurrSec23.ui16FiltPhaA);
            this->sCurrSec23.ui16CalibPhaC =
                GDFLIB_FilterMA_F16((frac16_t)(this->ui16AdcCurrC), &this->sCurrSec23.ui16FiltPhaC);
            break;

        case 4:
        case 5:
            this->ui16AdcCurrA   = (frac16_t)((ADC_RES & ADC->PCDR[ADC_CH_I_A_IDX]));
            this->ui16AdcCurrB   = (frac16_t)((ADC_RES & ADC->PCDR[ADC_CH_I_B_IDX]));

            /* sensing of offset IA, IB*/
            this->sCurrSec45.ui16CalibPhaA =
                GDFLIB_FilterMA_F16((frac16_t)(this->ui16AdcCurrA), &this->sCurrSec45.ui16FiltPhaA);
            this->sCurrSec45.ui16CalibPhaB =
                GDFLIB_FilterMA_F16((frac16_t)(this->ui16AdcCurrB), &this->sCurrSec45.ui16FiltPhaB);

            break;

        case 1:
        case 6:
        default:
            this->ui16AdcCurrB   = (frac16_t)((ADC_RES & ADC->PCDR[ADC_CH_I_B_IDX]));
            this->ui16AdcCurrC   = (frac16_t)((ADC_RES & ADC->PCDR[ADC_CH_I_C_IDX]));

            /* sensing of offset IB, IC*/
            this->sCurrSec16.ui16CalibPhaB =
                GDFLIB_FilterMA_F16((frac16_t)(this->ui16AdcCurrB), &this->sCurrSec16.ui16FiltPhaB);
            this->sCurrSec16.ui16CalibPhaC =
                GDFLIB_FilterMA_F16((frac16_t)(this->ui16AdcCurrC), &this->sCurrSec16.ui16FiltPhaC);

            break;
    }
}

/*!
 * @brief Function passes measured offset values to main structure
 *
 * @param this   Pointer to the current object
 *
 * @return none
 */
void MCDRV_Curr3Ph2ShCalibSet(adc_sensor_t *this)
{

    /* pass calibration data for sector 1 and 6 */
    this->sCurrSec16.ui16OffsetPhaB = this->sCurrSec16.ui16CalibPhaB;
    this->sCurrSec16.ui16OffsetPhaC = this->sCurrSec16.ui16CalibPhaC;

    /* pass calibration data for sector 2 and 3 */
    this->sCurrSec23.ui16OffsetPhaA = this->sCurrSec23.ui16CalibPhaA;
    this->sCurrSec23.ui16OffsetPhaC = this->sCurrSec23.ui16CalibPhaC;

    /* pass calibration data for sector 4 and 5 */
    this->sCurrSec45.ui16OffsetPhaA = this->sCurrSec45.ui16CalibPhaA;
    this->sCurrSec45.ui16OffsetPhaB = this->sCurrSec45.ui16CalibPhaB;

}