/*
 * Copyright 2025-2026 NXP
 * All rights reserved.
 *
 */

#ifndef _MCDRV_ADC_H_
#define _MCDRV_ADC_H_

#include "fsl_device_registers.h"
#include "mlib.h"
#include "mlib_types.h"
#include "amclib_FP.h"
#include "amclib_types.h"

/*******************************************************************************
 * Definitions
 ******************************************************************************/
#define ADC_RES                (0xFFF0)        // 12 bit, shifted left by 4 bits
#define ADC_OFFSET             (ADC_RES/2)     // Default ADC offset set to the middle of the resolution
     
/* Channel indexed for PCDR */
#define ADC_CH_I_A_IDX         (0U)
#define ADC_CH_I_B_IDX         (1U)
#define ADC_CH_I_C_IDX         (2U)
#define ADC_CH_I_DC_IDX        (3U)
#define ADC_CH_U_DC_IDX        (7U)

/* Channel bitmasks for NCMR0 */
#define ADC_CH_I_A             (1U << ADC_CH_I_A_IDX)
#define ADC_CH_I_B             (1U << ADC_CH_I_B_IDX)
#define ADC_CH_I_C             (1U << ADC_CH_I_C_IDX)
#define ADC_CH_U_DC            (1U << ADC_CH_U_DC_IDX)


/*******************************************************************************
 * Variables
 ******************************************************************************/
extern const uint8_t sector [7];

typedef struct _pha_ab
{
    GDFLIB_FILTER_MA_T_A32 ui16FiltPhaA; /* phase A offset filter */
    GDFLIB_FILTER_MA_T_A32 ui16FiltPhaB; /* phase B offset filter */
    uint16_t ui16CalibPhaA;              /* phase A offset calibration */
    uint16_t ui16CalibPhaB;              /* phase B offset calibration */
    uint16_t ui16OffsetPhaA;             /* phase A offset result */
    uint16_t ui16OffsetPhaB;             /* phase B offset result */

} pha_ab_t;

typedef struct _pha_bc
{
    GDFLIB_FILTER_MA_T_A32 ui16FiltPhaB; /* phase B offset filter */
    GDFLIB_FILTER_MA_T_A32 ui16FiltPhaC; /* phase C offset filter */
    uint16_t ui16CalibPhaB;              /* phase B offset calibration */
    uint16_t ui16CalibPhaC;              /* phase C offset calibration */
    uint16_t ui16OffsetPhaB;             /* phase B offset result */
    uint16_t ui16OffsetPhaC;             /* phase C offset result */

} pha_bc_t;

typedef struct _pha_ac
{
    GDFLIB_FILTER_MA_T_A32 ui16FiltPhaA; /* phase A offset filter */
    GDFLIB_FILTER_MA_T_A32 ui16FiltPhaC; /* phase C offset filter */
    uint16_t ui16CalibPhaA;              /* phase A offset calibration */
    uint16_t ui16CalibPhaC;              /* phase C offset calibration */
    uint16_t ui16OffsetPhaA;             /* phase A offset result */
    uint16_t ui16OffsetPhaC;             /* phase C offset result */

} pha_ac_t;

typedef struct _adc_sensor_t
{
    GMCLIB_3COOR_T_F16      i_phase;
    pha_bc_t                sCurrSec16;        /* ADC setting for SVM sectors 1&6 */
    pha_ac_t                sCurrSec23;        /* ADC setting for SVM sectors 2&3 */
    pha_ab_t                sCurrSec45;        /* ADC setting for SVM sectors 4&5 */
    acc32_t                 a32_iA_raw;
    acc32_t                 a32_iB_raw;
    acc32_t                 a32_iC_raw;
    uint16_t                ui16AdcCurrA;
    uint16_t                ui16AdcCurrB;
    uint16_t                ui16AdcCurrC;
    acc32_t                 a32_iDCbus_raw;
    frac16_t                f16_uDCbus_raw;
    acc32_t                 a32_iA_offset;
    acc32_t                 a32_iB_offset;
    acc32_t                 a32_iC_offset;
    acc32_t                 a32_iDCbus_offset;
    acc32_t                 a32_uDCbus_offset;
    acc32_t                 a32_iA;
    acc32_t                 a32_iB;
    acc32_t                 a32_iC;
    acc32_t                 a32_iDCbus;
    GMCLIB_3COOR_T_F16      ui16Offset;
    GMCLIB_3COOR_T_F16      ui16Calib;
    GDFLIB_FILTER_MA_T_A32  ui16FiltPhaA;
    GDFLIB_FILTER_MA_T_A32  ui16FiltPhaB;
    GDFLIB_FILTER_MA_T_A32  ui16FiltPhaC;
    uint16_t                ui16OffsetFiltWindow;
    uint16_t                u16Sector;
    float_t                 flt_iA;
    float_t                 flt_iB;
    float_t                 flt_iC;
    float_t                 flt_iDCbus;
    float_t                 flt_uDCbus;
    float_t                 flt_uDCbus_Max_Scale;
    float_t                 flt_i_Max_Scale;
    uint16_t                calibCntr;
    bool_t                  calibDone;
}adc_sensor_t;

/*******************************************************************************
 * Function prototypes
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
void MCDRV_AdcGet(adc_sensor_t *this);

/*!
 * @brief Initializes the ADC calibration process.
 *
 * This function initializes the calibration parameters and prepares the ADC
 * module for offset calibration of current and voltage measurements.
 *
 * @param this Pointer to the ADC module structure.
 *
 * @return none
 */
void MCDRV_CalibInit(adc_sensor_t *this);

/*!
 * @brief Performs calibration for 3-phase 2-shunt current measurements.
 *
 * This function accumulates ADC samples to calculate offset values for
 * phase currents and DC bus measurements during the calibration process.
 *
 * @param this Pointer to the ADC module structure.
 *
 * @return none
 */
void MCDRV_Curr3Ph2ShCalib(adc_sensor_t *this);

/*!
 * @brief Finalizes and applies the calibration offsets.
 *
 * This function calculates the final offset values from accumulated samples
 * and applies them to the ADC module for subsequent current measurements.
 *
 * @param this Pointer to the ADC module structure.
 *
 * @return none
 */
void MCDRV_Curr3Ph2ShCalibSet(adc_sensor_t *this);

#endif /* _MCDRV_ADC_H_ */