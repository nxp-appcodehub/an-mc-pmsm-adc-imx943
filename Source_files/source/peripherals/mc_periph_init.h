/*
 * Copyright 2016, Freescale Semiconductor, Inc.
 * Copyright 2016-2026 NXP
 * All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef _MC_PERIPH_INIT_H_
#define _MC_PERIPH_INIT_H_

/* Select below by macro USE_ENCODER which encoder will be used. LVPMSM-FA board setting: 
 * EnDat3
 - jumpers: J72 1-3, J72 2-4, J73 1-2, J300 1-2, others as default
 - SW30[1:4] - [OFF OFF ON OFF]
 - SW90[1:4] - [OFF ON OFF ON]
 * EnDat2.2
 - jumpers: J300 1-2, others as default
 - SW30[1:4] - [OFF OFF ON OFF]
 - SW90[1:4] - [OFF ON OFF ON]
*/
#define USE_ENCODER_ENDAT3     (1U)    /* EnDat3 encoder */
#define USE_ENCODER_ENDAT2P2   (2U)    /* EnDat2.2 encoder */

#define USE_ENCODER     (USE_ENCODER_ENDAT3)    /* Select which encoder will be used. */


#include "fsl_common.h"
#include "fsl_xbar.h"
#include "fsl_clock.h"
#include "fsl_rgpio.h"

#include "board.h"
#include "sm_platform.h"
#include "mc_sm_ctrl_defs.h"

#include "mcdrv_pwm3ph_pwma.h"
#include "mcdrv_endat2p2.h"
#include "mcdrv_endat3.h"

#include "appconfig.h"
#include "mcdrv_adc.h"
#include "motor_control_struct.h"

/*******************************************************************************
 * Definitions
 ******************************************************************************/

/* Structure used during clocks and modulo calculations */
typedef struct _clock_setup
{
    uint32_t ui32FastPeripheralClock;
    uint32_t ui32CpuFrequency;
    uint32_t ui32BusClock;
    uint32_t ui32SysPllClock;
    uint16_t ui16M1SpeedLoopFreq;   
    uint16_t ui16M1PwmFreq;
    uint16_t ui16M1PwmModulo; 
    uint16_t ui16M1PwmDeadTime;  
    uint16_t ui16M2SpeedLoopFreq;
    uint16_t ui16M2PwmFreq;
    uint16_t ui16M2PwmModulo;
    uint16_t ui16M2PwmDeadTime;
} clock_setup_t;


/******************************************************************************
 * Macros for GPIO pins
 ******************************************************************************/
#define TP1_INIT() {\
            rgpio_pin_config_t GPIOconfigOut = {kRGPIO_DigitalOutput, 0}; \
            RGPIO_PinInit(GPIO2, 31, &GPIOconfigOut);}
#define TP1_OFF() RGPIO_PortClear(GPIO2, 1U << 31U)
#define TP1_ON()  RGPIO_PortSet(GPIO2, 1U << 31U)
#define TP1_TOGGLE() RGPIO_PortToggle(GPIO2, 1u << 31U)

#define TP2_INIT() { \
            rgpio_pin_config_t GPIOconfigOut = {kRGPIO_DigitalOutput, 0}; \
            RGPIO_PinInit(GPIO3, 14, &GPIOconfigOut);}
#define TP2_OFF() RGPIO_PortClear(GPIO3, 1U << 14U)
#define TP2_ON()  RGPIO_PortSet(GPIO3, 1U << 14U)
#define TP2_TOGGLE() RGPIO_PortToggle(GPIO3, 1u << 14U)

#define TP3_INIT() { \
            rgpio_pin_config_t GPIOconfigOut = {kRGPIO_DigitalOutput, 0}; \
            RGPIO_PinInit(GPIO3, 15, &GPIOconfigOut);}
#define TP3_OFF() RGPIO_PortClear(GPIO3, 1U << 15U)
#define TP3_ON()  RGPIO_PortSet(GPIO3, 1U << 15U)
#define TP3_TOGGLE() RGPIO_PortToggle(GPIO3, 1u << 15U)
/******************************************************************************
 * Clock & PWM definition for motor 1
 ******************************************************************************/
#define M1_PWM_FREQ (32000)         /* PWM frequency - 32kHz */
#define M1_FOC_FREQ_VS_PWM_FREQ (1) /* FOC calculation is called every n-th PWM reload */
#define M1_SPEED_LOOP_FREQ (3200)   /* Speed loop frequency */
#define M1_PWM_DEADTIME (500)       /* Output PWM deadtime value in nanoseconds */

#define M1_FAST_LOOP_TS ((float_t)1.0 / (float_t)(M1_PWM_FREQ / M1_FOC_FREQ_VS_PWM_FREQ))
#define M1_SLOW_LOOP_TS ((float_t)1.0 / (float_t)(M1_SPEED_LOOP_FREQ))
#define M1_TIME_ONESEC_COUNT (M1_PWM_FREQ / M1_FOC_FREQ_VS_PWM_FREQ)

/* Fast loop frequency in Hz */
#define M1_FAST_LOOP_FREQ       (M1_PWM_FREQ / M1_FOC_FREQ_VS_PWM_FREQ)

/* Fault detection */
#define M1_FAULT_OC_NUM (0) /* Over current fault detection */
#define M1_FAULT_OV_NUM (1) /* Over voltage fault detection */

/* Braking resistor macros */
#define M1_BRAKE_SET()
#define M1_BRAKE_CLEAR()

/******************************************************************************
 * MC driver macro definition and check - do not change this part
 ******************************************************************************/
/******************************************************************************
 * Define motor 1 slow control loop timer
 ******************************************************************************/
#define M1_MCDRV_TMR_SLOWLOOP_INIT()    InitTMR1()

/******************************************************************************
 * Define 3-ph PWM control functions for motor 1 (PWM2 instance)
 ******************************************************************************/
#define M1_MCDRV_PWM_PERIPH_INIT()      (M1_InitPWM())
#define M1_MCDRV_PWM3PH_SET(par)        (MCDRV_eFlexPwm3PhSet(par))
#define M1_MCDRV_PWM3PH_EN(par)         (MCDRV_eFlexPwm3PhOutEn(par))
#define M1_MCDRV_PWM3PH_DIS(par)        (MCDRV_eFlexPwm3PhOutDis(par))
#define M1_MCDRV_PWM3PH_FLT_GET(par)    (MCDRV_eFlexPwm3PhFltGet(par))
#define M1_MCDRV_PWM3PH_FLT_GET_OV(par) (MCDRV_eFlexPwm3PhFltGetOV(par))

/******************************************************************************
 * Define position and speed sensor for motor 1
 ******************************************************************************/
#define DIG_ENCODER_MUX_HIPERFACE_DSL   0x0
#define DIG_ENCODER_MUX_ENDAT2P2        0x1
#define DIG_ENCODER_MUX_ENDAT3          0x2
#define DIG_ENCODER_MUX_BISS            0x3

/* Define for EnDat2.2 encoder - motor connector 1 */
#if (USE_ENCODER == USE_ENCODER_ENDAT2P2)
#define ENDAT2P2_IRQn                   Reserved165_IRQn
#define ENCODER_IRQHandler              Reserved165_IRQHandler
   
/* Example specific position/speed sensor defines */
#define M1_MCDRV_ENCODER_PERIPH_INIT()  InitEndat2p2()
#define M1_MCDRV_ENCODER_GET(par)       (MCDRV_Endat2p2DataRead(par))

/* Common position/speed sensor defines */
#define M1_MCDRV_ENC_GET_DATA_FAST(par) (MCDRV_EnDat2p2GetPositionFoc(par))
#define M1_MCDRV_ENC_GET_DATA_SLOW(par) (MCDRV_EnDat2p2GetPositionFullAndSpeed(par))
#define M1_MCDRV_ENC_CLEAR(par)         (MCDRV_Endat2p2Clear(par))
#define M1_MCDRV_ENC_SET_OFFSET(par)    (MCDRV_Endat2p2SetOffset(par))

#endif  /* EnDat2.2 encoder is used. */

/* Define for EnDat3 encoder */
#if (USE_ENCODER == USE_ENCODER_ENDAT3)
#define ENDAT3_FG_IRQn                  Reserved164_IRQn
#define ENCODER_IRQHandler              Reserved164_IRQHandler
#define ENDAT3_SOURCE_CLOCK             CLOCK_GetRate(kCLOCK_Endat31fast)
#define ENDAT3_STRETCHER_CTRL_ASYNC_EN  1
#define ENDAT3_STRETCHER_CTRL_HW_STROBE_COUNTER  7

/* Example specific position/speed sensor defines */
#define M1_MCDRV_ENCODER_PERIPH_INIT()  InitEndat3()
#define M1_MCDRV_ENCODER_GET(par)       (MCDRV_Endat3DataRead(par))

/* Common position/speed sensor defines */
#define M1_MCDRV_ENC_GET_DATA_FAST(par) (MCDRV_EnDat3GetPositionFoc(par))
#define M1_MCDRV_ENC_GET_DATA_SLOW(par) (MCDRV_EnDat3GetPositionFullAndSpeed(par))
#define M1_MCDRV_ENC_CLEAR(par)         (MCDRV_Endat3Clear(par))
#define M1_MCDRV_ENC_SET_OFFSET(par)    (MCDRV_Endat3SetOffset(par))
#endif  /* EnDat3 encoder is used. */

/******************************************************************************
 * Define Analog to Digital converter macros for motor 1
 ******************************************************************************/
#define M1_MCDRV_ADC_INIT()             InitADC()
#define M1_MCDRV_ADC_GET(par)           (MCDRV_AdcGet(par))
#define M1_MCDRV_ADC_CALIB_INIT(par)    (MCDRV_CalibInit(par))
#define M1_MCDRV_ADC_CALIB(par)         (MCDRV_Curr3Ph2ShCalib(par))
#define M1_MCDRV_ADC_CALIB_SET(par)     (MCDRV_Curr3Ph2ShCalibSet(par))
/******************************************************************************
 * Global variable definitions
 ******************************************************************************/
extern mcdrv_pwm3ph_pwma_t g_sM1Pwm3ph;
extern clock_setup_t g_sClockSetup;

#if (USE_ENCODER == USE_ENCODER_ENDAT2P2)
extern mcdrv_endat2p2_t g_sM1Enc;
#endif

#if (USE_ENCODER == USE_ENCODER_ENDAT3)
extern mcdrv_endat3_t g_sM1Enc;
#endif

/*******************************************************************************
 * API
 ******************************************************************************/
#ifdef __cplusplus
extern "C" {
#endif

void MCDRV_Init_M1(void);
void InitClock(void);
void InitADC(void);
void InitTMR1(void);
void M1_InitPWM(void);
void EncoderInit(void);
void InitEndat2p2(void);
void InitEndat3(void);

void M1_OpenPWM(void);
void M1_ClosePWM(void);

#ifdef __cplusplus
}
#endif

#endif /* _MC_PERIPH_INIT_H_  */
