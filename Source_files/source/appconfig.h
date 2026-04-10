/*
*
* Copyright 2006-2015 Freescale Semiconductor, Inc.
* Copyright 2016-2026 NXP
* All rights reserved.
*
*/

#ifndef __APPCONFIG_H
#define __APPCONFIG_H

#include "mlib_FP.h"
#include "gflib_FP.h"
#include "gdflib_FP.h"
#include "gmclib_FP.h"
#include "amclib_FP.h"

// Configuraion of application running on M-core
#define ENABLE_FREEMASTER       (1)        // Enable FreeMASTER
#define FAULT_DETECTION_DISABLE (0)        // disables fault detection and keeps PWMs in off state

#define U_DCB_UNDER             (20.0F)
#define U_DCB_OVER              (60.0F)
#define I_PH_OVER               (12.0F)

#define I_MAX_SCALE             (23.57F)        /* Current scale */
#define U_DCB_MAX_SCALE         (72.93F/2)      /* DC bus voltage scale */


// Motor Parameters - TGT3-0065-60-48
#define MOTOR_PP                (3)
#define MOTOR_Rs                (0.1105F)
#define MOTOR_Ld                (0.000116467F)
#define MOTOR_Lq                (0.000134492F)
#define MOTOR_Ke                (0.058F)
#define MOTOR_Kt                (0.058F)
#define MOTOR_J                 (0.00005F)
#define MOTOR_MAX_RPM           (3000.0F)                                // rpm --- 3000 rpm at 24 V
#define MOTOR_MAX_WE            (MOTOR_MAX_RPM*2*FLOAT_PI/60*MOTOR_PP)    // rad.s^-1

// Sampling frequency 32 kHz
// Current Loop @ 100 Hz
#define KP_ID                   (0.073178374317128F)
#define KI_ID                   (0.002169662426385F)
#define KP_IQ                   (0.084503815833320F)
#define KI_IQ                   (0.002169662426385F)
// Speed Loop
#define KP_W                    (0.008620689655172F)
#define KI_W                    (0.000040409482759F)
#define UPPER_LIM_W             (10.0F)
#define LOWER_LIM_W             (-10.0F)
// Speed ZC
#define W_ZC_B0                 (0.084913194331354F)
#define W_ZC_B1                 (0.084913194331354F)
#define W_ZC_A1                 (0.830173611337292F)
// Position Loop
#define KP_TH                   (5.0F)
#define KI_TH                   (0.0F)
#define UPPER_LIM_TH            (MOTOR_MAX_WE)
#define LOWER_LIM_TH            (-MOTOR_MAX_WE)
// Feedforward
#define KFF_TH                  (0.3F)

// Scalar
#define SCALAR_VHZ_RATIO        (0.09237604F)
#define SCALAR_RAMP_UP          (0.0005F)
#define SCALAR_RAMP_DOWN        (0.0005F)

// Encoder
#define POSPE_ENC_PULSES        (1024)
#define POSPE_ENC_DIRECTION     (1)
#define POSPE_ENC_N_MIN         (0.0F)
#define POSPE_MECH_POS_GAIN     ACC32(32768.0/((POSPE_ENC_PULSES*4)/2.0))
#define POSPE_KP_GAIN           (1256.637060999999903F)
#define POSPE_KI_GAIN           (12.337005500000000F)
#define POSPE_INTEG_GAIN        (0.000009947183943F)

// Back-EMF Observer
#define BEMF_I_SCALE            (0.971204791522691F)
#define BEMF_U_SCALE            (0.260590121966601F)
#define BEMF_E_SCALE            (0.260590121966601F)
#define BEMF_WI_SCALE           (0.000035047286684F)
#define BEMF_DQ_KP_GAIN         (0.474926994537028F)
#define BEMF_DQ_KI_GAIN         (0.022989664315633F)
#define BEMF_PLL_KP_GAIN        (376.991118299999982F)
#define BEMF_PLL_KI_GAIN        (1.110330495000000F)
#define BEMF_LPF_B0             (0.009722031224119F)
#define BEMF_LPF_B1             (0.009722031224119F)
#define BEMF_LPF_A1             (0.980555937551762F)

// FreeMaster Scales
#define FRM_SCALE_W_EL_TO_N_MECH    ((60/(2*FLOAT_PI*MOTOR_PP))*1000)// (60/(2*pi*MOTOR_PP)) *1000

// 
#define RPM_TO_EL_RAD_S(x)          (x*(2*FLOAT_PI/60*MOTOR_PP))
#define REV_TO_MECH_RAD(x)          (x*(2*FLOAT_PI))

#endif /* __APPCONFIG_H */
