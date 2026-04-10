/*
 * Copyright 2025-2026 NXP
 * All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

/******************************************************************************
 * @file    motor_control.h
 * @brief   
 * 
 * 
 *
 *****************************************************************************/

#ifndef _MOTOR_CONTROL_H_
#define _MOTOR_CONTROL_H_

#include "fsl_device_registers.h"
#include "motor_control_struct.h"
#include "state_machine.h"
#include "mcdrv_adc.h"
#include "mc_periph_init.h"
#include "appconfig.h"

/* Define macros and constants */
#define T_SAMPLE        M1_FAST_LOOP_TS

// Demo app control
extern volatile bool_t DemoMode_ON_OFF;

void Calculate_Constants(drv_t *drv);

#endif /* _MOTOR_CONTROL_H_ */
