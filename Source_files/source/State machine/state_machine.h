/*
*
* Copyright 2006-2015 Freescale Semiconductor, Inc.
* Copyright 2016-2026 NXP
* All rights reserved.
*
*/

#ifndef _STATE_MACHINE_FRAME_H
#define _STATE_MACHINE_FRAME_H

#include "motor_control_struct.h"

typedef void (*PFCN_DRV_STATES)(drv_t *drv); /* pointer to function */
typedef void (*PFCN_VOID_STATES)(void); /* pointer to function */

extern PFCN_DRV_STATES StateTable[10][5];
extern PFCN_DRV_STATES StateTableSlow[5];

extern void StateFault();
extern void StateInit();
extern void StateReady();
extern void StateCalib();
extern void StateRun();

extern void StateFaultSlow();
extern void StateInitSlow();
extern void StateReadySlow();
extern void StateCalibSlow();
extern void StateRunSlow();

#endif //_STATE_MACHINE_FRAME_H
