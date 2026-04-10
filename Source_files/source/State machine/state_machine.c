/*
*
* Copyright 2006-2015 Freescale Semiconductor, Inc.
* Copyright 2016-2026 NXP
* All rights reserved.
*
*/

#include "state_machine.h"

PFCN_DRV_STATES StateTable[10][5]={
    /* Actual State ->         'Init'           'Fault'         'Ready'         'Calib'         'Run'*/
    /* e_fault          */ { StateFault,     StateFault,     StateFault,     StateFault,     StateFault},
    /* e_fault_clear    */ { StateFault,     StateInit,      StateFault,     StateFault,     StateFault},
    /* e_init           */ { StateInit,      StateFault,     StateFault,     StateFault,     StateFault},
    /* e_init_done      */ { StateReady,     StateFault,     StateFault,     StateFault,     StateFault},
    /* e_ready          */ { StateFault,     StateFault,     StateReady,     StateFault,     StateFault},
    /* e_app_on         */ { StateFault,     StateFault,     StateCalib,     StateFault,     StateFault},
    /* e_calib          */ { StateFault,     StateFault,     StateFault,     StateCalib,     StateFault},
    /* e_calib_done     */ { StateFault,     StateFault,     StateFault,     StateRun,       StateFault},
    /* e_run            */ { StateFault,     StateFault,     StateFault,     StateFault,     StateRun},
    /* e_app_off        */ { StateFault,     StateFault,     StateReady,     StateInit,      StateInit}
};

PFCN_DRV_STATES StateTableSlow[5] = {StateInitSlow, StateFaultSlow, StateReadySlow, StateCalibSlow, StateRunSlow};