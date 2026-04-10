/*
*
* Copyright 2006-2015 Freescale Semiconductor, Inc.
* Copyright 2016-2026 NXP
* All rights reserved.
*
*/

#ifndef _MOTOR_CONTROL_STRUCT_H_
#define _MOTOR_CONTROL_STRUCT_H_

#include "mcdrv_adc.h"
#include "appconfig.h"
#include "mcdrv_endat2p2.h"
#include "mcdrv_endat3.h"
#include "mc_periph_init.h"

typedef enum
{
    ScalarControl               = 0,
    VoltageControl              = 1,
    CurrentControl              = 2,
    SpeedControl                = 3,
    PositionControl             = 4
} control_mode_t;

typedef struct
{
    frac16_t                            f16_Theta_el;
    GMCLIB_2COOR_SINCOS_T_FLT           thTransform;
    GMCLIB_2COOR_DQ_T_FLT               i_DQ;
    GMCLIB_2COOR_DQ_T_FLT               u_DQ;
    AMCLIB_BEMF_OBSRV_DQ_T_FLT          BemfObs;
    acc32_t                             acc32BemfErr;
    AMCLIB_TRACK_OBSRV_T_FLT            PLL;
    GDFLIB_FILTER_IIR1_T_FLT            LPF_w_el;
    float_t                             w_el_Filt;
    float_t                             Theta_el;
} bemf_obs_sl_t;

typedef struct
{
    GFLIB_RAMP_T_FLT                    SpdRamp;
    uint32_t                            ui32SpeedDemoCnt;
    uint32_t                            ui32PosDemoCnt;
    control_mode_t                      DemoMode;
    bool_t                              initDone;
} demo_t;

typedef struct
{
    GFLIB_RAMP_T_FLT                    Ramp;
    float_t                             w_el_Req_Ramp;
    GFLIB_INTEGRATOR_T_FLT              integ;
    float_t                             Theta_el;
    float_t                             UmReq;
    float_t                             UmUpperLim;
    float_t                             UmLowerLim;
    float_t                             VHzRatioReq;
} scalar_t;

typedef struct
{
    GMCLIB_3COOR_T_FLT                  i_phase;
    GMCLIB_2COOR_ALBE_T_FLT             i_AlBe;
    GMCLIB_2COOR_DQ_T_FLT               i_DQ;
    GMCLIB_2COOR_DQ_T_FLT               i_DQ_Req;
    GMCLIB_2COOR_DQ_T_FLT               i_DQ_err;
    float_t                             iDCbus;
    float_t                             uDCbus;
    GMCLIB_2COOR_DQ_T_FLT               uDQReq;
    GMCLIB_2COOR_ALBE_T_FLT             uAlBeReq;
    GMCLIB_2COOR_ALBE_T_F16             uAlBeReq_DCbus;
    GMCLIB_3COOR_T_F16                  PWM_ref;
    uint16_t                            SectorSVM;
    float_t                             DutyCycleLimit;
    GFLIB_CTRL_PI_P_AW_T_FLT            PI_d;
    bool_t                              PI_d_StopInteg;
    GFLIB_CTRL_PI_P_AW_T_FLT            PI_q;
    bool_t                              PI_q_StopInteg;
    float_t                             Ts_SlowLoop;
    float_t                             w_el_Req_ZC;
    GDFLIB_FILTER_IIR1_T_FLT            w_LPF_ZC;
    GFLIB_RAMP_T_FLT                    Ramp_speed;
    float_t                             w_el_Req;
    float_t                             w_el_err;
    float_t                             w_el;
    float_t                             w_mech;
    GFLIB_CTRL_PI_P_AW_T_FLT            PI_w;
    bool_t                              PI_w_StopInteg;
    GFLIB_CTRL_PI_P_AW_T_FLT            PI_thMech;
    bool_t                              PI_thMech_StopInteg;
    float_t                             theta_mech_Inf;
    acc32_t                             a32PosMeReal;
    float_t                             theta_mech_Req;
    float_t                             theta_mech_err;
    float_t                             theta_mech_Req_old;
    float_t                             dtheta_mech_Req;
    float_t                             Th_ffK1;
    GMCLIB_2COOR_SINCOS_T_FLT           thTransform;
    float_t                             Theta_el;
    frac16_t                            f16Theta_el;
    demo_t                              Demo;
} foc_t;

typedef enum
{
    encoder                       = 0,
    Bemf_SL                       = 1
} switch_sensor_t;

typedef struct
{
    float_t    w_el_to_n_mech;
} freemaster_scale_t;

typedef enum {
    init            = 0,
    fault           = 1,
    ready           = 2,
    calib           = 3,
    run             = 4
} app_states_t;

typedef enum {
    e_fault         = 0,
    e_fault_clear   = 1,
    e_init          = 2,
    e_init_done     = 3,
    e_ready         = 4,
    e_app_on        = 5,
    e_calib         = 6,
    e_calib_done    = 7,
    e_run           = 8,
    e_app_off       = 9
} app_events_t;

typedef struct
{
    app_states_t                    state;
    app_events_t                    event;
    bool_t                          switchAppOnOff;
    bool_t                          switchAppOnOffState;
    bool_t                          switchFaultClear;
} cntr_state_t;

typedef union
{
    uint16_t R;
    struct
    {
        uint16_t Endat_Missing          :1;
        uint16_t Over_uDCbus            :1;
        uint16_t Under_uDCbus           :1;
        uint16_t Over_iPhA              :1;
        uint16_t Over_iPhB              :1;
        uint16_t Over_iPhC              :1;
        uint16_t Over_iHW               :1;
        uint16_t Over_uHW               :1;
        uint16_t : 8;
    } B;
} faults_t;

typedef struct
{
    foc_t                           foc;
    control_mode_t                  Control_mode;
    adc_sensor_t                     meas;
#if(USE_ENCODER == USE_ENCODER_ENDAT2P2)
    mcdrv_endat2p2_t                enc_sensor;
#endif
#if(USE_ENCODER == USE_ENCODER_ENDAT3)
    mcdrv_endat3_t                  enc_sensor;
#endif
    faults_t                        faults;
    faults_t                        permFaults;
    cntr_state_t                    cntrState;
    switch_sensor_t                 switchSensor;
    freemaster_scale_t              FreeMasterScale;
    scalar_t                        Scalar;
    bemf_obs_sl_t                   BemfObs_SL;
} drv_t;

#endif /* _MOTOR_CONTROL_STRUCT_H_  */