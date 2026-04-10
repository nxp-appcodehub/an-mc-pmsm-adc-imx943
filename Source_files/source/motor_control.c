/*
 * Copyright 2025-2026 NXP
 * All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

/******************************************************************************
 * @file    motor_control.c
 * @brief   State machine functions for motor control.
 *
 *
 *****************************************************************************/

/* Includes ------------------------------------------------------------------*/
#include "motor_control.h"

/* Private function prototypes -----------------------------------------------*/
static bool_t BemfObs_fcn(drv_t *drv);
void DemoModeCtrl(drv_t *drv);
void DemoPositionProfile(drv_t *drv);
void DemoSpeedProfile(drv_t *drv);

// motor parameters
//////////////////////////////////////////////////////////////////////////////////////////
static volatile float_t  pp             = MOTOR_PP;     // #
static volatile float_t  Rs             = MOTOR_Rs;     // Ohm
static volatile float_t  Ld             = MOTOR_Ld;     // H
static volatile float_t  Lq             = MOTOR_Lq;     // H
static volatile float_t  Ke             = MOTOR_Ke;     // Vs/rad
static volatile float_t  Kt             = MOTOR_Kt;     // Nm/A
static volatile float_t  J              = MOTOR_J;      // kg*m^2
//////////////////////////////////////////////////////////////////////////////////////////

// set FOC in RunTime
//////////////////////////////////////////////////////////////////////////////////////////
// speed PI
static volatile bool_t   set_w_PI        = FALSE;
static volatile float_t  f_w_PI          = 1.0F;        // Hz
static volatile float_t  w_w_PI          = 0.0F;
static volatile float_t  E_w_PI          = 1.0F;
static volatile float_t  Ti_w            = 0.0F;
static volatile float_t  Ti_by_w_PI      = 0.0F;
static volatile bool_t   SpeedRampOnOff  = FALSE;
// speed Zero-Cancelation
static volatile float_t  T_w_ZC          = 0.0F;        // s
// current PI
static volatile bool_t   set_i_PI        = FALSE;
static volatile float_t  f_i_PI          = 100.0F;      // Hz
static volatile float_t  w_i_PI          = 0.0F;
static volatile float_t  T_i_PI          = 0.0F;
//////////////////////////////////////////////////////////////////////////////////////////

// set Back-EMF Observer
//////////////////////////////////////////////////////////////////////////////////////////
static volatile bool_t   BemfObs_ON_OFF  = FALSE;
static volatile bool_t   set_BemfObs_SL  = FALSE;
static volatile float_t  f_BemfObs       = 200.0F;        // Hz
static volatile float_t  E_BemfObs       = 1.0F;
static volatile float_t  f_BemfObs_ATO   = 30.0F;        // Hz
static volatile float_t  E_BemfObs_ATO   = 1.0F;
static volatile float_t  f_BemfObs_LPF   = 100.0F;        // Hz
static volatile float_t  T_BemfObs_LPF   = 0.0F;
//////////////////////////////////////////////////////////////////////////////////////////


/* Public functions ----------------------------------------------------------*/
     
/****************************************
*        State machine functions        *
****************************************/
void StateInit(drv_t *drv)
{
    // state
    drv->cntrState.state    = init;
    drv->cntrState.event    = e_init;

    /* Disable PWM outputs */
    M1_ClosePWM();

    // control states
    drv->cntrState.switchAppOnOff                   = FALSE;
    drv->cntrState.switchAppOnOffState              = FALSE;
    drv->cntrState.switchFaultClear                 = FALSE;

    // calib
    drv->meas.a32_iA_raw                            = 0;
    drv->meas.a32_iB_raw                            = 0;
    drv->meas.a32_iC_raw                            = 0;
    drv->meas.a32_iA                                = 0;
    drv->meas.a32_iB                                = 0;
    drv->meas.a32_iC                                = 0;
    drv->meas.flt_iA                                = 0.0F;
    drv->meas.flt_iB                                = 0.0F;
    drv->meas.flt_iC                                = 0.0F;
    drv->meas.flt_uDCbus                            = 0.0F;
    drv->meas.calibCntr                             = 8;
    drv->meas.calibDone                             = 0;
    drv->meas.u16Sector                             = 0;
    drv->meas.ui16OffsetFiltWindow                  = drv->meas.calibCntr;
    
    // encoder init
    drv->enc_sensor.pfltSpdMeEst                    = &drv->foc.w_mech;
    drv->enc_sensor.pf16PosElEst                    = &drv->foc.f16Theta_el;
    drv->enc_sensor.pa32PosMeReal                   = &drv->foc.a32PosMeReal;

    drv->FreeMasterScale.w_el_to_n_mech             = FRM_SCALE_W_EL_TO_N_MECH;

    // init
    drv->foc.DutyCycleLimit                         = 0.57735F;  // 100 % of voltage limit with standard SVM
    drv->foc.Ts_SlowLoop                            = M1_SLOW_LOOP_TS;
    
    // current
    drv->foc.i_phase.fltA                            = 0.0F;
    drv->foc.i_phase.fltB                            = 0.0F;
    drv->foc.i_phase.fltC                            = 0.0F;

    drv->foc.i_AlBe.fltAlpha                         = 0.0F;
    drv->foc.i_AlBe.fltBeta                          = 0.0F;

    drv->foc.i_DQ.fltD                               = 0.0F;
    drv->foc.i_DQ.fltQ                               = 0.0F;

    drv->foc.i_DQ_Req.fltD                           = 0.0F;
    drv->foc.i_DQ_Req.fltQ                           = 0.0F;

    drv->foc.i_DQ_err.fltD                           = 0.0F;
    drv->foc.i_DQ_err.fltQ                           = 0.0F;

    // voltage
    drv->foc.uDCbus                                  = 0.0F;

    drv->foc.uDQReq.fltD                             = 0.0F;
    drv->foc.uDQReq.fltQ                             = 0.0F;

    drv->foc.uAlBeReq.fltAlpha                       = 0.0F;
    drv->foc.uAlBeReq.fltBeta                        = 0.0F;

    drv->foc.uAlBeReq_DCbus.f16Alpha                 = 0;
    drv->foc.uAlBeReq_DCbus.f16Beta                  = 0;

    drv->foc.PWM_ref.f16A                            = FRAC16(0.5F);
    drv->foc.PWM_ref.f16B                            = FRAC16(0.5F);
    drv->foc.PWM_ref.f16C                            = FRAC16(0.5F);
    drv->foc.SectorSVM                               = 0;

    // position
    drv->foc.thTransform.fltSin                      = 0.0F;
    drv->foc.thTransform.fltCos                      = 0.0F;
    drv->foc.Theta_el                                = 0.0F;
    drv->foc.theta_mech_Req                          = 0.0F;
    drv->foc.theta_mech_err                          = 0.0F;
    drv->foc.theta_mech_Req_old                      = 0.0F;
    
    // speed
    drv->foc.w_el                                    = 0.0F;
    drv->foc.w_el_Req_ZC                             = 0.0F;
    drv->foc.w_el_Req                                = 0.0F;
    drv->foc.w_el_err                                = 0.0F;
    
    // D-axis PI
    drv->foc.PI_d.fltPGain                           = KP_ID;
    drv->foc.PI_d.fltIGain                           = KI_ID;
    drv->foc.PI_d.fltUpperLim                        = 0.0F;
    drv->foc.PI_d.fltLowerLim                        = 0.0F;
	drv->foc.PI_d.fltIAccK_1                         = 0.0F;
    drv->foc.PI_d.fltInErrK_1                        = 0.0F;
    drv->foc.PI_d.bLimFlag                           = FALSE;
    drv->foc.PI_d_StopInteg                          = FALSE;

    // Q-axis PI
    drv->foc.PI_q.fltPGain                           = KP_IQ;
    drv->foc.PI_q.fltIGain                           = KI_IQ;
    drv->foc.PI_q.fltUpperLim                        = 0.0F;
    drv->foc.PI_q.fltLowerLim                        = 0.0F;
	drv->foc.PI_q.fltIAccK_1                         = 0.0F;
    drv->foc.PI_q.fltInErrK_1                        = 0.0F;
    drv->foc.PI_q.bLimFlag                           = FALSE;
    drv->foc.PI_q_StopInteg                          = FALSE;

    // speed PI
    drv->foc.PI_w.fltPGain                           = KP_W;
    drv->foc.PI_w.fltIGain                           = KI_W;
    drv->foc.PI_w.fltUpperLim                        = UPPER_LIM_W;
    drv->foc.PI_w.fltLowerLim                        = LOWER_LIM_W;
	drv->foc.PI_w.fltIAccK_1                         = 0.0F;
    drv->foc.PI_w.fltInErrK_1                        = 0.0F;
    drv->foc.PI_w.bLimFlag                           = FALSE;
    drv->foc.PI_w_StopInteg                          = FALSE;
    
    // Position P
    drv->foc.PI_thMech.fltPGain                      = KP_TH;
    drv->foc.PI_thMech.fltIGain                      = KI_TH;
    drv->foc.PI_thMech.fltUpperLim                   = UPPER_LIM_TH;
    drv->foc.PI_thMech.fltLowerLim                   = LOWER_LIM_TH;
    drv->foc.PI_thMech.fltIAccK_1                    = 0.0F;
    drv->foc.PI_thMech.fltInErrK_1                   = 0.0F;
    drv->foc.PI_thMech.bLimFlag                      = FALSE;
    drv->foc.PI_thMech_StopInteg                     = FALSE;
    drv->foc.dtheta_mech_Req                         = 0.0F;
    drv->foc.Th_ffK1                                 = KFF_TH;

    // speed Zero-Cancelation LPF
    drv->foc.w_LPF_ZC.sFltCoeff.fltB0                = W_ZC_B0;
    drv->foc.w_LPF_ZC.sFltCoeff.fltB1                = W_ZC_B1;
    drv->foc.w_LPF_ZC.sFltCoeff.fltA1                = W_ZC_A1;
    GDFLIB_FilterIIR1Init_FLT(&drv->foc.w_LPF_ZC);

    // speed Ramp
    drv->foc.Ramp_speed.fltRampUp                    = 1.0;
    drv->foc.Ramp_speed.fltRampDown                  = 1.0;
    drv->foc.Ramp_speed.fltState                     = 0.0F;

    // Scalar
    drv->Scalar.w_el_Req_Ramp                        = 0.0F;
    drv->Scalar.Theta_el                             = 0.0F;
    drv->Scalar.UmReq                                = 0.0F;
    drv->Scalar.VHzRatioReq                          = SCALAR_VHZ_RATIO;
    drv->Scalar.Ramp.fltRampUp                       = SCALAR_RAMP_UP;
    drv->Scalar.Ramp.fltRampDown                     = SCALAR_RAMP_DOWN;
    drv->Scalar.Ramp.fltState                        = 0.0F;
    drv->Scalar.integ.fltGain                        = M1_FAST_LOOP_TS;
    drv->Scalar.integ.fltIAccK_1                     = 0.0F;
    drv->Scalar.integ.fltInValK_1                    = 0.0F;
    drv->Scalar.integ.fltUpperLim                    =  10000;
    drv->Scalar.integ.fltLowerLim                    = -10000;
    
    // encoder
    M1_MCDRV_ENC_CLEAR(&drv->enc_sensor);

    // Back-EMF Observer
    drv->BemfObs_SL.f16_Theta_el                     = 0;
    drv->BemfObs_SL.thTransform.fltSin               = 0.0F;
    drv->BemfObs_SL.thTransform.fltCos               = 0.0F;
    drv->BemfObs_SL.i_DQ.fltD                        = 0.0F;
    drv->BemfObs_SL.i_DQ.fltQ                        = 0.0F;
    drv->BemfObs_SL.u_DQ.fltD                        = 0.0F;
    drv->BemfObs_SL.u_DQ.fltQ                        = 0.0F;
    drv->BemfObs_SL.acc32BemfErr                     = 0;
    drv->BemfObs_SL.w_el_Filt                        = 0.0F;
    drv->BemfObs_SL.Theta_el                         = 0.0F;

    drv->BemfObs_SL.BemfObs.fltIGain                 = BEMF_I_SCALE;
    drv->BemfObs_SL.BemfObs.fltUGain                 = BEMF_U_SCALE;
    drv->BemfObs_SL.BemfObs.fltEGain                 = BEMF_E_SCALE;
    drv->BemfObs_SL.BemfObs.fltWIGain                = BEMF_WI_SCALE;
    drv->BemfObs_SL.BemfObs.sCtrl.fltPGain           = BEMF_DQ_KP_GAIN;
    drv->BemfObs_SL.BemfObs.sCtrl.fltIGain           = BEMF_DQ_KI_GAIN;
    AMCLIB_PMSMBemfObsrvDQInit_A32fff(&drv->BemfObs_SL.BemfObs);

    drv->BemfObs_SL.PLL.fltPGain                     = BEMF_PLL_KP_GAIN;
    drv->BemfObs_SL.PLL.fltIGain                     = BEMF_PLL_KI_GAIN;
    drv->BemfObs_SL.PLL.fltThGain                    = M1_FAST_LOOP_TS/FLOAT_PI;
    AMCLIB_TrackObsrvInit_A32af(ACC32(0.0), &drv->BemfObs_SL.PLL);

    drv->BemfObs_SL.LPF_w_el.sFltCoeff.fltB0         = BEMF_LPF_B0;
    drv->BemfObs_SL.LPF_w_el.sFltCoeff.fltB1         = BEMF_LPF_B1;
    drv->BemfObs_SL.LPF_w_el.sFltCoeff.fltA1         = BEMF_LPF_A1;
    GDFLIB_FilterIIR1Init_FLT(&drv->BemfObs_SL.LPF_w_el);
    
    // Demo mode init
    drv->foc.Demo.SpdRamp.fltRampDown                = 0.01;
    drv->foc.Demo.SpdRamp.fltRampUp                  = 0.01;
    drv->foc.Demo.ui32PosDemoCnt                     = 0;
    drv->foc.Demo.ui32SpeedDemoCnt                   = 0;
    drv->foc.Demo.DemoMode                           = SpeedControl;

    // initial setup of application
    drv->switchSensor     = encoder;
    drv->Control_mode     = SpeedControl;

    // motor parameters
    pp = MOTOR_PP;      // #
    Rs = MOTOR_Rs;      // Ohm
    Ld = MOTOR_Ld;      // H
    Lq = MOTOR_Lq;      // H
    Ke = MOTOR_Ke;      // Vs/rad
    Kt = MOTOR_Kt;      // Nm/A
    J  = MOTOR_J;       // kg*m^2
    
    // Initialization successfully done
    drv->cntrState.event       = e_init_done;
}// end of State Init



void StateReady(drv_t *drv)
{
    /* Disable PWM outputs */    
    M1_ClosePWM();

    // state
    drv->cntrState.state       = ready;
    drv->cntrState.event       = e_ready;
}// end of State Ready



void StateCalib(drv_t *drv)
{
    bool_t CalibStatus;

    // state
    drv->cntrState.state    = calib;
    drv->cntrState.event    = e_calib;

    CalibStatus             = FALSE;

#if !FAULT_DETECTION_DISABLE
    /* Enable PWM outputs */
    M1_OpenPWM();
#endif
    
    drv->foc.PWM_ref.f16A    = FRAC16(0.5F);
    drv->foc.PWM_ref.f16B    = FRAC16(0.5F);
    drv->foc.PWM_ref.f16C    = FRAC16(0.5F);

    M1_MCDRV_PWM3PH_SET(&g_sM1Pwm3ph);
    
    M1_MCDRV_ADC_CALIB(&drv->meas);
    if(--drv->meas.calibCntr == 0U)
    {
        /* change SVM sector in range <1;6> to measure all AD channel mapping combinations */
        if(drv->foc.SectorSVM++ > 6U)
        {
            /* Write calibrated offset values */
            M1_MCDRV_ADC_CALIB_SET(&drv->meas);
            drv->meas.calibCntr    = drv->meas.ui16OffsetFiltWindow;
            drv->foc.SectorSVM     = 1U;
            CalibStatus            = TRUE;
        }
        else
        {
            drv->meas.calibCntr    = drv->meas.ui16OffsetFiltWindow;
        }
    }
    if (CalibStatus)
    {
        // Calibration successfully done
        drv->cntrState.event       = e_calib_done;
    }
}// end of State Calib

void StateRun(drv_t *drv)
{
    // state
    drv->cntrState.state       = run;
    drv->cntrState.event       = e_run;
    
    GMCLIB_Clark_FLT(&drv->foc.i_phase, &drv->foc.i_AlBe);
    
    /* BEMF observer calcualtion */
    if(BemfObs_ON_OFF)
    {
        BemfObs_fcn(drv);
    }
    
    /* Position feedback */
    switch(drv->switchSensor){
    case encoder:
        drv->foc.Theta_el         = MLIB_ConvSc_FLTsf(drv->foc.f16Theta_el, FLOAT_PI);
        drv->foc.theta_mech_Inf   = MLIB_Mul_FLT(MLIB_Conv_FLTa(drv->foc.a32PosMeReal),MLIB_Mul_FLT(2.0F,FLOAT_PI));
        drv->foc.w_el             = MLIB_Mul_FLT(drv->foc.w_mech,MOTOR_PP);
        break;
    case Bemf_SL:    
        drv->foc.Theta_el    = drv->BemfObs_SL.Theta_el;
        drv->foc.w_el        = drv->BemfObs_SL.w_el_Filt;

        if (drv->Control_mode == PositionControl)
        {
            drv->Control_mode = SpeedControl;
        }
        break;
    }
    /******************/
    /* Scalar control */
    /******************/
    switch(drv->Control_mode){
    case ScalarControl:
        /* Generating ramp based on required speed */
        drv->Scalar.w_el_Req_Ramp   = GFLIB_Ramp_FLT(drv->foc.w_el_Req, &drv->Scalar.Ramp);
        drv->Scalar.Theta_el        = GFLIB_Integrator_FLT(drv->Scalar.w_el_Req_Ramp,&drv->Scalar.integ);
        
        /* Voltage calculation for the required speed */
        drv->Scalar.UmUpperLim      = MLIB_Mul_FLT(drv->foc.DutyCycleLimit, drv->foc.uDCbus);
        drv->Scalar.UmLowerLim      = MLIB_Neg_FLT(drv->Scalar.UmUpperLim);
        drv->Scalar.UmReq           = MLIB_Mul_FLT(drv->Scalar.VHzRatioReq, MLIB_Div_FLT(drv->Scalar.w_el_Req_Ramp,MLIB_Mul_FLT(2.0F,FLOAT_PI)));
        
        if(drv->Scalar.UmReq > drv->Scalar.UmUpperLim)
        {
            drv->Scalar.UmReq = drv->Scalar.UmUpperLim;
        }
        else if(drv->Scalar.UmReq < drv->Scalar.UmLowerLim)
        {
            drv->Scalar.UmReq = drv->Scalar.UmLowerLim;
        }
        
        /* Position wrapping */
        if(drv->Scalar.Theta_el > FLOAT_PI)
        {
            drv->Scalar.integ.fltIAccK_1 = MLIB_Sub_FLT(drv->Scalar.integ.fltIAccK_1,MLIB_Mul_FLT(2.0F,FLOAT_PI));
            drv->Scalar.Theta_el       = drv->Scalar.integ.fltIAccK_1;
        }
        if(drv->Scalar.Theta_el < -FLOAT_PI)
        {
            drv->Scalar.integ.fltIAccK_1 = MLIB_Add_FLT(drv->Scalar.integ.fltIAccK_1,MLIB_Mul_FLT(2.0F,FLOAT_PI));
            drv->Scalar.Theta_el       = drv->Scalar.integ.fltIAccK_1;
        }
        
        drv->foc.uDQReq.fltD           = 0;
        drv->foc.uDQReq.fltQ           = drv->Scalar.UmReq;
        
        /* Generated position will be used for inverse Park */
        drv->foc.thTransform.fltSin = GFLIB_Sin_FLT(drv->Scalar.Theta_el);
        drv->foc.thTransform.fltCos = GFLIB_Cos_FLT(drv->Scalar.Theta_el);
        
        /* Park transformation AlBe -> dq */
        GMCLIB_Park_FLT(&drv->foc.i_AlBe, &drv->foc.thTransform, &drv->foc.i_DQ);

        break;

    /**************************/
    /* Field-Oriented Control */
    /**************************/
    case PositionControl:
    case SpeedControl:
    case CurrentControl:
        //////// Fast Loop ////////
        /* Position for current transformation from AlBe -> dq */
        drv->foc.thTransform.fltSin = GFLIB_Sin_FLT(drv->foc.Theta_el);
        drv->foc.thTransform.fltCos = GFLIB_Cos_FLT(drv->foc.Theta_el);
        
        /* Park transformation AlBe -> dq */
        GMCLIB_Park_FLT(&drv->foc.i_AlBe, &drv->foc.thTransform, &drv->foc.i_DQ);
        
        /* Current loop */
        /* Current error calculation */
        drv->foc.i_DQ_err.fltD = MLIB_Sub_FLT(drv->foc.i_DQ_Req.fltD, drv->foc.i_DQ.fltD);
        drv->foc.i_DQ_err.fltQ = MLIB_Sub_FLT(drv->foc.i_DQ_Req.fltQ, drv->foc.i_DQ.fltQ);
        
		if (drv->foc.PI_d.bLimFlag)
			drv->foc.PI_d_StopInteg = TRUE;
		else
			drv->foc.PI_d_StopInteg = FALSE;

		if (drv->foc.PI_q.bLimFlag)
			drv->foc.PI_q_StopInteg = TRUE;
		else
			drv->foc.PI_q_StopInteg = FALSE;
		
        /* PI controller saturation settings */
        drv->foc.PI_d.fltUpperLim = MLIB_Mul_FLT(drv->foc.DutyCycleLimit, drv->foc.uDCbus);
        drv->foc.PI_d.fltLowerLim = MLIB_Neg_FLT(drv->foc.PI_d.fltUpperLim);
        
		drv->foc.uDQReq.fltD = GFLIB_CtrlPIpAW_FLT(drv->foc.i_DQ_err.fltD, &drv->foc.PI_d_StopInteg, &drv->foc.PI_d);
        
        drv->foc.PI_q.fltUpperLim = GFLIB_Sqrt_FLT(drv->foc.PI_d.fltUpperLim * drv->foc.PI_d.fltUpperLim - drv->foc.uDQReq.fltD * drv->foc.uDQReq.fltD);
        drv->foc.PI_q.fltLowerLim = MLIB_Neg_FLT(drv->foc.PI_q.fltUpperLim);
        
        /* PI controller for d and q voltage */
        drv->foc.uDQReq.fltQ = GFLIB_CtrlPIpAW_FLT(drv->foc.i_DQ_err.fltQ, &drv->foc.PI_q_StopInteg, &drv->foc.PI_q);
        break;
        
    case VoltageControl:
        /* Position for current transformation from AlBe -> dq */
        if(drv->foc.uDQReq.fltQ!=0.0F)
        {
            drv->foc.thTransform.fltSin = GFLIB_Sin_FLT(drv->foc.Theta_el);
            drv->foc.thTransform.fltCos = GFLIB_Cos_FLT(drv->foc.Theta_el);
        }
        else
        {
            drv->foc.thTransform.fltSin = GFLIB_Sin_FLT(0.0F);
            drv->foc.thTransform.fltCos = GFLIB_Cos_FLT(0.0F);
        }
        
        /* Park transformation AlBe -> dq */
        GMCLIB_Park_FLT(&drv->foc.i_AlBe, &drv->foc.thTransform, &drv->foc.i_DQ);
        break;
    }

    /* Inverse Park transformation dq -> AlBe */
    GMCLIB_ParkInv_FLT(&drv->foc.uDQReq, &drv->foc.thTransform, &drv->foc.uAlBeReq);

    // DCBus ripple elimination
    GMCLIB_ElimDcBusRipFOC_F16ff(drv->foc.uDCbus, &drv->foc.uAlBeReq, &drv->foc.uAlBeReq_DCbus);

    // space vector modulation
    drv->foc.SectorSVM = GMCLIB_SvmStd_F16(&drv->foc.uAlBeReq_DCbus, &drv->foc.PWM_ref); // SVPWM 
    
    // Update PWM references
    M1_MCDRV_PWM3PH_SET(&g_sM1Pwm3ph);
    
}// end of State Run


void StateFault(drv_t *drv)
{
    // state
    drv->cntrState.state       = fault;
    drv->cntrState.event       = e_fault;

    /* Disable PWM outputs */
    M1_ClosePWM();

    // Disable user application switch
    drv->cntrState.switchAppOnOff        = FALSE;
    drv->cntrState.switchAppOnOffState   = FALSE;

    if(drv->cntrState.switchFaultClear)
    {
        drv->faults.B.Over_uDCbus        = 0;
        drv->faults.B.Under_uDCbus       = 0;
        drv->faults.B.Over_iPhA          = 0;
        drv->faults.B.Over_iPhB          = 0;
        drv->faults.B.Over_iPhC          = 0;
        drv->faults.B.Over_iHW           = 0;
        drv->faults.B.Over_uHW           = 0;
        drv->faults.B.Endat_Missing      = 0;
        
        drv->permFaults.B.Over_uDCbus    = 0;
        drv->permFaults.B.Under_uDCbus   = 0;
        drv->permFaults.B.Over_iPhA      = 0;
        drv->permFaults.B.Over_iPhB      = 0;
        drv->permFaults.B.Over_iPhC      = 0;
        drv->permFaults.B.Over_iHW       = 0;
        drv->permFaults.B.Over_uHW       = 0;
        drv->permFaults.B.Endat_Missing = 0;

        drv->cntrState.switchFaultClear  = FALSE;
        drv->cntrState.event             = e_fault_clear;
    }
}// end of State Fault

/* Slow loop state machine functions */
void StateFaultSlow()
{
    
}

void StateInitSlow()
{
    
}

void StateReadySlow()
{
    
}

void StateCalibSlow()
{
    
}

void StateRunSlow(drv_t *drv)
{
    /* Demo mode control */
    DemoModeCtrl(drv);
    
    /* Position loop */
    if (drv->Control_mode == PositionControl)
    {        
        drv->foc.theta_mech_err = MLIB_Sub_FLT(drv->foc.theta_mech_Req, drv->foc.theta_mech_Inf);
        
        /* Position P controller */
        if (drv->foc.PI_w.bLimFlag)
            drv->foc.PI_thMech_StopInteg = TRUE;
        else
            drv->foc.PI_thMech_StopInteg = FALSE;

        drv->foc.w_el_Req = GFLIB_CtrlPIpAW_FLT(drv->foc.theta_mech_err,&drv->foc.PI_thMech_StopInteg,&drv->foc.PI_thMech);

        /* Feed-forward */
        drv->foc.dtheta_mech_Req = MLIB_Div_FLT(MLIB_Sub_FLT(drv->foc.theta_mech_Req,drv->foc.theta_mech_Req_old),drv->foc.Ts_SlowLoop);
        drv->foc.theta_mech_Req_old = drv->foc.theta_mech_Req;

        drv->foc.w_el_Req_ZC     = GDFLIB_FilterIIR1_FLT(drv->foc.w_el_Req, &drv->foc.w_LPF_ZC);
        
        drv->foc.w_el_err        = MLIB_Add_FLT(MLIB_Sub_FLT(drv->foc.w_el_Req_ZC, drv->foc.w_el),MLIB_Mul_FLT(drv->foc.dtheta_mech_Req,drv->foc.Th_ffK1));
        drv->foc.i_DQ_Req.fltD   = 0.0F;

        if (drv->foc.PI_w.bLimFlag)
            drv->foc.PI_w_StopInteg = TRUE;
        else
            drv->foc.PI_w_StopInteg = FALSE;
        drv->foc.i_DQ_Req.fltQ  = GFLIB_CtrlPIpAW_FLT(drv->foc.w_el_err, &drv->foc.PI_w_StopInteg, &drv->foc.PI_w);
    }
    
    /* Speed loop */
    if(drv->Control_mode == SpeedControl)
    {
        if (SpeedRampOnOff)
            drv->foc.w_el_Req_ZC    = GFLIB_Ramp_FLT(drv->foc.w_el_Req, &drv->foc.Ramp_speed);
        else
            drv->foc.w_el_Req_ZC    = GDFLIB_FilterIIR1_FLT(drv->foc.w_el_Req, &drv->foc.w_LPF_ZC);
        
        drv->foc.w_el_err          = MLIB_Sub_FLT(drv->foc.w_el_Req_ZC, drv->foc.w_el);
        drv->foc.i_DQ_Req.fltD     = 0.0F;

        if (drv->foc.PI_w.bLimFlag)
            drv->foc.PI_w_StopInteg = TRUE;
        else
            drv->foc.PI_w_StopInteg = FALSE;
        drv->foc.i_DQ_Req.fltQ      = GFLIB_CtrlPIpAW_FLT(drv->foc.w_el_err, &drv->foc.PI_w_StopInteg, &drv->foc.PI_w);
    }
}

/* Private functions ---------------------------------------------------------*/

/*!
 * @brief   DemoMode
 *           - Demo application control
 *           - Demo duration is 12 seconds with M1_FAST_LOOP_TS set to 100 us
 *
 * @param   void
 *
 * @return  none
 */
void DemoModeCtrl(drv_t *drv)
{
    if(DemoMode_ON_OFF)
    {
        switch(drv->foc.Demo.DemoMode)
        {
        case PositionControl:
            if (!drv->foc.Demo.initDone)
            {
                drv->enc_sensor.i64RevCounter     = 0;
                drv->foc.theta_mech_Req           = 0.0F;
                drv->foc.Demo.initDone            = TRUE;
            }
            DemoPositionProfile(drv);
            break;
        default:
            drv->foc.Demo.DemoMode = SpeedControl;
        case SpeedControl:        
            if (!drv->foc.Demo.initDone)
            {
                drv->foc.Demo.initDone            = TRUE;
                drv->foc.w_el_Req                 = 0.0F;
            }
            DemoSpeedProfile(drv);
            break;
        }
    }
    else if (!DemoMode_ON_OFF && drv->foc.Demo.initDone)
    {
        drv->foc.Demo.ui32PosDemoCnt    = 0;
        drv->foc.Demo.ui32SpeedDemoCnt  = 0;
        drv->foc.Demo.initDone          = FALSE;

        drv->foc.w_el_Req               = 0.0F;
        drv->foc.theta_mech_Req         = 0.0F;
    }
}// end of DemoModeCtrl

/*!
 * @brief   DemoPositionProfile
 *           - When demo mode is enabled it changes the required position according
 *             to predefined profile
 *
 * @param   void
 *
 * @return  none
 */
void DemoPositionProfile(drv_t *drv)
{
    drv->foc.Demo.ui32PosDemoCnt++;

    if (drv->foc.Demo.ui32PosDemoCnt > 0 && drv->foc.Demo.ui32PosDemoCnt <= 1000/(M1_SLOW_LOOP_TS*10000))
    {
        drv->Control_mode = PositionControl;
        drv->switchSensor = encoder;
    }
    else if (drv->foc.Demo.ui32PosDemoCnt > 1000/(M1_SLOW_LOOP_TS*10000) && drv->foc.Demo.ui32PosDemoCnt <= 30000/(M1_SLOW_LOOP_TS*10000))
    {
        drv->foc.theta_mech_Req = REV_TO_MECH_RAD(5);
    }
    else if (drv->foc.Demo.ui32PosDemoCnt > 30000/(M1_SLOW_LOOP_TS*10000) && drv->foc.Demo.ui32PosDemoCnt <= 50000/(M1_SLOW_LOOP_TS*10000))
    {
        drv->foc.theta_mech_Req =  REV_TO_MECH_RAD(20);
    }
    else if (drv->foc.Demo.ui32PosDemoCnt > 50000/(M1_SLOW_LOOP_TS*10000) && drv->foc.Demo.ui32PosDemoCnt <= 70000/(M1_SLOW_LOOP_TS*10000))
    {
        drv->foc.theta_mech_Req =  REV_TO_MECH_RAD(-5);
    }
    else if (drv->foc.Demo.ui32PosDemoCnt > 70000/(M1_SLOW_LOOP_TS*10000) && drv->foc.Demo.ui32PosDemoCnt <= 90000/(M1_SLOW_LOOP_TS*10000))
    {
        drv->foc.theta_mech_Req = REV_TO_MECH_RAD(-10);
        drv->foc.Demo.SpdRamp.fltState = drv->foc.w_el;
    }
    else if (drv->foc.Demo.ui32PosDemoCnt > 90000/(M1_SLOW_LOOP_TS*10000) && drv->foc.Demo.ui32PosDemoCnt <= 120000/(M1_SLOW_LOOP_TS*10000))
    {
        drv->foc.theta_mech_Req = 0;
    }
    else
    {
        drv->foc.theta_mech_Req = 0;
        drv->foc.Demo.ui32PosDemoCnt = 0;
    }
}// end of DemoPositionProfile

/*!
 * @brief   DemoSpeedProfile
 *           - When demo mode is enabled it changes the required speed according
 *             to predefined profile
 *
 * @param   void
 *
 * @return  none
 */
void DemoSpeedProfile(drv_t *drv)
{
    drv->foc.Demo.ui32SpeedDemoCnt++;

    if (drv->foc.Demo.ui32SpeedDemoCnt > 0 && drv->foc.Demo.ui32SpeedDemoCnt <= 1000/(M1_SLOW_LOOP_TS*10000)){
        drv->Control_mode = SpeedControl;
        drv->switchSensor = encoder;
        drv->foc.w_el_Req = 0;
    }else if (drv->foc.Demo.ui32SpeedDemoCnt > 1000/(M1_SLOW_LOOP_TS*10000) && drv->foc.Demo.ui32SpeedDemoCnt <= 30000/(M1_SLOW_LOOP_TS*10000))
    {
        drv->foc.w_el_Req = RPM_TO_EL_RAD_S(1000);
    }
    else if (drv->foc.Demo.ui32SpeedDemoCnt > 30000/(M1_SLOW_LOOP_TS*10000) && drv->foc.Demo.ui32SpeedDemoCnt <= 50000/(M1_SLOW_LOOP_TS*10000))
    {
        drv->foc.w_el_Req = RPM_TO_EL_RAD_S(1500);
    }
    else if (drv->foc.Demo.ui32SpeedDemoCnt > 50000/(M1_SLOW_LOOP_TS*10000) && drv->foc.Demo.ui32SpeedDemoCnt <= 70000/(M1_SLOW_LOOP_TS*10000))
    {
        drv->foc.w_el_Req = RPM_TO_EL_RAD_S(-1000);
    }
    else if (drv->foc.Demo.ui32SpeedDemoCnt > 70000/(M1_SLOW_LOOP_TS*10000) && drv->foc.Demo.ui32SpeedDemoCnt <= 90000/(M1_SLOW_LOOP_TS*10000))
    {
        drv->foc.w_el_Req = RPM_TO_EL_RAD_S(-1500);
        drv->foc.Demo.SpdRamp.fltState = drv->foc.w_el_Req;
    }
    else if (drv->foc.Demo.ui32SpeedDemoCnt > 90000/(M1_SLOW_LOOP_TS*10000) && drv->foc.Demo.ui32SpeedDemoCnt <= 120000/(M1_SLOW_LOOP_TS*10000))
    {
        drv->foc.w_el_Req = GFLIB_Ramp_FLT(RPM_TO_EL_RAD_S(0), &drv->foc.Demo.SpdRamp);
    }
    else
    {
        drv->foc.w_el_Req = 0;
        drv->foc.Demo.ui32SpeedDemoCnt = 0;
    }    
    
}// end of DemoSpeedProfile


static bool_t BemfObs_fcn(drv_t *drv)
{
    drv->BemfObs_SL.thTransform.fltSin = GFLIB_Sin_FLTa((acc32_t)drv->BemfObs_SL.f16_Theta_el);
    drv->BemfObs_SL.thTransform.fltCos = GFLIB_Cos_FLTa((acc32_t)drv->BemfObs_SL.f16_Theta_el);

    GMCLIB_Park_FLT(&drv->foc.i_AlBe, &drv->BemfObs_SL.thTransform, &drv->BemfObs_SL.i_DQ);
    GMCLIB_Park_FLT(&drv->foc.uAlBeReq, &drv->BemfObs_SL.thTransform, &drv->BemfObs_SL.u_DQ);

    drv->BemfObs_SL.acc32BemfErr     = AMCLIB_PMSMBemfObsrvDQ_A32fff(&drv->BemfObs_SL.i_DQ, &drv->BemfObs_SL.u_DQ, drv->BemfObs_SL.w_el_Filt, &drv->BemfObs_SL.BemfObs);

    drv->BemfObs_SL.f16_Theta_el     = (frac16_t)AMCLIB_TrackObsrv_A32af(drv->BemfObs_SL.acc32BemfErr, &drv->BemfObs_SL.PLL);

    drv->BemfObs_SL.w_el_Filt        = GDFLIB_FilterIIR1_FLT(drv->BemfObs_SL.PLL.fltSpeed, &drv->BemfObs_SL.LPF_w_el);

    drv->BemfObs_SL.Theta_el         = MLIB_ConvSc_FLTsf(drv->BemfObs_SL.f16_Theta_el, FLOAT_PI);

    return TRUE;
}// end of BemfObs_fcn

void Calculate_Constants(drv_t *drv)
{
    if(set_w_PI)
    {
        /* Speed PI Controller setting */
        w_w_PI = f_w_PI*2*FLOAT_PI;
        drv->foc.PI_w.fltPGain = ( 2*E_w_PI *w_w_PI*J ) /(MOTOR_PP*Kt);
        Ti_w = (MOTOR_PP*Kt*drv->foc.PI_w.fltPGain) / (J*w_w_PI*w_w_PI);
        drv->foc.PI_w.fltIGain = (drv->foc.PI_w.fltPGain / Ti_w ) * drv->foc.Ts_SlowLoop;

        /* Zero cancelation */
        T_w_ZC = Ti_w;
        drv->foc.w_LPF_ZC.sFltCoeff.fltB0 =  drv->foc.Ts_SlowLoop/((2*T_w_ZC)+drv->foc.Ts_SlowLoop);
        drv->foc.w_LPF_ZC.sFltCoeff.fltB1 =  drv->foc.w_LPF_ZC.sFltCoeff.fltB0;
        drv->foc.w_LPF_ZC.sFltCoeff.fltA1 = -(drv->foc.Ts_SlowLoop-(2*T_w_ZC))/((2*T_w_ZC)+drv->foc.Ts_SlowLoop);
    }
    if(set_i_PI)
    {
        /* Current PI Controller setting */
        w_i_PI = f_i_PI*2*FLOAT_PI;
        T_i_PI = 1/w_i_PI;
        drv->foc.PI_d.fltPGain = Ld / T_i_PI;
        drv->foc.PI_d.fltIGain = (drv->foc.PI_d.fltPGain / (Ld/Rs)) * M1_FAST_LOOP_TS;
        drv->foc.PI_q.fltPGain = Lq / T_i_PI;
        drv->foc.PI_q.fltIGain = (drv->foc.PI_q.fltPGain / (Lq/Rs)) * M1_FAST_LOOP_TS;
    }
    if(set_BemfObs_SL)
    {
        drv->BemfObs_SL.BemfObs.fltIGain           = Ld/(Ld+(M1_FAST_LOOP_TS*Rs));
        drv->BemfObs_SL.BemfObs.fltUGain           = M1_FAST_LOOP_TS/(Ld+(M1_FAST_LOOP_TS*Rs));
        drv->BemfObs_SL.BemfObs.fltEGain           = drv->BemfObs_SL.BemfObs.fltUGain;
        drv->BemfObs_SL.BemfObs.fltWIGain          = (Lq*M1_FAST_LOOP_TS)/(Ld+(M1_FAST_LOOP_TS*Rs));
        drv->BemfObs_SL.BemfObs.sCtrl.fltPGain     = (2*E_BemfObs*f_BemfObs*2*FLOAT_PI*Ld)-Rs;
        drv->BemfObs_SL.BemfObs.sCtrl.fltIGain     = f_BemfObs*2*FLOAT_PI*f_BemfObs*2*FLOAT_PI*Ld* M1_FAST_LOOP_TS;

        drv->BemfObs_SL.PLL.fltPGain = 12.56637061 * E_BemfObs_ATO * f_BemfObs_ATO;
        drv->BemfObs_SL.PLL.fltIGain = MLIB_Mul_FLT(MLIB_Mul_FLT(39.4784176, MLIB_Mul_FLT(f_BemfObs_ATO, f_BemfObs_ATO)), M1_FAST_LOOP_TS);

        T_BemfObs_LPF = 1/(f_BemfObs_LPF*2*FLOAT_PI);
        drv->BemfObs_SL.LPF_w_el.sFltCoeff.fltB0 = M1_FAST_LOOP_TS/((2*T_BemfObs_LPF)+M1_FAST_LOOP_TS);
        drv->BemfObs_SL.LPF_w_el.sFltCoeff.fltB1 = drv->BemfObs_SL.LPF_w_el.sFltCoeff.fltB0;
        drv->BemfObs_SL.LPF_w_el.sFltCoeff.fltA1 = -(M1_FAST_LOOP_TS-(2*T_BemfObs_LPF))/((2*T_BemfObs_LPF)+M1_FAST_LOOP_TS);
    }
}// end of Calculate_Constants
