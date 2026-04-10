/*
 * Copyright 2016, Freescale Semiconductor, Inc.
 * Copyright 2016-2026 NXP
 * All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "mc_periph_init.h"

/*******************************************************************************
 * Variables
 ******************************************************************************/

/* Structure for 3-phase PWM MC driver */
mcdrv_pwm3ph_pwma_t g_sM1Pwm3ph;

/* Clock setup structure */
clock_setup_t g_sClockSetup;

/* Drive parameters */
extern drv_t              drv;

/*******************************************************************************
 * Code
 ******************************************************************************/

/*!
 * @brief   void MCDRV_Init_M1(void)
 *           - Motor control driver main initialization
 *           - Calls initialization functions of peripherals required for motor
 *             control functionality
 *
 * @param   void
 *
 * @return  none
 */
void MCDRV_Init_M1(void)
{
    /* Init application clock dependent variables */
    InitClock();

    /* Init TMR1 (slow loop counter) */
    M1_MCDRV_TMR_SLOWLOOP_INIT();

    /* 6-channel PWM peripheral init for M1 */
    M1_MCDRV_PWM_PERIPH_INIT();
    
    /* Initialize ADC */
    M1_MCDRV_ADC_INIT();

    /* Init Encoder (EnDat3 or EnDat2.2) */
    M1_MCDRV_ENCODER_PERIPH_INIT();
}


/*!
 *     @brief Function initializes all ADC channels.
 *     @note  none
 *
 *  @return none
 */

void InitADC(void)
{
    uint32_t tmp_BLK_CTRL_ADC_TRIG_words = 0;
    uint32_t tmp_BLK_CTRL_ADC_TRIG = 0;

    /* Enable external trigger in BLK_CTRL_AONMIX*/
    SCMI_MiscControlGet(SM_PLATFORM_A2P, DEV_SM_CTRL_ADC_TRIGGER, 
                                      &tmp_BLK_CTRL_ADC_TRIG_words, &tmp_BLK_CTRL_ADC_TRIG);

    tmp_BLK_CTRL_ADC_TRIG |= BLK_CTRL_NS_AONMIX_ADC_TRIG_trg_neg_sel(0b0);
    tmp_BLK_CTRL_ADC_TRIG |= BLK_CTRL_NS_AONMIX_ADC_TRIG_trg_enable(0b1); // Enable normal conversion start trigger

    // Set control 26 to 1
    SCMI_MiscControlSet(SM_PLATFORM_A2P, DEV_SM_CTRL_ADC_TRIGGER, tmp_BLK_CTRL_ADC_TRIG_words, &tmp_BLK_CTRL_ADC_TRIG);

    /* Power down ADC */
    ADC->MCR &= ~ADC_MCR_PWDN_MASK;

    /* Set calibration parameters */
    ADC->MCR &= ~ADC_MCR_TSAMP_MASK;    // Sample time
    ADC->MCR |= ADC_MCR_NRSMPL(3U);     // 512 calibration samples
    ADC->MCR |= ADC_MCR_AVGEN(1U);      // Enable averaging
    ADC->MCR |= ADC_MCR_ADCLKSE(1U);    // ADC clock = bus clock

    /* Start calibration */
    ADC->MCR |= ADC_MCR_CALSTART(1U);

    /* Wait for calibration to complete */    
    SDK_DelayAtLeastUs(10000U, SystemCoreClock);

    /* Configure ADC operation mode */
    ADC->MCR &= ~ADC_MCR_MODE_MASK;     // One-Shot operation mode
    ADC->MCR |= ADC_MCR_OWREN(1U);      // Enable overwrite 
    ADC->MCR |= ADC_MCR_WLSIDE(1U);     // Write left side
    ADC->MCR |= ADC_MCR_EDGE(1U);       // Rising edge trigger
    ADC->MCR |= ADC_MCR_TRGEN(1U);      // External trigger enabled

    /* Enable ADC channels: 0-2 and 7 */
    ADC->NCMR0 = 0x87;

    /* Set sampling time */
    ADC->CTR0 = ADC_CTR0_INPSAMP(8U);

    /* Enable end-of-chain interrupt */
    ADC->IMR = ADC_IMR_MSKECH(1U);

    /* Clear interrupt flags */
    ADC->ISR = 0x0F;
    ADC->CEOCFR0 = 0xFFFF;

    /* Configure and enable ADC interrupt */
    NVIC_SetPriority(ADC_EOC_IRQn, 0U);
    NVIC_EnableIRQ(ADC_EOC_IRQn);
    
    M1_MCDRV_ADC_CALIB_INIT(&drv.meas);
}

/*!
 * @brief      Core, bus, flash clock setup
 *
 * @param      void
 *
 * @return     none
 */
void InitClock(void)
{
    uint32_t ui32CyclesNumber = 0U;

    /* Calculate clock dependant variables for PMSM control algorithm */
    g_sClockSetup.ui32FastPeripheralClock = 133000000U;
    g_sClockSetup.ui32CpuFrequency = 800000000U;


    /* Parameters for motor M1 */
    g_sClockSetup.ui16M1PwmFreq   = M1_PWM_FREQ; /* 32 kHz */
    g_sClockSetup.ui16M1PwmModulo = (g_sClockSetup.ui32FastPeripheralClock) / g_sClockSetup.ui16M1PwmFreq;
    ui32CyclesNumber = ((M1_PWM_DEADTIME * (g_sClockSetup.ui32FastPeripheralClock / 1000000U)) / 1000U);
    g_sClockSetup.ui16M1PwmDeadTime   = ui32CyclesNumber;
    g_sClockSetup.ui16M1SpeedLoopFreq = M1_SPEED_LOOP_FREQ; /* 4kHz */
}

/*!
 * @brief   void InitTMR1(void)
 *           - Initialization of the TMR1 peripheral
 *           - Performs slow control loop counter
 *
 * @param   void
 *
 * @return  none
 */
void InitTMR1(void)
{
    uint16_t ui16SpeedLoopFreq       = g_sClockSetup.ui16M1SpeedLoopFreq;
    uint32_t ui32FastPeripheralClock = g_sClockSetup.ui32FastPeripheralClock;
    uint16_t ui16CompareReg          = (ui32FastPeripheralClock / (16U * ui16SpeedLoopFreq));

    /* TMR0_CTRL: CM=0,PCS=0,SCS=0,ONCE=0,LENGTH=1,DIR=0,COINIT=0,OUTMODE=0 */
    /* Stop all functions of the timer */
    TMR1->CHANNEL[0].CTRL = 0x20;

    /* TMR0_SCTRL: TCF=0,TCFIE=0,TOF=0,TOFIE=0,IEF=0,IEFIE=0,IPS=0,INPUT=0,
    Capture_Mode=0,MSTR=0,EEOF=0,VAL=0,FORCE=0,OPS=0,OEN=0 */
    TMR1->CHANNEL[0].SCTRL = 0x00;
    TMR1->CHANNEL[0].LOAD  = 0x00; /* Reset load register */

    TMR1->CHANNEL[0].COMP1  = ui16CompareReg; /* Set up compare 1 register */
    TMR1->CHANNEL[0].CMPLD1 = ui16CompareReg; /* Also set the compare preload register */

    /* TMR0_CSCTRL: DBG_EN=0,FAULT=0,ALT_LOAD=0,ROC=0,TCI=0,UP=0,OFLAG=0,TCF2EN=0,TCF1EN=1,
    TCF2=0,TCF1=0,CL2=0,CL1=1 */
    /* Enable compare 1 interrupt and compare 1 preload*/
    TMR1->CHANNEL[0].CSCTRL = 0x41;
    TMR1->CHANNEL[0].CSCTRL |= TMR_CSCTRL_DBG_EN(1U);

    /* Primary Count Source to IP_bus_clk */
    TMR1->CHANNEL[0].CTRL |= TMR_CTRL_PCS(0x0C); /* Frequency = IP_bus clock/PCS */

    /* Reset counter register */
    TMR1->CHANNEL[0].CNTR = 0x00;

    /* Run counter */
    TMR1->CHANNEL[0].CTRL |= TMR_CTRL_CM(0x01);

    /* Enable & setup interrupt from QTMR1 */
    EnableIRQ(TMR1_IRQn);
    NVIC_SetPriority(TMR1_IRQn, 2U);

}

/*!
 * @brief   void M1_InitPWM(void)
 *           - Initialization of the eFlexPWMA peripheral for motor M1
 *           - 3-phase center-aligned PWM
 *
 * @param   void
 *
 * @return  none
 */
void M1_InitPWM(void)
{
    /* PWM base pointer (affects the entire initialization) */
    PWM_Type *PWMBase = (PWM_Type *)PWM2;

    /* Full cycle reload */
    PWMBase->SM[0].CTRL |= PWM_CTRL_FULL_MASK;
    PWMBase->SM[1].CTRL |= PWM_CTRL_FULL_MASK;
    PWMBase->SM[2].CTRL |= PWM_CTRL_FULL_MASK;
    
    /* Value register initial values, duty cycle 50% */
    /* Initial counter value */
    PWMBase->SM[0].INIT = PWM_INIT_INIT((uint16_t)(-(g_sClockSetup.ui16M1PwmModulo / 2)));
    PWMBase->SM[1].INIT = PWM_INIT_INIT((uint16_t)(-(g_sClockSetup.ui16M1PwmModulo / 2)));
    PWMBase->SM[2].INIT = PWM_INIT_INIT((uint16_t)(-(g_sClockSetup.ui16M1PwmModulo / 2)));

    /* Maximal counter value */
    PWMBase->SM[0].VAL1 = PWM_VAL1_VAL1((uint16_t)((g_sClockSetup.ui16M1PwmModulo / 2) - 1));
    PWMBase->SM[1].VAL1 = PWM_VAL1_VAL1((uint16_t)((g_sClockSetup.ui16M1PwmModulo / 2) - 1));
    PWMBase->SM[2].VAL1 = PWM_VAL1_VAL1((uint16_t)((g_sClockSetup.ui16M1PwmModulo / 2) - 1));

    /* 50 % duty cycle */
    PWMBase->SM[0].VAL2 = PWM_VAL2_VAL2((uint16_t)(-(g_sClockSetup.ui16M1PwmModulo / 4)));
    PWMBase->SM[1].VAL2 = PWM_VAL2_VAL2((uint16_t)(-(g_sClockSetup.ui16M1PwmModulo / 4)));
    PWMBase->SM[2].VAL2 = PWM_VAL2_VAL2((uint16_t)(-(g_sClockSetup.ui16M1PwmModulo / 4)));

    /* 50 % duty cycle */
    PWMBase->SM[0].VAL3 = PWM_VAL3_VAL3((uint16_t)(g_sClockSetup.ui16M1PwmModulo / 4));
    PWMBase->SM[1].VAL3 = PWM_VAL3_VAL3((uint16_t)(g_sClockSetup.ui16M1PwmModulo / 4));
    PWMBase->SM[2].VAL3 = PWM_VAL3_VAL3((uint16_t)(g_sClockSetup.ui16M1PwmModulo / 4));


    PWMBase->SM[0].VAL0 = PWM_VAL0_VAL0((uint16_t)(0));
    PWMBase->SM[1].VAL0 = PWM_VAL0_VAL0((uint16_t)(0));
    PWMBase->SM[2].VAL0 = PWM_VAL0_VAL0((uint16_t)(0));
    
    /* ADC triggering after full-cycle reload */
    PWMBase->SM[0].VAL4 = PWM_VAL4_VAL4((uint16_t)(-(g_sClockSetup.ui16M1PwmModulo / 2) + g_sClockSetup.ui16M1PwmDeadTime / 2)); // trigger for ADC measurement
    PWMBase->SM[1].VAL4 = PWM_VAL4_VAL4((uint16_t)(-(g_sClockSetup.ui16M1PwmModulo / 2))); 
    PWMBase->SM[2].VAL4 = PWM_VAL4_VAL4((uint16_t)(-(g_sClockSetup.ui16M1PwmModulo / 2)));

    PWMBase->SM[0].VAL5 = PWM_VAL5_VAL5((uint16_t)(0));
    PWMBase->SM[1].VAL5 = PWM_VAL5_VAL5((uint16_t)(0));
    PWMBase->SM[2].VAL5 = PWM_VAL5_VAL5((uint16_t)(0));

    /* PWM sub-module triggers */
    PWMBase->SM[0].TCTRL |= PWM_TCTRL_OUT_TRIG_EN(1 << 4); // submodule 0 trigger 0 on VAL4 enabled for ADC trigger
    PWMBase->SM[1].TCTRL |= PWM_TCTRL_OUT_TRIG_EN(1 << 4); // submodule 1 trigger 0 on VAL4 enabled for EnDat trigger
    
    /* Set dead-time register */
    PWMBase->SM[0].DTCNT0 = PWM_DTCNT0_DTCNT0(g_sClockSetup.ui16M1PwmDeadTime);
    PWMBase->SM[1].DTCNT0 = PWM_DTCNT0_DTCNT0(g_sClockSetup.ui16M1PwmDeadTime);
    PWMBase->SM[2].DTCNT0 = PWM_DTCNT0_DTCNT0(g_sClockSetup.ui16M1PwmDeadTime);
    PWMBase->SM[0].DTCNT1 = PWM_DTCNT1_DTCNT1(g_sClockSetup.ui16M1PwmDeadTime);
    PWMBase->SM[1].DTCNT1 = PWM_DTCNT1_DTCNT1(g_sClockSetup.ui16M1PwmDeadTime);
    PWMBase->SM[2].DTCNT1 = PWM_DTCNT1_DTCNT1(g_sClockSetup.ui16M1PwmDeadTime);

    /* Channels A and B disabled when fault 0 occurs */
    PWMBase->SM[0].DISMAP[0] = ((PWMBase->SM[0].DISMAP[0] & ~PWM_DISMAP_DIS0A_MASK) | PWM_DISMAP_DIS0A(0x1));
    PWMBase->SM[1].DISMAP[0] = ((PWMBase->SM[0].DISMAP[0] & ~PWM_DISMAP_DIS0A_MASK) | PWM_DISMAP_DIS0A(0x1));
    PWMBase->SM[2].DISMAP[0] = ((PWMBase->SM[0].DISMAP[0] & ~PWM_DISMAP_DIS0A_MASK) | PWM_DISMAP_DIS0A(0x1));
    PWMBase->SM[0].DISMAP[0] = ((PWMBase->SM[0].DISMAP[0] & ~PWM_DISMAP_DIS0B_MASK) | PWM_DISMAP_DIS0B(0x1));
    PWMBase->SM[1].DISMAP[0] = ((PWMBase->SM[0].DISMAP[0] & ~PWM_DISMAP_DIS0B_MASK) | PWM_DISMAP_DIS0B(0x1));
    PWMBase->SM[2].DISMAP[0] = ((PWMBase->SM[0].DISMAP[0] & ~PWM_DISMAP_DIS0B_MASK) | PWM_DISMAP_DIS0B(0x1));

    /* Modules one and two gets clock from module zero */
    PWMBase->SM[1].CTRL2 = (PWMBase->SM[1].CTRL2 & ~PWM_CTRL2_CLK_SEL_MASK) | PWM_CTRL2_CLK_SEL(0x2);
    PWMBase->SM[2].CTRL2 = (PWMBase->SM[2].CTRL2 & ~PWM_CTRL2_CLK_SEL_MASK) | PWM_CTRL2_CLK_SEL(0x2);

    /* Master reload active for modules one and two */
    PWMBase->SM[1].CTRL2 |= PWM_CTRL2_RELOAD_SEL_MASK;
    PWMBase->SM[2].CTRL2 |= PWM_CTRL2_RELOAD_SEL_MASK;

    /* Master sync active for modules one and two */
    PWMBase->SM[1].CTRL2 = (PWMBase->SM[1].CTRL2 & ~PWM_CTRL2_INIT_SEL_MASK) | PWM_CTRL2_INIT_SEL(0x2);
    PWMBase->SM[2].CTRL2 = (PWMBase->SM[2].CTRL2 & ~PWM_CTRL2_INIT_SEL_MASK) | PWM_CTRL2_INIT_SEL(0x2);

    /* Fault 0 (over-current) active in logic level 0, Fault 1 (over-voltage) active in logic level 1, 
       both with automatic clearing */
    PWMBase->FCTRL = (PWMBase->FCTRL & ~PWM_FCTRL_FLVL_MASK) | PWM_FCTRL_FLVL(0x2);
    PWMBase->FCTRL = (PWMBase->FCTRL & ~PWM_FCTRL_FAUTO_MASK) | PWM_FCTRL_FAUTO(0x3);

    /* Clear fault flags */
    PWMBase->FSTS = (PWMBase->FSTS & ~PWM_FSTS_FFLAG_MASK) | PWM_FSTS_FFLAG(0xF);

    /* PWMs are re-enabled at PWM full cycle */
    PWMBase->FSTS = (PWMBase->FSTS & ~PWM_FSTS_FFULL_MASK) | PWM_FSTS_FFULL(0x1);

    /* PWM fault filter - 5 Fast peripheral clocks sample rate, 5 agreeing
       samples to activate */
    PWMBase->FFILT = (PWMBase->FFILT & ~PWM_FFILT_FILT_PER_MASK) | PWM_FFILT_FILT_PER(5);
    PWMBase->FFILT = (PWMBase->FFILT & ~PWM_FFILT_FILT_CNT_MASK) | PWM_FFILT_FILT_CNT(5);
    
    /* Start PWMs (set load OK flags and run) */
    PWMBase->MCTRL = (PWMBase->MCTRL & ~PWM_MCTRL_CLDOK_MASK) | PWM_MCTRL_CLDOK(0xF);
    PWMBase->MCTRL = (PWMBase->MCTRL & ~PWM_MCTRL_LDOK_MASK) | PWM_MCTRL_LDOK(0xF);
    PWMBase->MCTRL = (PWMBase->MCTRL & ~PWM_MCTRL_RUN_MASK) | PWM_MCTRL_RUN(0x0);
    
    /* Initialize MC driver */
    g_sM1Pwm3ph.pui32PwmBaseAddress = (PWM_Type *)PWMBase;

    g_sM1Pwm3ph.ui16PhASubNum = 0U; /* PWMA phase A sub-module number */
    g_sM1Pwm3ph.ui16PhBSubNum = 1U; /* PWMA phase B sub-module number */
    g_sM1Pwm3ph.ui16PhCSubNum = 2U; /* PWMA phase C sub-module number */

    g_sM1Pwm3ph.ui16FaultFixNum = M1_FAULT_OC_NUM; /* PWMA fixed-value over-current fault number */
    g_sM1Pwm3ph.ui16FaultAdjNum = M1_FAULT_OC_NUM; /* PWMA adjustable over-current fault number */
    g_sM1Pwm3ph.ui16FaultFixNumOV = M1_FAULT_OV_NUM; /* PWMA fixed-value over-voltage fault number */
}

#if (USE_ENCODER == USE_ENCODER_ENDAT3)
/*!
 * @brief   void InitEndat3(void)
 *           - Initialization of the EnDat3 peripheral for motor M1
 *
 * @param   void
 *
 * @return  none
 */
void InitEndat3(void)
{
    status_t retVal;
    
    uint32_t tmp_BLK_CTRL_DIAG_ENCODER_MUX_SEL_words = 0;
    uint32_t tmp_BLK_CTRL_DIAG_ENCODER_MUX_SEL = 0;
    uint32_t tmp_BLK_CTRL_ENDAT_STRETCHER_CTRL_words = 0;
    uint32_t tmp_BLK_CTRL_ENDAT_STRETCHER_CTRL = 0;

    /* Set base pointer used in the EnDat3 MC driver */
    drv.enc_sensor.pui32EnDat3BaseAddress = (ENDAT3_Type *)ENDAT3;

    /* EnDat3.0 200MHz */
    clk_t endat3Clk_rxtx = {
    .clkId = kCLOCK_Endat31fast,
    .pclkId = kCLOCK_Syspll1dfs1div2, /* 400 MHz */
    .rate = 200000000UL,
    .clkRoundOpt = SCMI_CLOCK_ROUND_AUTO,
    };

    clk_t endat3Clk_sys = {
    .clkId = kCLOCK_Endat31slow,
    .pclkId = kCLOCK_Syspll1dfs1div2, /* 400 MHz */
    .rate = 100000000UL,
    .clkRoundOpt = SCMI_CLOCK_ROUND_AUTO,
    };


    CLOCK_SetParent(&endat3Clk_rxtx);
    CLOCK_SetRate(&endat3Clk_rxtx);
    CLOCK_EnableClock(endat3Clk_rxtx.clkId);

    CLOCK_SetParent(&endat3Clk_sys);
    CLOCK_SetRate(&endat3Clk_sys);
    CLOCK_EnableClock(endat3Clk_sys.clkId);

    /* Select top connector on the IMX94BB board */
    SCMI_MiscControlGet(SM_PLATFORM_A2P, DEV_SM_CTRL_ENC_DIAG_MUX_SEL, 
                                        &tmp_BLK_CTRL_DIAG_ENCODER_MUX_SEL_words,
                                        &tmp_BLK_CTRL_DIAG_ENCODER_MUX_SEL);
    tmp_BLK_CTRL_DIAG_ENCODER_MUX_SEL |= 
        BLK_CTRL_WAKEUPMIX_DIAG_ENCODER_MUX_SEL_diag_enc2_sel(DIG_ENCODER_MUX_ENDAT3);
    SCMI_MiscControlSet(SM_PLATFORM_A2P, DEV_SM_CTRL_ENC_DIAG_MUX_SEL, 
        tmp_BLK_CTRL_DIAG_ENCODER_MUX_SEL_words, &tmp_BLK_CTRL_DIAG_ENCODER_MUX_SEL);


    /* Connect FlexPWM2_SM1_trig0 -> EnDat3_HW_Strobe trigger*/
    XBAR_SetSignalsConnection(kXBAR1_InputFlexpwm2Mux0Trigger1, kXBAR1_OutputEndat3HwStrobe);

    SCMI_MiscControlGet(SM_PLATFORM_A2P, DEV_SM_CTRL_ENDAT_STRETCH_CTRL, 
                                        &tmp_BLK_CTRL_ENDAT_STRETCHER_CTRL_words,
                                        &tmp_BLK_CTRL_ENDAT_STRETCHER_CTRL);
    tmp_BLK_CTRL_ENDAT_STRETCHER_CTRL &= ~(BLK_CTRL_WAKEUPMIX_ENDAT_STRETCHER_CTRL_endat3p0_hw_strobe_value_MASK << BLK_CTRL_WAKEUPMIX_ENDAT_STRETCHER_CTRL_endat3p0_hw_strobe_value_SHIFT);
    tmp_BLK_CTRL_ENDAT_STRETCHER_CTRL |= BLK_CTRL_WAKEUPMIX_ENDAT_STRETCHER_CTRL_endat3p0_hw_strobe_value(ENDAT3_STRETCHER_CTRL_HW_STROBE_COUNTER);
    tmp_BLK_CTRL_ENDAT_STRETCHER_CTRL |= BLK_CTRL_WAKEUPMIX_ENDAT_STRETCHER_CTRL_endat3p0_hw_strobe_ctrl(1);
    tmp_BLK_CTRL_ENDAT_STRETCHER_CTRL |= BLK_CTRL_WAKEUPMIX_ENDAT_STRETCHER_CTRL_endat3p0_async_en(1);
    tmp_BLK_CTRL_ENDAT_STRETCHER_CTRL |= BLK_CTRL_WAKEUPMIX_ENDAT_STRETCHER_CTRL_endat3p0_pol_sel(1);
    SCMI_MiscControlSet(SM_PLATFORM_A2P, DEV_SM_CTRL_ENDAT_STRETCH_CTRL, 
        tmp_BLK_CTRL_ENDAT_STRETCHER_CTRL_words, &tmp_BLK_CTRL_ENDAT_STRETCHER_CTRL);

    /* Set master clock to 12.5Mbps - the default data transfer rate of ECN1325 EnDat3 encoder */
    ENDAT3_RxTxClkConfig(drv.enc_sensor.pui32EnDat3BaseAddress, ENDAT3_SOURCE_CLOCK, ENDAT3_RXTX_RATE_12_5MBPS, 0);

    /*  Check the communication is working */
    if (ENDAT3_FG_Hello(drv.enc_sensor.pui32EnDat3BaseAddress) == kStatus_Success)
    {
        /* Encoder data transfer rate is 12.5Mbps */    
        /* Switch the encoder data transfer rate to 25Mbps */
        retVal = ENDAT3_FG_Rate(drv.enc_sensor.pui32EnDat3BaseAddress, ENDAT3_RXTX_RATE_25MBPS);
        if (retVal != kStatus_Success) 
        {
            /* Failed to switch to 25Mbps */
            return;
        }

        SDK_DelayAtLeastUs(20U, SystemCoreClock);

        /* Change master clock to 25Mbps */
        ENDAT3_RxTxClkConfig(drv.enc_sensor.pui32EnDat3BaseAddress, ENDAT3_SOURCE_CLOCK, ENDAT3_RXTX_RATE_25MBPS,  0);

        SDK_DelayAtLeastUs(20U, SystemCoreClock);    

        if (ENDAT3_FG_Hello(drv.enc_sensor.pui32EnDat3BaseAddress) != kStatus_Success)
        {
            /* Failed to switch to 25Mbps */
            return;
        }
    }
    else 
    {
        /* Actual encoder data transfer rate is 25Mbps, change master clock to the same clock (25Mbps) */  
        ENDAT3_RxTxClkConfig(drv.enc_sensor.pui32EnDat3BaseAddress, ENDAT3_SOURCE_CLOCK, ENDAT3_RXTX_RATE_25MBPS,  0);

        SDK_DelayAtLeastUs(20U, SystemCoreClock);

        if (ENDAT3_FG_Hello(drv.enc_sensor.pui32EnDat3BaseAddress) != kStatus_Success)
        {
            /* Communication was not established. */
            return;
        }
    }

    /* Set number of pole-pairs */
    drv.enc_sensor.ui16Pp = MOTOR_PP;
    drv.enc_sensor.fltSampleFreqSlow = M1_SPEED_LOOP_FREQ;

    /* Enable the FG_IRQ0 when HPF received */
    ENDAT3_FG_IRQ_Enable_With_FIxM_Frame_Count(drv.enc_sensor.pui32EnDat3BaseAddress, 0, 1);

    /* Enable EnDat3 HW trigger */
    ENDAT3_HW_Strobe_Enable(drv.enc_sensor.pui32EnDat3BaseAddress);

    /* Enable interrupt for EnDat3 event */
    NVIC_EnableIRQ(ENDAT3_FG_IRQn);
    NVIC_SetPriority(ENDAT3_FG_IRQn, 0U);
}
#endif  /* EnDat3 encoder is used. */


#if (USE_ENCODER == USE_ENCODER_ENDAT2P2)
/*!
 * @brief      Init EnDat2.2 master IP
 *
 * @param      void
 *
 * @return     none
 */
void InitEndat2p2(void)
{
    int data;

    uint32_t tmp_BLK_CTRL_DIAG_ENCODER_MUX_SEL_words = 0;
    uint32_t tmp_BLK_CTRL_DIAG_ENCODER_MUX_SEL = 0;
    uint32_t tmp_BLK_CTRL_ENDAT_STRETCHER_CTRL_words = 0;
    uint32_t tmp_BLK_CTRL_ENDAT_STRETCHER_CTRL = 0;
    uint32_t tmp_BLK_CTRL_XBAR_TRIG_SYNC_CTRL2_words = 0;
    uint32_t tmp_BLK_CTRL_XBAR_TRIG_SYNC_CTRL3_words = 0;
    uint32_t tmp_BLK_CTRL_XBAR_TRIG_SYNC_CTRL2 = 0;
    uint32_t tmp_BLK_CTRL_XBAR_TRIG_SYNC_CTRL3 = 0;
    
    /* EnDat2.2 100MHz */
    clk_t endat2p2Clk = {
        .clkId = kCLOCK_Endat22,
        .pclkId = kCLOCK_Syspll1dfs1div2, /* 400 MHz */
        .rate = ENDAT2P2_CLK_48M,
        .clkRoundOpt = SCMI_CLOCK_ROUND_AUTO,
    };

    CLOCK_SetParent(&endat2p2Clk);
    CLOCK_SetRate(&endat2p2Clk);
    CLOCK_EnableClock(endat2p2Clk.clkId);
 
    /* Motor connector 1 selected */
    SCMI_MiscControlGet(SM_PLATFORM_A2P, DEV_SM_CTRL_ENC_DIAG_MUX_SEL, 
                                        &tmp_BLK_CTRL_DIAG_ENCODER_MUX_SEL_words,
                                        &tmp_BLK_CTRL_DIAG_ENCODER_MUX_SEL);
    SCMI_MiscControlGet(SM_PLATFORM_A2P, DEV_SM_CTRL_ENDAT_STRETCH_CTRL, 
                                        &tmp_BLK_CTRL_ENDAT_STRETCHER_CTRL_words,
                                        &tmp_BLK_CTRL_ENDAT_STRETCHER_CTRL);

    tmp_BLK_CTRL_DIAG_ENCODER_MUX_SEL |= 
        BLK_CTRL_WAKEUPMIX_DIAG_ENCODER_MUX_SEL_diag_enc2_sel(DIG_ENCODER_MUX_ENDAT2P2);
    tmp_BLK_CTRL_ENDAT_STRETCHER_CTRL =
        BLK_CTRL_WAKEUPMIX_ENDAT_STRETCHER_CTRL_endat2p2_nstr_value(3) |
        BLK_CTRL_WAKEUPMIX_ENDAT_STRETCHER_CTRL_endat2p2_nstr_ctrl(1);

    SCMI_MiscControlSet(SM_PLATFORM_A2P, DEV_SM_CTRL_ENC_DIAG_MUX_SEL, 
        tmp_BLK_CTRL_DIAG_ENCODER_MUX_SEL_words, &tmp_BLK_CTRL_DIAG_ENCODER_MUX_SEL);
    SCMI_MiscControlSet(SM_PLATFORM_A2P, DEV_SM_CTRL_ENDAT_STRETCH_CTRL, 
        tmp_BLK_CTRL_ENDAT_STRETCHER_CTRL_words, &tmp_BLK_CTRL_ENDAT_STRETCHER_CTRL);

    /* EXTENDED PWM to trigger EnDat StrN */
    SCMI_MiscControlGet(SM_PLATFORM_A2P, DEV_SM_CTRL_XBAR_TRIG_SYNC_2, 
                                      &tmp_BLK_CTRL_XBAR_TRIG_SYNC_CTRL2_words, 
                                      &tmp_BLK_CTRL_XBAR_TRIG_SYNC_CTRL2);
    SCMI_MiscControlGet(SM_PLATFORM_A2P, DEV_SM_CTRL_XBAR_TRIG_SYNC_3, 
                                      &tmp_BLK_CTRL_XBAR_TRIG_SYNC_CTRL3_words, 
                                      &tmp_BLK_CTRL_XBAR_TRIG_SYNC_CTRL3);

    tmp_BLK_CTRL_XBAR_TRIG_SYNC_CTRL2 |= BLK_CTRL_WAKEUPMIX_XBAR_TRIG_SYNC_CTRL2_SYNC_ENABLE(2U);
    tmp_BLK_CTRL_XBAR_TRIG_SYNC_CTRL3 |= BLK_CTRL_WAKEUPMIX_XBAR_TRIG_SYNC_CTRL3_PULSE_WIDTH1(2U);

    SCMI_MiscControlSet(SM_PLATFORM_A2P, DEV_SM_CTRL_XBAR_TRIG_SYNC_2, 
                                      tmp_BLK_CTRL_XBAR_TRIG_SYNC_CTRL2_words, 
                                      &tmp_BLK_CTRL_XBAR_TRIG_SYNC_CTRL2);
    SCMI_MiscControlSet(SM_PLATFORM_A2P, DEV_SM_CTRL_XBAR_TRIG_SYNC_3, 
                                      tmp_BLK_CTRL_XBAR_TRIG_SYNC_CTRL3_words, 
                                      &tmp_BLK_CTRL_XBAR_TRIG_SYNC_CTRL3);
    
    /* Trigger EnDat2.2 */
    XBAR_SetSignalsConnection(kXBAR1_InputFlexpwm2Mux0Trigger1, kXBAR1_OutputTriggerSyncAsyncIn1);
    XBAR_SetSignalsConnection(kXBAR1_InputTriggerSyncSyncOut1, kXBAR1_OutputEndat22StrN);

    /* Initialize EnDat2.2 master */
    drv.enc_sensor.dev = ENDAT2P2_InitMaster(ENDAT2P2_2, ENDAT2P2_CLK_48M);
      
    ////////////////////////////////////////////////////////////
    /* Init encoder - ENDAT2P2_InitEncoder(dev); */
    
    ENDAT2P2_EncoderRest(drv.enc_sensor.dev);
    SDK_DelayAtLeastUs((50 * 1000), SDK_DEVICE_MAXIMUM_CPU_CLOCK_FREQUENCY);
    
    ENDAT2P2_ClearEncoderError(drv.enc_sensor.dev);
    SDK_DelayAtLeastUs((50 * 1000), SDK_DEVICE_MAXIMUM_CPU_CLOCK_FREQUENCY);

    ENDAT2P2_ClearEncoderWarning(drv.enc_sensor.dev);
    SDK_DelayAtLeastUs((50 * 1000), SDK_DEVICE_MAXIMUM_CPU_CLOCK_FREQUENCY);

    ENDAT2P2_GetEncoderInfo(drv.enc_sensor.dev);

    ENDAT2P2_SetDataWordLength(drv.enc_sensor.dev, drv.enc_sensor.dev->pos_res);
    
    //////////////////////////////////////////////////////////
    
    //ENDAT2P2_EnableDelayCompensation(dev);

    ENDAT2P2_SetFTCLOCK(drv.enc_sensor.dev, ENDAT2P2_CLK_8M); //ENDAT2P2_FTCLK

    /* Change tm to 3.75us */
    data = ENDAT2P2_GetParamWithPos(drv.enc_sensor.dev, MRS_CODE_OPERATING_STATUS, ENDAT2P2_MEM_WORD_3);
    data = (data & (~3)) | 0x1;

    ENDAT2P2_SetParamWithPos(drv.enc_sensor.dev, MRS_CODE_OPERATING_STATUS, ENDAT2P2_MEM_WORD_3, data);
    ENDAT2P2_EncoderRestWithPos(drv.enc_sensor.dev);

    data = ENDAT2P2_GetParamWithPos(drv.enc_sensor.dev, MRS_CODE_OPERATING_STATUS, ENDAT2P2_MEM_WORD_3);

    ENDAT2P2_SetRecoveryTimer(drv.enc_sensor.dev, 0);
         
    ENDAT2P2_GetEncoderError(drv.enc_sensor.dev);
    ENDAT2P2_GetEncoderWarning(drv.enc_sensor.dev);

    if(drv.enc_sensor.dev->cmd_set_2_2)
    {
        ENDAT2P2_ClearEncoderErrorWithPos(drv.enc_sensor.dev);

        ENDAT2P2_GetEncoderErrorWithPos(drv.enc_sensor.dev);
        ENDAT2P2_GetParamWithPos(drv.enc_sensor.dev, MRS_CODE_PARAM_ENCODER_MANUFACTURER_PAGE1, ENDAT2P2_MEM_WORD_1);
    }

    ////////////////////////////////////////////////////////////////////////////
    /* EnDat HW Strobe Loop */
    endat2p2_mode_cmd_t cmd = ENDAT2P2_CMD_SEND_POSITION_VALUE;

    /* reset additional info's if present */
    ENDAT2P2_EncoderRest(drv.enc_sensor.dev);
    SDK_DelayAtLeastUs(500U, SystemCoreClock);
    
    ENDAT2P2_CMDBuild(drv.enc_sensor.dev, cmd, 0, 0);

    ENDAT2P2_CleanStatus(drv.enc_sensor.dev);
    
    ENDAT2P2_SetHWStrobe(drv.enc_sensor.dev, true);

    ENDAT2P2_CleanStatus(drv.enc_sensor.dev);
    
    drv.enc_sensor.ui16Pp                = MOTOR_PP;
    drv.enc_sensor.fltSampleFreqSlow     = M1_SPEED_LOOP_FREQ;
    
//    ENDAT2P2_SetHWStrobe(dev, false);
       
    /* Enable interrupt */
    ENDAT2P2_SetInterruptMask(drv.enc_sensor.dev, ENDAT2P2_INTERRUPTMASKREGISTER_RECEIVE_REGISTER1_MASK_MASK);
    EnableIRQ(ENDAT2P2_IRQn);
    NVIC_SetPriority(ENDAT2P2_IRQn, 0U);

}
#endif  /* EnDat2.2 encoder is used. */

void M1_OpenPWM(void)
{
    /* Enable PWM outputs */
    M1_MCDRV_PWM3PH_EN(&g_sM1Pwm3ph);
}
 
void M1_ClosePWM(void)
{
    /* Disable PWM outputs */
    M1_MCDRV_PWM3PH_DIS(&g_sM1Pwm3ph);
}