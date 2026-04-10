/*
*
* Copyright 2006-2015 Freescale Semiconductor, Inc.
* Copyright 2016-2026 NXP
* All rights reserved.
*
*/
#include "clock_config.h"
#include "pin_mux.h"
#include "fsl_common.h"
#include "fsl_device_registers.h"
#include "fsl_lpuart.h"
#include "fsl_lpi2c.h"
#include "fsl_iomuxc.h"
#include "mcdrv_adc.h"
#include "mc_periph_init.h"
#include "state_machine.h"
#include "motor_control_struct.h"
#include "motor_control.h"
#include "appconfig.h"
#if ENABLE_FREEMASTER
#include "freemaster.h"
#include "freemaster_serial_lpuart.h"
#endif // ENABLE_FREEMASTER
/*******************************************************************************
 * Definitions
 ******************************************************************************/

/* Freemaster communication */
#if ENABLE_FREEMASTER

/*! @brief The UART to use for FreeMASTER communication */
#define _FMSTR_LPUART_BASE_ADDR(x)   LPUART##x
#define _FMSTR_LPUART_IRQn(x)        LPUART##x##_IRQn
#define _FMSTR_LPUART_IRQ_HANDLER(x) LPUART##x##_IRQHandler

#define FMSTR_LPUART_BASE_ADDR(x)    _FMSTR_LPUART_BASE_ADDR(x)
#define FMSTR_LPUART_IRQn(x)         _FMSTR_LPUART_IRQn(x)
#define FMSTR_LPUART_IRQ_HANDLER(x)  _FMSTR_LPUART_IRQ_HANDLER(x)
#endif //ENABLE_FREEMASTER

/*******************************************************************************
 * Variables
 ******************************************************************************/
volatile bool_t DemoMode_ON_OFF     = FALSE; /* Demo mode for speed and position control */
volatile bool_t bEndat_IRQ_Executed = TRUE; /* Flag to check if ENDAT IRQ was executed */
drv_t           drv;                         /* Structure with all drive parameters */
/*******************************************************************************
 * Prototypes
 ******************************************************************************/
static bool_t FaultDetection(void);
static void MC_Interface(void);

#if ENABLE_FREEMASTER
/* Freemaster communication init */
void init_freemaster_lpuart(void);
#endif //ENABLE_FREEMASTER

/*!
 * @brief   Application main function processing peripheral initialization and
 *          infinite loop
 *
 * @param   void
 *
 * @return  none
 */

int main(void)
{
    uint32_t ui32PrimaskReg;
    
    /* Disable all interrupts before peripherals are initialized */
    ui32PrimaskReg = DisableGlobalIRQ();
    
    SM_Platform_Init();
    BOARD_ConfigMPU();
    BOARD_InitDebugConsolePins();
    BOARD_InitBootPins();
    BOARD_BootClockRUN();
    
    /* Initialize peripheral motor control driver for motor M1 */
    MCDRV_Init_M1();
    
    TP1_INIT();
    TP2_INIT();
    TP3_INIT();
    
    #if ENABLE_FREEMASTER
    /* FreeMASTER middleware initialization */    
    init_freemaster_lpuart();   /* Initialize FreeMASTER communication layer */
    FMSTR_Init();
    #endif // ENABLE_FREEMASTER

    /* Application starts from init state */
    drv.cntrState.state       = init;
    drv.cntrState.event     = e_init;

    /* control states */
    drv.cntrState.switchAppOnOff           = FALSE;
    drv.cntrState.switchAppOnOffState      = FALSE;

    drv.meas.flt_uDCbus_Max_Scale          = U_DCB_MAX_SCALE;
    drv.meas.flt_i_Max_Scale               = I_MAX_SCALE;
    
    g_sM1Pwm3ph.psUABC                     = &(drv.foc.PWM_ref);
    
    /* Enable interrupts */
    EnableGlobalIRQ(ui32PrimaskReg);
    
    /* Enable PWM clock */
    g_sM1Pwm3ph.pui32PwmBaseAddress->MCTRL |= PWM_MCTRL_RUN(0xF);    /* Enable PWM for Motor 1 */
    
    /* Infinite loop */
    while (1)
    {
        #if ENABLE_FREEMASTER
        /* FreeMASTER Polling function */
        FMSTR_Poll();
        #endif // ENABLE_FREEMASTER
    }
}// end of main function


void ENCODER_IRQHandler(void)
{
    TP1_TOGGLE();

    /* Set flag that ENDAT IRQ was executed */
    bEndat_IRQ_Executed = TRUE;
    
    /* get data from Encoder */
    M1_MCDRV_ENCODER_GET(&drv.enc_sensor);
	
    /* Motor Control Interface */
	MC_Interface();
    
    TP1_TOGGLE();
    
    #if (USE_ENCODER == USE_ENCODER_ENDAT3) 
    /* Clear EnDat3 FG_IRQ0 flag */
    ENDAT3_IRQ_Clear(drv.enc_sensor.pui32EnDat3BaseAddress, CLEAR_FG_IRQ0);
    #endif  /* EnDat3 encoder is used. */
    
    SDK_ISR_EXIT_BARRIER;
}

/*!
 * @brief   Fast loop interrupt handler (31.25 us period)
 *
 * @param   void
 *
 * @return  none
 */
void ADC_EOC_IRQHandler(void)
{
    bool_t Fault_Status = FALSE;
    
    TP2_TOGGLE();

    /* Get current and voltage values */
    M1_MCDRV_ADC_GET(&drv.meas);    
    TP3_TOGGLE();
    drv.foc.i_phase.fltA    = drv.meas.flt_iA;
    drv.foc.i_phase.fltB    = drv.meas.flt_iB;
    drv.foc.i_phase.fltC    = drv.meas.flt_iC;
    drv.foc.iDCbus          = drv.meas.flt_iDCbus;
    drv.foc.uDCbus          = drv.meas.flt_uDCbus;
    TP3_TOGGLE();
    #if !FAULT_DETECTION_DISABLE
    /* fault detection */
    Fault_Status = FaultDetection();
    #endif //!FAULT_DETECTION_DISABLE
    
    if(Fault_Status)
    {
        drv.cntrState.event = e_fault;
    }

    /* Check if ENDAT IRQ was executed */
    if (!bEndat_IRQ_Executed)
    {
        /* ENDAT IRQ was not executed - run MC_Interface here and set fault */
        drv.faults.B.Endat_Missing = 1;  // Set fault flag
        drv.cntrState.event = e_fault;
        MC_Interface();
    }

    /* Reset flag for next cycle */
    bEndat_IRQ_Executed = FALSE;

    /* clear ADC flag */
    ADC->ISR = 0xF;
    ADC->CEOCFR0 = ~0; 

    TP2_TOGGLE();
    
    SDK_ISR_EXIT_BARRIER;
}// end of ADC0 ISR

/*!
 * @brief   Slow loop interrupt handler (312.5 us period)
 *
 * @param   void
 *
 * @return  none
 */
void TMR1_IRQHandler(void)
{
    
    M1_MCDRV_ENC_GET_DATA_SLOW(&drv.enc_sensor);
    
    StateTableSlow[drv.cntrState.state](&drv);
    
     /* Clear the CSCTRL0[TCF1] flag */
    TMR1->CHANNEL[0].CSCTRL |= TMR_CSCTRL_TCF1(0x00);
    TMR1->CHANNEL[0].CSCTRL &= ~(TMR_CSCTRL_TCF1_MASK);

    /* Clear the CSCTRL0[TCF] flag */
    TMR1->CHANNEL[0].SCTRL &= ~(TMR_SCTRL_TCF_MASK);

    
    SDK_ISR_EXIT_BARRIER;
}

static void MC_Interface(void)
{
    /*** FOC and control algorithm execution ***/
    /* Get position for FOC */
    M1_MCDRV_ENC_GET_DATA_FAST(&drv.enc_sensor);

    Calculate_Constants(&drv);
        
    // application on->state run / off->state ready
    if (drv.cntrState.switchAppOnOff ^ drv.cntrState.switchAppOnOffState)
    {
        drv.cntrState.switchAppOnOffState  = drv.cntrState.switchAppOnOff;
        drv.cntrState.event   = (drv.cntrState.switchAppOnOff) ? e_app_on: e_app_off;
    }    
    
    StateTable[drv.cntrState.event][drv.cntrState.state](&drv);
    
    drv.meas.u16Sector = drv.foc.SectorSVM;
    
    /* set channels to convert in the next conversion cycle */    
    ADC->NCMR0 = sector[drv.foc.SectorSVM];
    
    #if ENABLE_FREEMASTER
    /* Call FreeMASTER recorder */
    FMSTR_Recorder(0);
    #endif //ENABLE_FREEMASTER
}

static bool_t FaultDetection()
{
    bool_t faultDetectiontEvent;

    faultDetectiontEvent = false;

    drv.faults.B.Over_iPhA         = ((drv.foc.i_phase.fltA > I_PH_OVER) || (drv.foc.i_phase.fltA < -I_PH_OVER));
    drv.faults.B.Over_iPhB         = ((drv.foc.i_phase.fltB > I_PH_OVER) || (drv.foc.i_phase.fltB < -I_PH_OVER));
    drv.faults.B.Over_iPhC         = ((drv.foc.i_phase.fltC > I_PH_OVER) || (drv.foc.i_phase.fltC < -I_PH_OVER));
    drv.faults.B.Over_uDCbus       = (drv.foc.uDCbus > U_DCB_OVER);
    drv.faults.B.Under_uDCbus      = (drv.foc.uDCbus < U_DCB_UNDER);
    drv.faults.B.Over_iHW          = M1_MCDRV_PWM3PH_FLT_GET(&g_sM1Pwm3ph);
    drv.faults.B.Over_uHW          = M1_MCDRV_PWM3PH_FLT_GET_OV(&g_sM1Pwm3ph);

    if (drv.faults.R != 0x0)
    {
        /* Disable PWM outputs */
        M1_ClosePWM();
        
        faultDetectiontEvent = TRUE;
        if (drv.faults.R != drv.permFaults.R)
        {
            drv.permFaults.B.Over_iPhA              = drv.faults.B.Over_iPhA;
            drv.permFaults.B.Over_iPhB              = drv.faults.B.Over_iPhB;
            drv.permFaults.B.Over_iPhC              = drv.faults.B.Over_iPhC;
            drv.permFaults.B.Over_uDCbus            = drv.faults.B.Over_uDCbus;
            drv.permFaults.B.Under_uDCbus           = drv.faults.B.Under_uDCbus;
            drv.permFaults.B.Over_iHW               = drv.faults.B.Over_iHW;
            drv.permFaults.B.Over_uHW               = drv.faults.B.Over_uHW;
            drv.permFaults.B.Endat_Missing          = drv.faults.B.Endat_Missing;
        }
    }
    return faultDetectiontEvent;
}

#if ENABLE_FREEMASTER
/*!
* @brief LPUART Module initialization (LPUART is a the standard block included e.g. in K66F)
*/
void init_freemaster_lpuart(void)
{
    lpuart_config_t config;

    /* clang-format off */
    hal_clk_t hal_clk = {
        .clk_id = hal_clock_invalid,
        .clk_round_opt = hal_clk_round_auto,
        .rate = 24000000UL,
    };
    /* clang-format on */

    hal_clk.clk_id = (hal_clk_id_e)BOARD_GetUartClkId(BOARD_DEBUG_CONSOLE_PORT);

    HAL_ClockSetRate(&hal_clk);
    HAL_ClockEnable(&hal_clk);

    /*
     * config.baudRate_Bps = 115200U;
     * config.parityMode = kUART_ParityDisabled;
     * config.stopBitCount = kUART_OneStopBit;
     * config.txFifoWatermark = 0;
     * config.rxFifoWatermark = 1;
     * config.enableTx = false;
     * config.enableRx = false;
     */
    LPUART_GetDefaultConfig(&config);
    config.baudRate_Bps = 115200U;
    config.enableTx     = false;
    config.enableRx     = false;
    
    LPUART_Init(FMSTR_LPUART_BASE_ADDR(BOARD_DEBUG_UART_INSTANCE), &config, HAL_ClockGetRate(hal_clk.clk_id));
    
    /* Register communication module used by FreeMASTER driver. */
    FMSTR_SerialSetBaseAddress(FMSTR_LPUART_BASE_ADDR(BOARD_DEBUG_UART_INSTANCE));
    
    #if FMSTR_SHORT_INTR || FMSTR_LONG_INTR
    /* Enable UART interrupts. */
    EnableIRQ(FMSTR_LPUART_IRQn(BOARD_DEBUG_UART_INSTANCE));
    EnableGlobalIRQ(0);
    #endif
    
}
#endif // ENABLE_FREEMASTER

void HardFault_Handler(void)
{
    M1_ClosePWM();
}