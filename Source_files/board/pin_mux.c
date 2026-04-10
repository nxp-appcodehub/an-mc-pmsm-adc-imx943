/*
 * Copyright 2025-2026 NXP
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "pin_mux.h"
#include "fsl_xbar.h"

/* FUNCTION ************************************************************************************************************
 * 
 * Function Name : BOARD_InitBootPins
 * Description   : Calls initialization functions.
 * 
 * END ****************************************************************************************************************/
void BOARD_InitBootPins(void) 
{
    /* initialize I2C6 communication */
    BOARD_InitI2C6Pins();

    /* Init PWM pins for Motor controller 1 (main connector for motor control example) */
    BOARD_Init_M1_PWM();

#if UART_ON_FTDI
    /* Connect LPUART11 to the FTDI debug port */
    BOARD_SelectFTUART();    
#else    
    /* Connect LPUART11 to the MC connector */
    BOARD_EXPANDER_SetPinAsOutput(BOARD_PCA6416_I2C6_S3_ID, UART_M_FT_SEL);
    BOARD_EXPANDER_SetPinToHigh(BOARD_PCA6416_I2C6_S3_ID, UART_M_FT_SEL);
#endif // UART_ON_FTDI
    
    /* Select Motor controller 1 */
    BOARD_EXPANDER_SetPinAsOutput(BOARD_PCA6416_I2C6_S3_ID, ETH2_SEL);
    BOARD_EXPANDER_SetPinToLow(BOARD_PCA6416_I2C6_S3_ID, ETH2_SEL);
    
    BOARD_Init_M1_ENCODER();
    
    BOARD_Init_M1_FAULTS();
}

void BOARD_Init_M1_PWM(void)
{
    /* M1_PWM_AT    ETH2_TXD3 / SEMC_ADDR7 */
    HAL_PinctrlSetPinMux(HAL_PINCTRL_PLATFORM_IOMUXC_PAD_ETH2_TXD3__FLEXPWM2_PWMA0, 0);
    /* M1_PWM_AB    ETH2_TXD2 / USB2.OTG_OC / SEMC_ADDR6 */
    HAL_PinctrlSetPinMux(HAL_PINCTRL_PLATFORM_IOMUXC_PAD_ETH2_TXD2__FLEXPWM2_PWMB0, 0);
    /* M1_PWM_BT    ETH2_TXD1 / USB1.OTG_OC / SEMC_ADDR5 */
    HAL_PinctrlSetPinMux(HAL_PINCTRL_PLATFORM_IOMUXC_PAD_ETH2_TXD1__FLEXPWM2_PWMA1, 0);
    /* M1_PWM_BB    ETH2_TXD0 / SEMC_ADDR4 */
    HAL_PinctrlSetPinMux(HAL_PINCTRL_PLATFORM_IOMUXC_PAD_ETH2_TXD0__FLEXPWM2_PWMB1, 0);
    /* M1_PWM_CT    ETH2_TXCTL / SEMC_DATA16 */
    HAL_PinctrlSetPinMux(HAL_PINCTRL_PLATFORM_IOMUXC_PAD_ETH2_TX_CTL__FLEXPWM2_PWMA2, 0);
    /* M1_PWM_CB    ETH2_TXCLK / SEMC_DATA17 */
    HAL_PinctrlSetPinMux(HAL_PINCTRL_PLATFORM_IOMUXC_PAD_ETH2_TX_CLK__FLEXPWM2_PWMB2, 0);

    /* Route PWM trigger through XBAR to ADC */
    XBAR_SetSignalsConnection(kXBAR1_InputFlexpwm2Mux0Trigger0, kXBAR1_OutputAnamixGlueTrgmuxStartTrg);
}

void BOARD_Init_M1_ENCODER(void)
{
    /* Init Encoder 2 routed to Motor controller 1 */
    HAL_PinctrlSetPinMux(HAL_PINCTRL_PLATFORM_IOMUXC_PAD_ETH2_RXD0__DIG_ENCODER2_DATA_EN, 0U);
    HAL_PinctrlSetPinMux(HAL_PINCTRL_PLATFORM_IOMUXC_PAD_ETH2_RXD1__DIG_ENCODER2_DATA_CLK, 0U);
    HAL_PinctrlSetPinMux(HAL_PINCTRL_PLATFORM_IOMUXC_PAD_ETH2_RXD2__DIG_ENCODER2_DATA_OUT, 0U);
    HAL_PinctrlSetPinMux(HAL_PINCTRL_PLATFORM_IOMUXC_PAD_ETH2_RXD3__DIG_ENCODER2_DATA_IN, 0U);

    /* Select Motor controller 1 */
    BOARD_EXPANDER_SetPinToLow(BOARD_PCA6416_I2C6_S3_ID, ETH2_SEL);
    SDK_DelayAtLeastUs(100U, SystemCoreClock);
}

void BOARD_Init_M1_FAULTS(void)
{
    /* Motor 1 faults*/
    /* Over current protection */
    HAL_PinctrlSetPinMux(HAL_PINCTRL_PLATFORM_IOMUXC_PAD_GPIO_IO57__XBAR1_XBAR_INOUT21, 0);
    XBAR_SetSignalsConnection(kXBAR1_InputIomuxXbarIn21,kXBAR1_OutputFlexpwm2IppIndFault0);

    /* Over voltage protection */
    HAL_PinctrlSetPinMux(HAL_PINCTRL_PLATFORM_IOMUXC_PAD_GPIO_IO56__XBAR1_XBAR_INOUT20, 0U);
    XBAR_SetSignalsConnection(kXBAR1_InputIomuxXbarIn20,kXBAR1_OutputFlexpwm2IppIndFault1);

    /* Route faults from Arduino connector */
    BOARD_EXPANDER_SetPinAsOutput(BOARD_PCA6416_I2C6_S3_ID, CAN5_SEL);
    BOARD_EXPANDER_SetPinToLow(BOARD_PCA6416_I2C6_S3_ID, CAN5_SEL);
    
    BOARD_EXPANDER_SetPinAsOutput(BOARD_PCA6416_I2C6_S3_ID, SAI3_SEL);
    BOARD_EXPANDER_SetPinToLow(BOARD_PCA6416_I2C6_S3_ID, SAI3_SEL);
    
}

void BOARD_InitI2C6Pins(void) 
{
    HAL_PinctrlSetPinMux(HAL_PINCTRL_PLATFORM_IOMUXC_PAD_GPIO_IO28__LPI2C6_SCL, 1U);
    HAL_PinctrlSetPinMux(HAL_PINCTRL_PLATFORM_IOMUXC_PAD_GPIO_IO29__LPI2C6_SDA, 1U);

    HAL_PinctrlSetPinCfg(HAL_PINCTRL_PLATFORM_IOMUXC_PAD_GPIO_IO28__LPI2C6_SCL,
                        HAL_PINCTRL_PLATFORM_IOMUXC_PAD_DSE(15U) | HAL_PINCTRL_PLATFORM_IOMUXC_PAD_FSEL1(2U) |
                        HAL_PINCTRL_PLATFORM_IOMUXC_PAD_OD_MASK);
    HAL_PinctrlSetPinCfg(HAL_PINCTRL_PLATFORM_IOMUXC_PAD_GPIO_IO29__LPI2C6_SDA,
                        HAL_PINCTRL_PLATFORM_IOMUXC_PAD_DSE(15U) | HAL_PINCTRL_PLATFORM_IOMUXC_PAD_FSEL1(2U) |
                        HAL_PINCTRL_PLATFORM_IOMUXC_PAD_OD_MASK);
}

/***********************************************************************************************************************
 * EOF
 **********************************************************************************************************************/