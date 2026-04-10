# NXP Application Code Hub

[<img src="https://mcuxpresso.nxp.com/static/icon/nxp-logo-color.svg" width="100"/>](https://www.nxp.com)

## AN14961 PMSM control with ADC shunt current measurement on i.MX 943

Implementation of advanced motor control algorithms using the IMX943-EVK with EnDat2.2 and EnDat3 absolute encoder support. This application demonstrates Field-Oriented Control (FOC), sensorless Back-EMF observer, and multiple control modes including position, speed, current, and scalar control.

For complete instructions on how to use this software, please refer to AN14961. This application note can be requested from your local NXP representative.

#### Boards: IMX943-EVK

#### Categories: Motor Control

#### Peripherals: TIMER, ADC, PWM

#### Toolchains: IAR

## Table of Contents

1. [Software](#step1)
2. [Hardware](#step2)
3. [Setup](#step3)
4. [Results](#step4)
5. [FAQs](#step5) 
6. [Support](#step6)
7. [Release Notes](#step7)

## 1. Software<a name="step1"></a>

- Download and install **IAR Embedded Workbench for ARM v 9.60.3** or above.
- Download and install the latest version of [FreeMASTER](https://www.nxp.com/design/software/development-software/freemaster-run-time-debugging-tool:FREEMASTER) (3.2.2.2) or above.
- [J-Link FW with the latest available version](https://www.segger.com/downloads/jlink/).

## 2. Hardware<a name="step2"></a>

- IMX943-EVK
- FRDM-LVPMSM-FA
- PMSM Motor with EnDat2.2 or EnDat3 absolute encoder
- J-Link debug probe
- Personal Computer

## 3. Setup<a name="step3"></a>

For setup please follow the steps described in the application note AN14961 .

## 4. Results<a name="step4"></a>

This application demonstrates implementation of motor control algorithms on the IMX943-EVK platform using on-chip ADC with digital encoders.

The implementation includes:

- Field-Oriented Control (FOC) with sensorless Back-EMF observer
- Position, speed, current, and scalar control modes
- EnDat2.2 and EnDat3 absolute encoder support
- ADC-based shunt current measurement
- Configurable motor parameters via `appconfig.h`
- FreeMASTER integration for real-time monitoring and parameter tuning

Users can verify these results by running the provided FreeMASTER project files and observing the motor control performance under various operating conditions as described in application note AN14961.

## 5. FAQs<a name="step5"></a>

**Q: How do I switch between different motors?**
A: Modify the motor parameters in `appconfig.h`. Use the MATLAB script `imx943.m` to recalculate control parameters.

**Q: How do I tune the control loops?**
A: Use the MATLAB script `imx943.m` to calculate parameters, or tune manually using FreeMASTER variables `f_i_PI`, `f_w_PI`, `E_w_PI`.

**Q: How do I enable or disable fault detection?**
A: To enable or disable fault detection change the `FAULT_DETECTION_DISABLE` macro in `appconfig.h`. Fault thresholds can be adjusted for your specific application.

## 6. Support<a name="step6"></a>
[AMCLIB User Guide](https://www.nxp.com/docs/en/user-guide/CM7FAMCLIBUG.pdf)

[GMCLIB User Guide](https://www.nxp.com/docs/en/user-guide/CM7FGMCLIBUG.pdf)

[MLIB User Guide](https://www.nxp.com/docs/en/user-guide/CM7FMLIBUG.pdf)

[GDFLIB User Guide](https://www.nxp.com/webapp/Download?colCode=CM7FGDFLIBUG)

[GFLIB User Guide](https://www.nxp.com/docs/en/user-guide/CM7FGFLIBUG.pdf)

#### Project Metadata

<!----- Boards ----->
[![Board badge](https://img.shields.io/badge/Board-IMX943&ndash;EVK-blue)]()

<!----- Categories ----->
[![Category badge](https://img.shields.io/badge/Category-MOTOR%20CONTROL-yellowgreen)](https://mcuxpresso.nxp.com/appcodehub?category=motor_control)

<!----- Peripherals ----->
[![Peripheral badge](https://img.shields.io/badge/Peripheral-TIMER-yellow)](https://mcuxpresso.nxp.com/appcodehub?peripheral=timer)
[![Peripheral badge](https://img.shields.io/badge/Peripheral-ADC-yellow)](https://mcuxpresso.nxp.com/appcodehub?peripheral=adc)
[![Peripheral badge](https://img.shields.io/badge/Peripheral-PWM-yellow)](https://mcuxpresso.nxp.com/appcodehub?peripheral=pwm)

<!----- Toolchains ----->
[![Toolchain badge](https://img.shields.io/badge/Toolchain-IAR-orange)](https://mcuxpresso.nxp.com/appcodehub?toolchain=iar)

Questions regarding the content/correctness of this example can be entered as Issues within this GitHub repository.

>**Warning**: For more general technical questions regarding NXP Microcontrollers and the difference in expected functionality, enter your questions on the [NXP Community Forum](https://community.nxp.com/)

[![Follow us on Youtube](https://img.shields.io/badge/Youtube-Follow%20us%20on%20Youtube-red.svg)](https://www.youtube.com/NXP_Semiconductors)
[![Follow us on LinkedIn](https://img.shields.io/badge/LinkedIn-Follow%20us%20on%20LinkedIn-blue.svg)](https://www.linkedin.com/company/nxp-semiconductors)
[![Follow us on Facebook](https://img.shields.io/badge/Facebook-Follow%20us%20on%20Facebook-blue.svg)](https://www.facebook.com/nxpsemi/)
[![Follow us on Twitter](https://img.shields.io/badge/X-Follow%20us%20on%20X-black.svg)](https://x.com/NXP)

## 7. Release Notes<a name="step7"></a>

| Version | Description / Update                           | Date                        |
|:-------:|------------------------------------------------|----------------------------:|
| 1.0     | Initial release on Application Code Hub        | February 20<sup>th</sup> 2026 |
