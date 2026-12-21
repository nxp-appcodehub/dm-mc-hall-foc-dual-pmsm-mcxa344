# NXP Application Code Hub
[<img src="https://mcuxpresso.nxp.com/static/icon/nxp-logo-color.svg" width="100"/>](https://www.nxp.com)

## Dual-Motor PMSM/BLDC Hall-FOC on MCXA344

Typical use cases of PMSM/BLDC motors with low-resolution speed/position sensors such as Hall-effect sensors are power-tools, e-bikes, drones, etc. Low-resolution sensors are a cost-effective solution, but advanced software processing is required when they are used together with advanced and more effective control methods such as field-oriented control (FOC). The field-oriented control can be set in this application either to sinusoidal control, or quasi-six-step control, depending on the selected position feedback signal. The middle-speed and the high-speed regions are using the sinusoidal control, and the low-speed region is using the averaged position between the Hall sensor edges. The control with low-resolution sensors is challenging, especially in the low-speed region, due to the violation of the sampling theorem. The lowest achievable operating speed depends on the number of motor pole pairs, the level of cogging torque, friction, load characteristics, and inertia. The default setting of the application is 100 rpm minimum-speed operation and 2 pole-pairs motor with noticeable cogging torque. The low-speed operation is more stable with higher friction and greater inertia. The startup is effective and reliable with high-torque from zero-speed. The stall detection algorithm is utilized to respond even to high dynamic load changes.<br />

#### Boards: FRDM-MCXA344
#### Categories: Motor Control
#### Peripherals: PWM, TIMER, ADC
#### Toolchains: MCUXpresso IDE, GCC, VS Code

## Table of Contents

1. [Software](#1-software)
   - [1.1 Software Design](#11-software-design)
   - [1.2 Peripherals Configuration MCXA344](#12-peripherals-configuration-mcxa344)
2. [Hardware](#2-hardware)
3. [Setup](#3-setup)
   - [3.1 Application Adjustment and FreeMASTER User Interface](#31-application-adjustment-and-freemaster-user-interface)
     - [3.1.1 Stator Winding Parameters Detection](#311-stator-winding-parameters-detection)
     - [3.1.2 Calibration of Hall Effect Sensors](#312-calibration-of-hall-effect-sensors)
     - [3.1.3 Hall-FOC Adjustment](#313-hall-foc-adjustment)
4. [Support](#4-support)
5. [Release Notes](#5-release-notes)

## 1. Software

### 1.1 Software Design

The time base of the dual-motor application is based on eFlexPWM0 and eFlexPWM1 modules for each motor, respectively. Counters of these modules are shifted by half of the switching period, so sampling by ADC0 and ADC1 is possible for each motor individually. The eFlexPWM1 is synchronized by ext. sync. from eFlexPWM0 trigger. ADC ISRs with control algorithms for both motors have to be finished before the new sampling window of the first motor occurs.

<p><em>Dual-Motor Time Base:</em></p>
<img src="README_media/dual-motor-time-base.svg" alt="Dual-Motor Time Base" width="760">

In this example, three-shunt phase-current sensing is employed in the bottom legs of the power inverter. The phase-current is selected based on the actual sector due to the maximum duty-cycle limit. In each sector, only two phase-currents with the widest pulse widths are used to calculate the third current. The phase with maximal duty-cycle is always excluded from the phase-current feedback.

<p><em>Phase Current Sampling vs. SVM Sector:</em></p>
<img src="README_media/phase-current-sampling-vs-svm-sector.svg" alt="Phase Current Sampling vs. SVM Sector" width="760">

Sectors 1, 6: `i_A = -i_B - i_C`

Sectors 2, 3: `i_B = -i_A - i_C`

Sectors 4, 5: `i_C = -i_B - i_A`

The switching frequency, sampling frequency, deadtime, and slow-loop frequency can be set to required values in the mc_periph_init.h file. If the ratio between the switching frequency and the sampling frequency FOC_FREQ_VS_PWM_FREQ is greater than one, then the trigger delay ADC_TDLY and PWM_VAL_ADC_TRIG_OFFSET are recalculated based on the required point of sampling. The default sampling point is set to deadtime/2 and can be modified by ADDITIONAL_DELAY setting. The macro TRIGGER_PRIOR_RELOAD enables usage of ADC delay and PWM offset. If FOC_FREQ_VS_PWM_FREQ is greater than one and the trigger prior the reload is not used, the PWM update is delayed by one PWM period from expected update point.

<p><em>Sampling point for FOC_FREQ_VS_PWM_FREQ greater than one:</em></p>
<img src="README_media/sampling-point-for-foc-freq-vs-pwm-freq-greater-than-one.svg" alt="Sampling point for FOC_FREQ_VS_PWM_FREQ greater than one" width="600">

The hall-effect sensor processing is handled via library algorithms and is executed from the corresponding interrupts using the following functions:  
```c
Hall_cTimer_Capture (&M1.Hall, CTIMER1)
Hall_Slow_Loop (&M1.Hall, &M1.required_speed, CTIMER1)
Hall_Fast_Loop (&M1.Hall)
```

Input and output parameters for the Hall-processing are described in Hall.h file. All parameters of the field-oriented control and Hall-effect sensor processing can be set together with HW scales in appconfig.h file dedicated to each motor. The motor-control state machine consists of states: init, ready, calib, motor_identify, run, and fault.

The state motor_identify calls functions for motor electric parameters detection (stator resistance and inductance) utilizing the MCAALib, and hall sensor calibration. The state motor_identify is called only if it is manually selected from the FreeMASTER by Hall_Calibration_OnOff or Parameters_detection_OnOff switches.

The run state includes the field-oriented control, with voltage, current-loop, and speed-loop modes of operation. The setting of Hall-FOC is done before the FOC execution, either by manually selected FOC mode from FreeMASTER, or by the automatic control algorithm independently for each motor. In the manual mode the position feedback is set by default to quasi-six-step position, and can be changed by Hall.Position_AVG_OnOff switch to sinusoidal position. The automatic control is activated or deactivated by M1_auto_ctrl.control_OnOff or M2_auto_ctrl.control_OnOff for given motor. The automatic control is application-specific setup of Hall-FOC with specified type of startup, dynamic, type of FOC mode, smooth transients, etc.

The application includes extension of the current-loop control with the torque limiter to control the speed in the current-loop control mode. The feature can be activated by the switch foc.Torque_Limiter_OnOff.

The tuning of control parameters is included via predefined formulas in the Parameters_Tuning function. The current-loop bandwidth is calculated by the zero-pole cancellation method, the speed-loop is using the second-order pole-placement method with the current-loop neglection, and the Low-Pass filters are based on the bilinear Z-domain transformation.

For the memory-saving purposes, the detection of the motor parameters and parameter tuning can be disabled from compilation by the PARAMETERS_DETECTION and PARAMETERS_TUNING macros, located in the mc_periph_init.h file. The Hall sensor calibration and Hall PLL can be disabled by corresponding macros in Hall.h file.

The RGB LED on the FRDM board is configured to indicate the state of the application.

Green – state READY (PWM disabled)

BLUE – state RUN (PWM enabled)

RED – state FAULT

### 1.2 Peripherals Configuration MCXA344

After the HW reset or power-up, the MCU peripherals are configured. Clocks, pinout, AOI unit, UART and FreeMASTER are configured in the MCUXpresso Config Tools. The FreeMASTER time base and recorder buffer size can be modified from the config tool (peripherals tab). The generated code is located in the board folder. Functions for peripheral configuration are placed in the mc_periph_init.c file. If ADC pinout is changed, the ADC channels in the mc_periph_init.h have to be modified.

**M1 ADC Configuration**
<table width="800">
  <thead>
    <tr>
      <th width="200" align="left">&nbsp; signal &nbsp;</th>
      <th width="110" align="left">&nbsp; pin &nbsp;</th>
      <th width="200" align="left">&nbsp; configuration &nbsp;</th>
      <th width="290" align="left">&nbsp; frdm board connector &nbsp;</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td>&nbsp; M1_CURR_A &nbsp;</td>
      <td>&nbsp; P2_7 &nbsp;</td>
      <td>&nbsp; ADC0_A7 &nbsp;</td>
      <td>&nbsp; J2 – 1 &nbsp;</td>
    </tr>
    <tr>
      <td>&nbsp; M1_CURR_B &nbsp;</td>
      <td>&nbsp; P1_10 &nbsp;</td>
      <td>&nbsp; ADC1_A8 &nbsp;</td>
      <td>&nbsp; J2 – 3 &nbsp;</td>
    </tr>
    <tr>
      <td>&nbsp; M1_CURR_C &nbsp;</td>
      <td>&nbsp; P3_30 &nbsp;</td>
      <td>&nbsp; ADC1_A21 &nbsp;</td>
      <td>&nbsp; J2 – 5 &nbsp;</td>
    </tr>
    <tr>
      <td>&nbsp; M1_CURR_DC &nbsp;</td>
      <td>&nbsp; P2_4 &nbsp;</td>
      <td>&nbsp; ADC0_A1 &nbsp;</td>
      <td>&nbsp; J2 – 9 &nbsp;</td>
    </tr>
    <tr>
      <td>&nbsp; M1_VOLT_DC &nbsp;</td>
      <td>&nbsp; P1_4 &nbsp;</td>
      <td>&nbsp; ADC0_A20 &nbsp;</td>
      <td>&nbsp; J2 – 7 &nbsp;</td>
    </tr>
  </tbody>
</table>

**M2 ADC Configuration**
<table width="800">
  <thead>
    <tr>
      <th width="200" align="left">&nbsp; signal &nbsp;</th>
      <th width="110" align="left">&nbsp; pin &nbsp;</th>
      <th width="200" align="left">&nbsp; configuration &nbsp;</th>
      <th width="290" align="left">&nbsp; frdm board connector &nbsp;</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td>&nbsp; M2_CURR_A &nbsp;</td>
      <td>&nbsp; P1_6 &nbsp;</td>
      <td>&nbsp; ADC0_A22 &nbsp;</td>
      <td>&nbsp; J2 – 11 &nbsp;</td>
    </tr>
    <tr>
      <td>&nbsp; M2_CURR_B &nbsp;</td>
      <td>&nbsp; P1_14 &nbsp;</td>
      <td>&nbsp; ADC1_A12 &nbsp;</td>
      <td>&nbsp; J2 – 13 &nbsp;</td>
    </tr>
    <tr>
      <td>&nbsp; M2_CURR_C &nbsp;</td>
      <td>&nbsp; P2_5 &nbsp;</td>
      <td>&nbsp; ADC1_A1 &nbsp;</td>
      <td>&nbsp; J2 – 15 &nbsp;</td>
    </tr>
    <tr>
      <td>&nbsp; M2_CURR_DC &nbsp;</td>
      <td>&nbsp; P1_5 &nbsp;</td>
      <td>&nbsp; ADC0_A21 &nbsp;</td>
      <td>&nbsp; J2 – 19 &nbsp;</td>
    </tr>
    <tr>
      <td>&nbsp; M2_VOLT_DC &nbsp;</td>
      <td>&nbsp; P1_3 &nbsp;</td>
      <td>&nbsp; ADC0_A19 &nbsp;</td>
      <td>&nbsp; J2 – 17 &nbsp;</td>
    </tr>
  </tbody>
</table>

**M1 eFlexPWM0 Configuration**
<table width="800">
  <thead>
    <tr>
      <th width="200" align="left">&nbsp; signal &nbsp;</th>
      <th width="110" align="left">&nbsp; pin &nbsp;</th>
      <th width="200" align="left">&nbsp; configuration &nbsp;</th>
      <th width="290" align="left">&nbsp; frdm board connector &nbsp;</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td>&nbsp; M1_PWM0_A_TOP &nbsp;</td>
      <td>&nbsp; P3_0 &nbsp;</td>
      <td>&nbsp; PWM0_A0 &nbsp;</td>
      <td>&nbsp; J3 – 15 &nbsp;</td>
    </tr>
    <tr>
      <td>&nbsp; M1_PWM0_A_BOT &nbsp;</td>
      <td>&nbsp; P3_1 &nbsp;</td>
      <td>&nbsp; PWM0_B0 &nbsp;</td>
      <td>&nbsp; J3 – 13 &nbsp;</td>
    </tr>
    <tr>
      <td>&nbsp; M1_PWM0_B_TOP &nbsp;</td>
      <td>&nbsp; P3_8 &nbsp;</td>
      <td>&nbsp; PWM0_A1 &nbsp;</td>
      <td>&nbsp; J3 – 11 &nbsp;</td>
    </tr>
    <tr>
      <td>&nbsp; M1_PWM0_B_BOT &nbsp;</td>
      <td>&nbsp; P3_9 &nbsp;</td>
      <td>&nbsp; PWM0_B1 &nbsp;</td>
      <td>&nbsp; J3 – 9 &nbsp;</td>
    </tr>
    <tr>
      <td>&nbsp; M1_PWM0_C_TOP &nbsp;</td>
      <td>&nbsp; P3_10 &nbsp;</td>
      <td>&nbsp; PWM0_A2 &nbsp;</td>
      <td>&nbsp; J3 – 7 &nbsp;</td>
    </tr>
    <tr>
      <td>&nbsp; M1_PWM0_C_BOT &nbsp;</td>
      <td>&nbsp; P3_11 &nbsp;</td>
      <td>&nbsp; PWM0_B2 &nbsp;</td>
      <td>&nbsp; J3 – 5 &nbsp;</td>
    </tr>
  </tbody>
</table>

**M2 eFlexPWM1 Configuration**
<table width="800">
  <thead>
    <tr>
      <th width="200" align="left">&nbsp; signal &nbsp;</th>
      <th width="110" align="left">&nbsp; pin &nbsp;</th>
      <th width="200" align="left">&nbsp; configuration &nbsp;</th>
      <th width="290" align="left">&nbsp; frdm board connector &nbsp;</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td>&nbsp; M2_PWM1_A_TOP &nbsp;</td>
      <td>&nbsp; P3_16 &nbsp;</td>
      <td>&nbsp; PWM1_A0 &nbsp;</td>
      <td>&nbsp; J1 – 5 &nbsp;</td>
    </tr>
    <tr>
      <td>&nbsp; M2_PWM1_A_BOT &nbsp;</td>
      <td>&nbsp; P3_17 &nbsp;</td>
      <td>&nbsp; PWM1_B0 &nbsp;</td>
      <td>&nbsp; J1 – 7 &nbsp;</td>
    </tr>
    <tr>
      <td>&nbsp; M2_PWM1_B_TOP &nbsp;</td>
      <td>&nbsp; P3_14 &nbsp;</td>
      <td>&nbsp; PWM1_A1 &nbsp;</td>
      <td>&nbsp; J1 – 9 &nbsp;</td>
    </tr>
    <tr>
      <td>&nbsp; M2_PWM1_B_BOT &nbsp;</td>
      <td>&nbsp; P3_15 &nbsp;</td>
      <td>&nbsp; PWM1_B1 &nbsp;</td>
      <td>&nbsp; J1 – 11 &nbsp;</td>
    </tr>
    <tr>
      <td>&nbsp; M2_PWM1_C_TOP &nbsp;</td>
      <td>&nbsp; P3_12 &nbsp;</td>
      <td>&nbsp; PWM1_A2 &nbsp;</td>
      <td>&nbsp; J1 – 13 &nbsp;</td>
    </tr>
    <tr>
      <td>&nbsp; M2_PWM1_C_BOT &nbsp;</td>
      <td>&nbsp; P3_13 &nbsp;</td>
      <td>&nbsp; PWM1_B2 &nbsp;</td>
      <td>&nbsp; J1 – 15 &nbsp;</td>
    </tr>
  </tbody>
</table>

**M1 CMP2 Configuration**
<table width="800">
  <thead>
    <tr>
      <th width="200" align="left">&nbsp; signal &nbsp;</th>
      <th width="110" align="left">&nbsp; pin &nbsp;</th>
      <th width="200" align="left">&nbsp; configuration &nbsp;</th>
      <th width="290" align="left">&nbsp; frdm board connector &nbsp;</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td>&nbsp; M1_CURR_DC &nbsp;</td>
      <td>&nbsp; P2_4 &nbsp;</td>
      <td>&nbsp; CMP2_IN0P &nbsp;</td>
      <td>&nbsp; J2 – 9 &nbsp;</td>
    </tr>
  </tbody>
</table>

**M2 CMP1 Configuration**
<table width="800">
  <thead>
    <tr>
      <th width="200" align="left">&nbsp; signal &nbsp;</th>
      <th width="110" align="left">&nbsp; pin &nbsp;</th>
      <th width="200" align="left">&nbsp; configuration &nbsp;</th>
      <th width="290" align="left">&nbsp; frdm board connector &nbsp;</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td>&nbsp; M2_CURR_DC &nbsp;</td>
      <td>&nbsp; P1_5 &nbsp;</td>
      <td>&nbsp; CMP1_IN2P &nbsp;</td>
      <td>&nbsp; J2 – 19 &nbsp;</td>
    </tr>
  </tbody>
</table>

**M1 Hall CTimer1 & GPIO Configuration**
<table width="800">
  <thead>
    <tr>
      <th width="200" align="left">&nbsp; signal &nbsp;</th>
      <th width="110" align="left">&nbsp; pin &nbsp;</th>
      <th width="200" align="left">&nbsp; configuration &nbsp;</th>
      <th width="290" align="left">&nbsp; frdm board connector &nbsp;</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td>&nbsp; M1_HALL_A &nbsp;</td>
      <td>&nbsp; P1_13 &nbsp;</td>
      <td>&nbsp; TRIG_IN3 &nbsp;</td>
      <td>&nbsp; J3 – 3 &nbsp;</td>
    </tr>
    <tr>
      <td>&nbsp; M1_HALL_B &nbsp;</td>
      <td>&nbsp; P3_31 &nbsp;</td>
      <td>&nbsp; TRIG_IN10 &nbsp;</td>
      <td>&nbsp; J3 – 1 &nbsp;</td>
    </tr>
    <tr>
      <td>&nbsp; M1_HALL_C &nbsp;</td>
      <td>&nbsp; P4_7 &nbsp;</td>
      <td>&nbsp; TRIG_IN5 &nbsp;</td>
      <td>&nbsp; J1 – 3 &nbsp;</td>
    </tr>
  </tbody>
</table>

**M2 Hall CTimer2 & GPIO Configuration**
<table width="800">
  <thead>
    <tr>
      <th width="200" align="left">&nbsp; signal &nbsp;</th>
      <th width="110" align="left">&nbsp; pin &nbsp;</th>
      <th width="200" align="left">&nbsp; configuration &nbsp;</th>
      <th width="290" align="left">&nbsp; frdm board connector &nbsp;</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td>&nbsp; M2_HALL_A &nbsp;</td>
      <td>&nbsp; P1_0 &nbsp;</td>
      <td>&nbsp; TRIG_IN0 &nbsp;</td>
      <td>&nbsp; J4 – 1 &nbsp;</td>
    </tr>
    <tr>
      <td>&nbsp; M2_HALL_B &nbsp;</td>
      <td>&nbsp; P3_7 &nbsp;</td>
      <td>&nbsp; TRIG_IN2 &nbsp;</td>
      <td>&nbsp; J4 – 3 &nbsp;</td>
    </tr>
    <tr>
      <td>&nbsp; M2_HALL_C &nbsp;</td>
      <td>&nbsp; P4_6 &nbsp;</td>
      <td>&nbsp; TRIG_IN4 &nbsp;</td>
      <td>&nbsp; J4 – 5 &nbsp;</td>
    </tr>
  </tbody>
</table>

**SWD Configuration**
<table width="800">
  <thead>
    <tr>
      <th width="200" align="left">&nbsp; signal &nbsp;</th>
      <th width="110" align="left">&nbsp; pin &nbsp;</th>
      <th width="200" align="left">&nbsp; configuration &nbsp;</th>
      <th width="290" align="left">&nbsp; frdm board connector &nbsp;</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td>&nbsp; SWDIO &nbsp;</td>
      <td>&nbsp; P0_0 &nbsp;</td>
      <td>&nbsp; SWD &nbsp;</td>
      <td>&nbsp; J11 – 2 / J12 &nbsp;</td>
    </tr>
    <tr>
      <td>&nbsp; SWCLK &nbsp;</td>
      <td>&nbsp; P0_1 &nbsp;</td>
      <td>&nbsp; SWD &nbsp;</td>
      <td>&nbsp; J11 – 4 / J12 &nbsp;</td>
    </tr>
  </tbody>
</table>

**UART Configuration**

<table width="800">
  <thead>
    <tr>
      <th width="200" align="left">&nbsp; signal &nbsp;</th>
      <th width="110" align="left">&nbsp; pin &nbsp;</th>
      <th width="200" align="left">&nbsp; configuration &nbsp;</th>
      <th width="290" align="left">&nbsp; frdm board connector &nbsp;</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td>&nbsp; LPUART2_TXD &nbsp;</td>
      <td>&nbsp; P2_2 &nbsp;</td>
      <td>&nbsp; UART TXD &nbsp;</td>
      <td>&nbsp; J1 – 4 / U2 &nbsp;</td>
    </tr>
    <tr>
      <td>&nbsp; LPUART2_RXD &nbsp;</td>
      <td>&nbsp; P2_3 &nbsp;</td>
      <td>&nbsp; UART RXD &nbsp;</td>
      <td>&nbsp; J1 – 2 / U2 &nbsp;</td>
    </tr>
  </tbody>
</table>

**LED GPIO Configuration**

<table width="800">
  <thead>
    <tr>
      <th width="200" align="left">&nbsp; signal &nbsp;</th>
      <th width="110" align="left">&nbsp; pin &nbsp;</th>
      <th width="200" align="left">&nbsp; configuration &nbsp;</th>
      <th width="290" align="left">&nbsp; frdm board connector &nbsp;</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td>&nbsp; RED_LED &nbsp;</td>
      <td>&nbsp; P3_18 &nbsp;</td>
      <td>&nbsp; GPIO &nbsp;</td>
      <td>&nbsp; D1 &nbsp;</td>
    </tr>
    <tr>
      <td>&nbsp; GREEN_LED &nbsp;</td>
      <td>&nbsp; P3_19 &nbsp;</td>
      <td>&nbsp; GPIO &nbsp;</td>
      <td>&nbsp; D1 &nbsp;</td>
    </tr>
    <tr>
      <td>&nbsp; BLUE_LED &nbsp;</td>
      <td>&nbsp; P3_21 &nbsp;</td>
      <td>&nbsp; GPIO &nbsp;</td>
      <td>&nbsp; D1 &nbsp;</td>
    </tr>
  </tbody>
</table>

**Execution Time Measurement GPIO Configuration**

<table width="800">
  <thead>
    <tr>
      <th width="200" align="left">&nbsp; signal &nbsp;</th>
      <th width="110" align="left">&nbsp; pin &nbsp;</th>
      <th width="200" align="left">&nbsp; configuration &nbsp;</th>
      <th width="290" align="left">&nbsp; frdm board connector &nbsp;</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td>&nbsp; M1_EXECUTION_TIME &nbsp;</td>
      <td>&nbsp; P4_2 &nbsp;</td>
      <td>&nbsp; GPIO &nbsp;</td>
      <td>&nbsp; J5 – 3 / J8 – 25 &nbsp;</td>
    </tr>
    <tr>
      <td>&nbsp; M2_EXECUTION_TIME &nbsp;</td>
      <td>&nbsp; P4_5 &nbsp;</td>
      <td>&nbsp; GPIO &nbsp;</td>
      <td>&nbsp; J5 – 4 / J8 – 28 &nbsp;</td>
    </tr>
  </tbody>
</table>

**ADC Trigger Output GPIO Configuration**

<table width="800">
  <thead>
    <tr>
      <th width="200" align="left">&nbsp; signal &nbsp;</th>
      <th width="110" align="left">&nbsp; pin &nbsp;</th>
      <th width="200" align="left">&nbsp; configuration &nbsp;</th>
      <th width="290" align="left">&nbsp; frdm board connector &nbsp;</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td>&nbsp; ADC_TRIG &nbsp;</td>
      <td>&nbsp; P2_23 &nbsp;</td>
      <td>&nbsp; TRIG_OUT5 &nbsp;</td>
      <td>&nbsp; J8 – 7 &nbsp;</td>
    </tr>
  </tbody>
</table>

## 2. Hardware

- **Hardware**
  - [FRDM-MCXA344](https://www.nxp.com/design/design-center/development-boards-and-designs/FRDM-MCXA344)
  - [FRDM-MC-LVPMSM](https://www.nxp.com/design/design-center/development-boards-and-designs/general-purpose-mcus/nxp-frdm-development-platform-for-low-voltage-3-phase-pmsm-motor-control:FRDM-MC-LVPMSM)
  - [Dual-motor adapter board](https://github.com/nxp-appcodehub/an-mc-pmsm-dual-mcxa346/tree/main/dual_motor_adapter_board)
- **Custom Hardware**
  - If the custom HW is used, the pinout has to be configured for corresponding signals (Label, Identifier) using MCUXpresso Config Tools. See Section 1.2.

## 3. Setup

- **Software tools**
  - [MCUXpresso IDE v25.6.136](https://www.nxp.com/design/design-center/software/development-software/mcuxpresso-software-and-tools-/mcuxpresso-integrated-development-environment-ide:MCUXpresso-IDE)
  - [MCUXpresso Config Tools 26.09](https://www.nxp.com/design/design-center/software/development-software/mcuxpresso-software-and-tools-/mcuxpresso-config-tools-pins-clocks-and-peripherals:MCUXpresso-Config-Tools)
  - [FreeMASTER 3.2](https://www.nxp.com/design/design-center/software/development-software/freemaster-run-time-debugging-tool:FREEMASTER)
  - [SDK 26.03.00 (Boards / FRDM-MCXA344)](https://mcuxpresso.nxp.com/select)
- **The first connection and motor identification**
  - The application has default setting for Linix 45ZWN24 motors with a flywheel
  - Connect the motor and hall sensors (arbitrary order). Make sure the Hall sensor wires are connected to correct pins on the Hall connector. Two pins are dedicated to supply voltage and GND.
  - Run the motor parameters detection. See Section [3.1.1 Stator Winding Parameters Detection](#311-stator-winding-parameters-detection)
  - Run the Hall sensor calibration, which generates logic connection between Hall sensors and motor phases. See Section [3.1.2 Calibration of Hall Effect Sensors](#312-calibration-of-hall-effect-sensors)
  - Tune the Field-Oriented Control using predefined algorithms or the standard automatic control theory. See Section [3.1.3 Hall-FOC Adjustment](#313-hall-foc-adjustment)

### 3.1 Application Adjustment and FreeMASTER User Interface

The FreeMASTER interface offers user control of the algorithm, setting required thresholds, parameters, and observing control variables. All variables from the software are available with read/write possibilities.

<em>FreeMASTER Application Project Tree:</em><br>
<img src="README_media/freemaster-application-project-tree.png" alt="FreeMASTER Application Project Tree" width="200">

If the state-machine indicator shows the state FAULT, the user can clear faults after visual inspection of the hardware by setting faults.switchFaultClear to ON. The source of the fault is shown in the FreeMASTER section “Faults”.

<em>FreeMASTER Application Fault Status Panel:</em><br>
<img src="README_media/freemaster-application-fault-status-panel.png" alt="FreeMASTER Application Fault Status Panel" width="340">

The simple motor control environment is available in the FreeMASTER section “Control”. The user starts the application by setting switchAppOnOff to ON. The state-machine is changed from the state READY to CALIB and RUN automatically.

<em>FreeMASTER Main Control Panel:</em><br>
<img src="README_media/freemaster-main-control-panel.png" alt="FreeMASTER Main Control Panel" width="400">

**Basic variables**

| Variable | Description |
|:---------|:------------|
| `auto_ctrl.control_OnOff` | The On/Off switch for the automatic setting of FOC mode, speed position feedback, etc. |
| `auto_ctrl.State` | The current state of the automatic-control state machine (Stop, LowSpeed, HighSpeed). |
| `FOC_n_Mech_Req_Frm` | The speed command set by the user. The units of the variable are mechanical rpm. |
| `Control_mode` | Voltage/Current/Speed FOC mode. |
| `foc.FW.sFWPiParam.f16LowerLim` | Maximum value of the D-axis required current during field-weakening operation. |
| `foc.VectorMaxAmpl` | Maximum amplitude of the required current vector as the vector sum of D-axis and Q-axis currents. |
| `foc.Ramp_Speed` | Can be used to modify the accelerating and decelerating ramp of the required speed. |
| `Stall.time_cnt_Max` | If the rotor stalls for this duration, the application starts to demand the maximum required current for control and attempts to overpower the obstacle. |
| `Stall.time_cnt_Max_off` | If the rotor stalls for this duration, the application is turned off and the state FAULT is triggered. Applies only if Stall_fault_OnOff is set to ON. |

#### 3.1.1 Stator Winding Parameters Detection

The application has a built-in function, Parameters_Detection, which can be used to identify the stator resistance and D-Q axis inductances using an estimation algorithm from the MCAA library. The estimation of RL parameters is controlled from the FreeMASTER section "Parameters Measurement." Hall sensors do not have to be connected. The maximum current used for the estimation can be set in the variable fltIDcMax.

<em>FreeMaster Maximum Current Setting for RL Detection:</em><br>
<img src="README_media/freemaster-maximum-current-setting-for-rl-detection.png" alt="FreeMaster Maximum Current Setting for RL Detection" width="540">

The user starts the estimation by setting Parameters_detection_OnOff to ON and then switchAppOnOff to ON. The estimation should be started only if the state-machine is in the state READY.

<em>FreeMASTER RL Detection Control Panel:</em><br>
<img src="README_media/freemaster-rl-detection-control-panel.png" alt="FreeMASTER RL Detection Control Panel" width="350">

The variables for detected parameters are empty before the estimation (yellow). The parameters Rs, Ld, Lq (blue), shows values saved in the appconfig.h file and are used for the setting of the current-loop. If new motor parameters are detected and intended for use in the application, they have to be written in the appconfig.h.

<em>FreeMASTER RL Detection Output Variables:</em><br>
<img src="README_media/freemaster-rl-detection-output-variables.png" alt="FreeMASTER RL Detection Output Variables" width="540">

<em>Motor Parameters Settings in appconfig.h File:</em><br>
<img src="README_media/motor-parameters-settings-in-appconfig-h-file.png" alt="Motor Parameters Settings in appconfig.h File" width="470">

The estimation process consists of seven steps, which can be observed in the FreeMASTER scope.

<em>RL Estimation Process Displayed in FreeMASTER Scope Window:</em><br>
<img src="README_media/rl-estimation-process-displayed-in-freemaster-scope-window.png" alt="RL Estimation Process Displayed in FreeMASTER Scope Window" width="900">

After successful parameters estimation, Parameters_detection_OnOff and switchAppOnOff are automatically set to OFF. The application returns to the state READY, and the param_detect variables are filled with the identified RL parameters.

#### 3.1.2 Calibration of Hall Effect Sensors

The Hall calibration requires stator resistance as an input, which is loaded by default from the appconfig.h.

The calibration of Hall sensors is controlled from FreeMASTER section “Halls Calibration”. Hall sensors and motor phases can be connected arbitrary. The maximum current used for the calibration must be set in the variable id_Max.

<em>FreeMaster Maximum Current and Resistance Setting for Hall sensors Calibration:</em><br>
<img src="README_media/freemaster-maximum-current-and-resistance-setting-for-hall-sensors-calibration.png" alt="FreeMaster Maximum Current and Resistance Setting for Hall sensors Calibration" width="400">

The user starts the calibration by setting Hall_Calibration_OnOff to ON and then switchAppOnOff to ON. The calibration should be started only if the state-machine is in the state READY.

<em>FreeMASTER Hall Sensors Calibration Control Panel:</em><br>
<img src="README_media/freemaster-hall-sensors-calibration-control-panel.png" alt="FreeMASTER Hall Sensors Calibration Control Panel" width="300">

The calibration sector array is empty before calibration (yelow). The Hall sector array (blue) displays values saved in the appconfig.h file.

<em>FreeMASTER Hall Sensors Combination Array Before the Calibration:</em><br>
<img src="README_media/freemaster-hall-sensors-combination-array-before-the-calibration.png" alt="FreeMASTER Hall Sensors Combination Array Before the Calibration" width="330">

The calibration process consists of six steps, which can be observed in the FreeMASTER scope.

<em>Hall Sensors Calibration Process Displayed in FreeMASTER Scope Window:</em><br>
<img src="README_media/hall-sensors-calibration-process-displayed-in-freemaster-scope-window.png" alt="Hall Sensors Calibration Process Displayed in FreeMASTER Scope Window" width="900">

After successful calibration, Hall_Calibration_OnOff and switchAppOnOff are set to OFF. The application returns to the state READY, and the calibration sector array is filled with the identified phase-Hall combinations. These unique combinations can be written to macros in appconfig.h file, which are used to update the Hall sector array used for control algorithm. If the calibration identifies the same combination number for different sectors the calibration is automatically repeated and the round_number variable is incremented.

<em>Hall Sensors Combinations Settings in appconfig.h File:</em><br>
<img src="README_media/hall-sensors-combinations-settings-in-appconfig-h-file.png" alt="Hall Sensors Combinations Settings in appconfig.h File" width="420">

#### 3.1.3 Hall-FOC Adjustment

The adjustment is controlled from the FreeMASTER section “Hall FOC Adjustment”. The application contains predefined formulas for calculation of control parameters, located in the Parameters_Tuning function executed in the Slow-Loop (CTimer0) ISR. These calculations are available in the source code and can be modified by the user. Controllers are recalculated based on motor parameters predefined in appconfig.h. Motor parameters used for the calculation can be modified via FreeMASTER variables, as shown below. If the user changes the application state during the tuning process and the application is turned off, the state INIT is executed, where the motor parameters are reinitialized back to predefined values.

<em>Motor Parameters Table in the FreeMASTER Tool:</em><br>
<img src="README_media/motor-parameters-table-in-the-freemaster-tool.png" alt="Motor Parameters Table in the FreeMASTER Tool" width="420">

The user can set bandwidth frequency in Hertz. Adjustment is available for the speed-loop (f_w_PI), field-weakening error filter (f_fw_LPF), current-loop (f_i_PI), phase-locked loop for Hall sensors (f_Hall_PLL), speed filter (f_Hall_w_LPF), and averaging filter for startup position (f_Hall_Th_LPF). Control parameters are recalculated when the corresponding set_x variable is set to ON; otherwise, the parameters predefined in appconfig.h file are used for the control.

<em>PI Controllers Control Loop Bandwidth Frequency Settings:</em><br>
<img src="README_media/pi-controllers-control-loop-bandwidth-frequency-settings.png" alt="PI Controllers Control Loop Bandwidth Frequency Settings" width="420">

<em>Hall Sensors Processing Loop Bandwidth Frequency Settings:</em><br>
<img src="README_media/hall-sensors-processing-loop-bandwidth-frequency-settings.png" alt="Hall Sensors Processing Loop Bandwidth Frequency Settings" width="420">

Parameters used in the control algorithm are displayed in the corresponding FreeMASTER variables, as shown below.

<em>Calculated Parameters for Hall-FOC displayed in the FreeMASTER Tool:</em><br>
<img src="README_media/calculated-parameters-for-hall-foc-displayed-in-the-freemaster-tool.png" alt="Calculated Parameters for Hall-FOC displayed in the FreeMASTER Tool" width="420">

## 4. Support

#### Project Metadata

<!----- Boards ----->
[![Board badge](https://img.shields.io/badge/Board-FRDM&ndash;MCXA344-blue)]()

<!----- Categories ----->
[![Category badge](https://img.shields.io/badge/Category-MOTOR%20CONTROL-yellowgreen)](https://mcuxpresso.nxp.com/appcodehub?category=motor_control)

<!----- Peripherals ----->
[![Peripheral badge](https://img.shields.io/badge/Peripheral-PWM-yellow)](https://mcuxpresso.nxp.com/appcodehub?peripheral=pwm)
[![Peripheral badge](https://img.shields.io/badge/Peripheral-TIMER-yellow)](https://mcuxpresso.nxp.com/appcodehub?peripheral=timer)
[![Peripheral badge](https://img.shields.io/badge/Peripheral-ADC-yellow)](https://mcuxpresso.nxp.com/appcodehub?peripheral=adc)

<!----- Toolchains ----->
[![Toolchain badge](https://img.shields.io/badge/Toolchain-MCUXPRESSO%20IDE-orange)](https://mcuxpresso.nxp.com/appcodehub?toolchain=mcux)
[![Toolchain badge](https://img.shields.io/badge/Toolchain-GCC-orange)](https://mcuxpresso.nxp.com/appcodehub?toolchain=gcc)
[![Toolchain badge](https://img.shields.io/badge/Toolchain-VS%20CODE-orange)](https://mcuxpresso.nxp.com/appcodehub?toolchain=vscode)

Questions regarding the content/correctness of this example can be entered as Issues within this GitHub repository.

>**Note**: For more general technical questions regarding NXP Microcontrollers and the difference in expected functionality, enter your questions on the [NXP Community Forum](https://community.nxp.com/)

[![Follow us on Youtube](https://img.shields.io/badge/Youtube-Follow%20us%20on%20Youtube-red.svg)](https://www.youtube.com/NXP_Semiconductors)
[![Follow us on LinkedIn](https://img.shields.io/badge/LinkedIn-Follow%20us%20on%20LinkedIn-blue.svg)](https://www.linkedin.com/company/nxp-semiconductors)
[![Follow us on Facebook](https://img.shields.io/badge/Facebook-Follow%20us%20on%20Facebook-blue.svg)](https://www.facebook.com/nxpsemi/)
[![Follow us on Twitter](https://img.shields.io/badge/X-Follow%20us%20on%20X-black.svg)](https://x.com/NXP)

## 5. Release Notes
| Version | Description / Update                           | Date                        |
|:-------:|------------------------------------------------|----------------------------:|
| 1.0     | Initial release on Application Code Hub        | December 21<sup>th</sup> 2026 |