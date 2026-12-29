# STM32F401RE Line Following Robot

A 5-channel infrared line-following robot built around the **STM32F401RE**. The firmware is written in C using the STM32 CMSIS device header and direct register access (no HAL or LL drivers).

## Project overview

The controller reads five analog reflectance sensors, estimates the line position, and adjusts the left and right motor speeds using a PID-style controller. Motor direction is controlled through an L298N driver, while PWM signals regulate motor speed. A JDY-31 Bluetooth module provides basic wireless start/stop control.

## Hardware

| Component | Role |
|---|---|
| STM32F401RE | Main controller |
| 5 × TCRT5000 analog sensors | Detect the line and estimate its position |
| L298N | Dual DC motor driver |
| 2 × DC geared motors | Robot movement |
| JDY-31 Bluetooth module | Wireless start/stop commands |
| 7.4 V battery | Robot power source |

> Check the power requirements and common-ground connections of the exact modules used before powering the robot. Do not connect a motor supply directly to an MCU I/O pin.

## Firmware pin mapping

The following mapping reflects the current firmware in `main.c`.

| Function | STM32 pin | Peripheral / channel |
|---|---|---|
| Sensor 1 (leftmost) | PA0 | ADC1_IN0 |
| Sensor 2 | PA1 | ADC1_IN1 |
| Sensor 3 (center) | PA4 | ADC1_IN4 |
| Sensor 4 | PC0 | ADC1_IN10 |
| Sensor 5 (rightmost) | PC1 | ADC1_IN11 |
| Left motor PWM (ENA) | PA6 | TIM3_CH1 |
| Right motor PWM (ENB) | PA7 | TIM3_CH2 |
| Left motor direction | PB8, PB9 | L298N IN1, IN2 |
| Right motor direction | PB10, PB11 | L298N IN3, IN4 |
| JDY-31 TXD → MCU RX | PA3 | USART2_RX |
| MCU TX → JDY-31 RXD | PA2 | USART2_TX |

**UART configuration:** 9600 baud, 8 data bits, no parity, 1 stop bit (8-N-1).

## Firmware structure

The firmware explicitly selects the internal **16 MHz HSI clock** and sets the AHB/APB prescalers to /1. SysTick, the 9600-baud USART2 setting, and the TIM3 PWM prescaler are calculated for this clock configuration. If the clock setup is changed, these timing values must be recalculated.

The current implementation is kept in a single source file for a straightforward bare-metal build:

- **GPIO initialization:** configures analog sensor inputs, motor direction outputs, PWM alternate functions, and UART alternate functions.
- **ADC1 + DMA2:** samples the five analog channels into a circular DMA buffer. The ADC uses scan/continuous mode and DMA circular requests; the DMA buffer is updated asynchronously.
- **TIM3 PWM:** generates the two motor speed control signals.
- **USART2:** receives commands from the JDY-31 module.
- **Line position estimation:** converts sensor readings into a weighted position estimate.
- **PID-style control:** calculates a correction and applies it to the left and right motor PWM values.

## Bluetooth commands

| Character | Action |
|---|---|
| `G`, `g`, or `1` | Start the robot |
| `S`, `s`, or `0` | Stop the robot |

## Build and run

1. Open the project in an STM32-compatible C toolchain (for example, STM32CubeIDE or an ARM GCC-based setup).
2. Ensure the project targets **STM32F401RE** and includes the matching CMSIS device headers and startup/linker files.
3. Add `main.c` to the application sources and build the firmware.
4. Wire the sensors, L298N, and JDY-31 according to the pin mapping above.
5. Calibrate the sensor polarity and line threshold for the actual sensor height, surface, and lighting conditions before running the robot.

The repository currently contains the firmware source; a complete IDE project configuration (startup files, linker script, and build settings) may need to be added depending on the toolchain.

## Calibration notes

The PID constants and line threshold have not been validated on the physical robot. The firmware source has not been hardware-tested as part of this repository update, so verify ADC readings, motor polarity, PWM operation, and Bluetooth communication with the wheels lifted before a track test.

The firmware currently assumes that a white surface produces a higher ADC value than a black line. It uses a weighted five-sensor estimate and the constants defined near the top of `main.c` for the base speed, PID gains, and line-detection threshold. These values should be treated as starting parameters, not universal calibrated values. Tune them on the actual track and verify motor direction before testing at speed.

## Current limitations

- The firmware provides basic Bluetooth start/stop control; it does not currently implement telemetry or path-history transmission.
- Sensor thresholds and PID gains require physical calibration.
- The source is a bare-metal application file, not yet a complete portable IDE project.

## Repository

Source code: [`main.c`](main.c)
