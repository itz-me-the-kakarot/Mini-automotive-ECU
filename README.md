# Mini Automotive ECU (STM32F103 Blue Pill, HAL)

A small engine-control-unit simulator. It watches temperature, battery voltage and RPM, switches between operating states, protects itself when readings go bad, and reports diagnostics over UART.

## What it does
- **States:** OFF -> IGN -> CRANK -> RUN, plus LIMP (degraded) and FAULT (latched).
- **Faults:** overtemp, undervoltage, overvoltage, sensor out of range, RPM signal loss. Each must hold 500 ms to set and clears with hysteresis.
- **Protection:** LIMP caps RPM at 3000 and forces the fan to 100 %. FAULT latches until ignition is turned off.
- **Diagnostics:** DTC codes, freeze frame, fault counter. UART commands: `STATUS`, `DTC`, `CLEAR`.
- **Extras:** IWDG watchdog, Python live dashboard.

## Hardware
| Part | Pin |
|---|---|
| Temp / battery / throttle pots | PA0 / PA1 / PA4 (ADC1) |
| Servo tachometer | PA2 (TIM2 CH3, 50 Hz) |
| Crank pulse generator | PA6 (TIM3 CH1) |
| RPM capture (jumper from PA6) | PA8 (TIM1 CH1) |
| Fan LED | PB6 (TIM4 CH1, 1 kHz) |
| Ignition / fault buttons | PB0 / PB1 (pull-up, to GND) |
| Green / red / yellow LED | PB12 / PB13 / PB14 |
| UART1 TX / RX | PA9 / PA10 (USB-TTL) |
| Heartbeat | PC13 |

Pots: outer legs to 3.3 V and GND, middle leg to the pin. LEDs through 330 ohm to GND. Servo on 5 V (micro-USB powered). All grounds common.

## How it was built
1. **Plan first:** state machine, fault table, task timing, then the pin map, then code.
2. **CubeMX (CubeIDE):** HSE 8 MHz, PLL x9 = 72 MHz, Serial Wire debug.
   - ADC1: 3 channels, scan + continuous, DMA circular half-word.
   - TIM1: PSC 143 (500 kHz), input capture rising edge, filter 4, update + capture interrupts.
   - TIM2: PSC 71, ARR 19999 (servo). TIM3: PSC 71, ARR 999 (crank generator). TIM4: PSC 71, ARR 999 (fan).
   - USART1 115200 8N1 with interrupt. IWDG about 1 s. SysTick priority 0.
3. **Code:** all logic in `ecu.c` / `ecu.h`. `main.c` only calls `ecu_init()` and `ecu_run()` inside USER CODE blocks.
4. **Structure of `ecu.c`:** a non-blocking scheduler on `HAL_GetTick()` runs a 10 ms task (ADC filter, buttons), a 100 ms task (engine model, faults, state machine, outputs) and a 500 ms task (UART status). ISRs only collect data.
5. **Test on hardware:** pot sweeps, state transitions, injected faults, DTC / CLEAR, then the Python dashboard.

## Bugs fixed along the way
- Battery read 287 V: running-sum filter underflowed; now re-sums the history each tick.
- Pots stuck near 0: loose wire on PA0 (ADC below 50 trips the sensor fault).
- SysTick defaulted to lowest priority; set to 0.
- ST-Link has no serial port; used a USB-TTL adapter.

## Run it
1. Build and flash from CubeIDE.
2. Open a terminal at 115200 on the USB-TTL COM port (or run `ecu_gui.py`, `pip install pyserial`).
3. Press ignition twice: IGN, then CRANK, then RUN. Fault button cycles injected faults.

## Status line format
`STATE RPM=.. T=..C V=..V FAN=..% INJ=n F=abcde` where F digits are overtemp, undervolt, overvolt, sensor, RPM loss (1 = active).
