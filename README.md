# STM32F767ZI Nucleo-144 Peripheral Demo

Bare-metal STM32 HAL firmware for the **STM32F767ZI Nucleo-144** board. It brings together four PWM outputs, two rotary encoders, five reported analog inputs, a serial echo interface, a debug console, and digital I/O.

This guide combines the original Persian [commissioning report](Report.docx), the [pin assignment workbook](STM32_PINOUT.xlsx), and the checked-in source code. The report describes earlier hardware tests; it is not a test result for a new build. Where the report and source differ, the behavior of the source is explained below.

## Features

| Function | Implementation |
| --- | --- |
| Four independent PWM outputs | Channel 1 of TIM2, TIM3, TIM9, and TIM10 |
| Two rotary encoders | TIM1 and TIM4 encoder interfaces |
| Five reported ADC inputs | ADC1 IN0, IN2, IN3, IN4, and IN5, 12-bit conversion |
| Serial data interface | USART1, interrupt-driven reception and fixed 20-byte block echo |
| Debug console | USART3, blocking `printf()` output |
| Digital I/O | Six outputs and two inputs with pull-ups |
| User input / LED | PC13 input mirrored to the PB7 LED |

There is no RTOS or command parser. PWM and encoders operate in hardware, ADC samples arrive through DMA, and the foreground loop echoes serial data and prints measurements.

## Repository layout

```text
.
|-- README.md
|-- Report.docx                      Original Persian commissioning report
|-- STM32_PINOUT.xlsx                Original peripheral-to-pin table
`-- STM32F767_Nucleo/
    `-- STM32F767_Nucleo/            Import this inner directory into CubeIDE
        |-- .project / .cproject     CubeIDE project and build settings
        |-- STM32F767_Nucleo.ioc     CubeMX configuration
        |-- Core/Inc/Encoder.h      Public encoder declarations
        |-- Core/Inc/main.h         Shared HAL include and error handler
        |-- Core/Src/main.c         Application, callbacks, peripheral setup
        |-- Core/Src/stm32f7xx_hal_msp.c
        |                           Pin mux, peripheral clocks, DMA setup
        |-- Core/Src/stm32f7xx_it.c  Interrupt dispatch to HAL
        |-- Core/Src/syscalls.c     C library I/O hooks, including printf output
        |-- Core/Src/sysmem.c       C library heap support
        |-- Core/Src/system_stm32f7xx.c
        |                           CMSIS system startup support
        |-- Core/Startup/           Interrupt vector table and reset startup
        |-- Drivers/                Bundled STM32 HAL and CMSIS dependencies
        `-- STM32F767ZITX_*.ld      Flash and RAM linker scripts
```

Workspace `.metadata/` and generated `Debug/` and `Release/` directories are excluded from Git. Keep `.project`, `.cproject`, the `.ioc` file, and the source dependencies under version control.

## Pin assignments

Pin names below are MCU port/pin names. Match them to your board's connector labels when wiring.

| Function | Signal | Pin |
| --- | --- | --- |
| Encoder 1, phase A | TIM1_CH1 | PE9 |
| Encoder 1, phase B | TIM1_CH2 | PE11 |
| Encoder 2, phase A | TIM4_CH1 | PD12 |
| Encoder 2, phase B | TIM4_CH2 | PD13 |
| PWM 1 | TIM2_CH1 | PA15 |
| PWM 2 | TIM3_CH1 | PA6 |
| PWM 3 | TIM9_CH1 | PE5 |
| PWM 4 | TIM10_CH1 | PF6 |
| Analog input 0 | ADC1_IN0 | PA0 |
| Analog input 2 | ADC1_IN2 | PA2 |
| Analog input 3 | ADC1_IN3 | PA3 |
| Analog input 4 | ADC1_IN4 | PA4 |
| Analog input 5 | ADC1_IN5 | PA5 |
| Sampled but not reported | ADC1_IN1 | PA1 |
| Serial data TX | USART1_TX | PB14 |
| Serial data RX | USART1_RX | PB15 |
| Debug TX | USART3_TX | PD8 |
| Debug RX, configured but unused by the demo | USART3_RX | PD9 |
| Digital input 0 | GPIO_INPUT_0 | PB0 |
| Digital input 1 | GPIO_INPUT_1 | PB1 |
| Digital output 0 | GPIO_OUT0 | PC8 |
| Digital output 1 | GPIO_OUT1 | PC9 |
| Digital output 2 | GPIO_OUT2 | PC10 |
| Digital output 3 | GPIO_OUT3 | PC11 |
| Digital output 4 | GPIO_OUT4 | PC12 |
| Digital output 5 | GPIO_OUT5 | PD0 |
| User input | USER_RST, historical source name | PC13 |
| LED output | LD2 | PB7 |

`USER_RST` is a GPIO input name; reading it does not reset the MCU.

## Build and run

The saved configuration identifies **STM32CubeMX 6.1.1**, **STM32Cube FW_F7 V1.16.0**, and the STM32CubeIDE toolchain. These are the original project settings, not a claim of compatibility with every newer release. HAL/CMSIS sources are included.

1. Open STM32CubeIDE and select a workspace outside the source directory.
2. Use **File > Import > General > Existing Projects into Workspace** and select `STM32F767_Nucleo/STM32F767_Nucleo`. The imported project is named `STM32F767_Nucleo`.
3. Select the **Debug** build configuration and build the project. The flash configuration uses `STM32F767ZITX_FLASH.ld`, Cortex-M7, `fpv5-d16`, and the hard-float ABI.
4. Keep floating-point `printf` support enabled in the linker settings. The saved Debug configuration enables `-u _printf_float`; voltage and angle messages depend on it.
5. Connect the board through its ST-LINK USB connection and launch the project's debug configuration. Program the freshly built firmware and resume execution.
6. Open the board's virtual COM port at **115200 baud, 8 data bits, no parity, 1 stop bit**, with no hardware flow control. The report uses the USART3 virtual COM connection for logs; if logs are absent, check that your board routes PD8/PD9 to that connection.

Build through the imported project. An existing local `Debug/makefile` may contain paths from the original developer's machine; let CubeIDE regenerate build output instead of reusing those files.

The clock configuration uses the internal HSI and PLL:

```text
16 MHz HSI / PLLM(8) * PLLN(96) / PLLP(6) = 32 MHz SYSCLK
AHB = APB1 = APB2 = 32 MHz
PWM timer prescaler = 32 - 1 -> 1 microsecond counter tick
```

## Firmware behavior

At startup, the application initializes GPIO, DMA, both UARTs, all timers, and ADC1. It then starts byte reception on USART1, ADC DMA, both encoders, and all four PWM outputs. It requests a 10 microsecond PWM period and 50% duty on every channel, then drives all six application outputs high. GPIO initialization briefly sets those outputs low first.

Each foreground iteration:

1. Echoes a completed USART1 block.
2. Prints the five analog voltages when the ADC-ready flag is set and both encoder flags are clear, then waits 1000 ms.
3. Polls both encoder counters and prints values for changed positions.
4. Mirrors the PC13 user input to PB7.
5. Waits another 500 ms.

UART transmission is blocking. Loop timing is therefore approximately 500 ms plus logging time, with another 1000 ms whenever the ADC logging branch runs. This is a peripheral demonstration with slow foreground polling.

### PWM control

The four helpers take a requested **period in microseconds**, followed by a requested duty percentage:

```c
Timer2_Set_Period_Duty(1000, 50);   /* PA15: request 1 ms, 50% duty */
Timer3_Set_Period_Duty(2000, 25);   /* PA6: request 2 ms, 25% duty */
Timer9_Set_Period_Duty(10000, 75);  /* PE5: request 10 ms, 75% duty */
Timer10_Set_Period_Duty(60000, 50); /* PF6: request 60 ms, 50% duty */
```

The report specifies requests from **10 to 60000 microseconds** and **0 to 100% duty**. The nominal period range corresponds to roughly 100 kHz down to 16.7 Hz, although the report loosely describes the lower frequency as about 15 Hz.

The current implementation retains these original correction formulas:

```text
ARR  = truncate(period * 100.2 / 100)
CCR1 = truncate((period * 100.2 / 100) * (duty + 2) / 100)
actual period = (ARR + 1) * 1 microsecond
```

`CCR1` is calculated from the floating-point period expression before `ARR` is rounded. For the default request `(10, 50)`, these expressions produce `ARR = 10` and `CCR1 = 5`: approximately **90.9 kHz** and **45.5% duty**, assuming the configured clock and PWM mode. Requested values are therefore approximate, and exact 0%/100% endpoints are not guaranteed. Inputs are not range-checked. Confirm pulse timing with an oscilloscope before connecting an application that depends on precise timing.

### Encoder readings

`Encoder_Init()` starts TIM1 and TIM4 after their generated initialization. Both use `TIM_ENCODERMODE_TI1`, a 16-bit counter, no prescaler, and input filter value 10.

```c
Encoder_Status direction1 = EncoderTIM1_Get_Status();
Encoder_Status direction2 = EncoderTIM4_Get_Status();
```

Each call updates the corresponding internal angle/revolution values and returns:

| Value | Meaning |
| --- | --- |
| `Incremented` (`+1`) | Sampled count increased |
| `Decremented` (`-1`) | Sampled count decreased |
| `Neutral` (`0`) | Sampled count did not change |

Clockwise/counterclockwise interpretation depends on phase wiring. The calculations in `main.c` are:

```text
sampled count = raw timer counter >> 1
angle         = sampled count * 360 / 600.0
revolutions   = sampled count / 600       (integer division)
```

The report mentions both 6000 and 600 pulses per revolution. The code uses **600 after dividing the raw counter by two**, giving a nominal 0.6 degree step on that scale. Verify one physical revolution against the actual encoder before using the reported angle. The angle can exceed 360 degrees; the revolution value is derived from the current unsigned counter and is not a persistent signed travel total. Counter rollover is not corrected, so direction can be misreported at wraparound.

The report connects phase A to channel 1, phase B to channel 2, and the encoder shield to ground to reduce noise. Its red/black/white/green wire colors describe the tested encoder only. Check your encoder's pinout and output voltage; its 5–24 V supply rating does not establish a suitable MCU signal level.

### Analog input acquisition

ADC1 continuously scans **IN0 through IN5** in rank order, using 12-bit resolution and 84-cycle sampling. DMA2 stream 0, channel 0 transfers six word-aligned values into `DMA_buffer[]` in circular mode.

`HAL_ADC_ConvCpltCallback()` converts each raw value using:

```c
ADC_buffer[i] = DMA_buffer[i] * (3.33 / 4096);
```

The callback forces `ADC_buffer[1]` to zero, and logging omits it. Thus six inputs are sampled but only five are reported. The implemented scale is **3.33 V**, whereas the report also describes a nominal 3.3 V reference. Calibrate `Vsense` to measured VDDA when accuracy matters. Keep analog test inputs within the report's 0–3.3 V range.

Typical message format, with illustrative values:

```text
ADCCH0: 1.650 , ADCCH2: 0.000 , ADCCH3: 3.299 , ADCCH4: 0.825 , ADCCH5: 2.475
Enco#1=>Degree:90.0 , Dir: 1 , Revo: 0
```

### Serial interfaces

Both UARTs use **115200 baud, 8N1, no hardware flow control**.

- **USART1** receives one byte at a time through `HAL_UART_Receive_IT()`. After `RX_BUFFER_SIZE` bytes (20 by default), its callback raises `Transfer_Cplt`. The foreground loop sends those bytes back using `SerialPutByte()`. Send exactly `12345678901234567890` without an appended newline for a simple block-echo check; fewer bytes do not trigger an echo. Wait for the response before sending another block.
- **USART3** carries debug output. With GCC, `printf()` calls the `_write()` hook in `syscalls.c`, which forwards characters to `__io_putchar()` in `main.c`. Each character is transmitted through USART3 with a blocking HAL call. RX is configured, but the demo does not start USART3 reception.

The report calls the interfaces RS232, but the MCU pins carry UART logic levels. Use a suitable transceiver for an RS232 connection, as described in the report, or a compatible UART adapter. Connect TX to the adapter's RX, RX to TX, and share ground.

### Digital I/O

```c
Write_HIGH_LOW_GPIOOUT_PIN0(SET);   /* PC8 high */
Write_HIGH_LOW_GPIOOUT_PIN0(RESET); /* PC8 low */
GPIO_PinState input0 = Read_GPIOIN_PINB0();
GPIO_PinState input1 = Read_GPIOIN_PINB1();
```

Output helpers `PIN0` through `PIN5` follow the table above. PB0 and PB1 use internal pull-ups; their read helpers are available but unused by the foreground demo. PC13 uses no internal pull and is read separately for the LED demonstration.

## Maintenance notes and current limitations

- **CubeMX regeneration:** the `.ioc` file saves PWM period `1000 - 1` and pulse `50`, whereas `main.c` contains manually edited period and pulse expressions outside `USER CODE` regions. Regeneration can replace them. Review the resulting diff, preserve the application formulas if desired, and recheck timer startup behavior. Custom pin macros currently live in `main.c`; regeneration may also emit them into `main.h`.
- **Serial buffering:** USART1 immediately starts filling the same buffer again after a complete block. New data can overwrite a pending echo while the foreground loop is delayed. There is no queue, ownership handoff, or overrun recovery suitable for a continuous stream. The current callback also assumes a block size greater than one.
- **Interrupt sharing:** ADC and UART buffers/flags are shared with the foreground loop without a synchronization scheme or `volatile` qualifiers. ADC conversion results are not read as an atomic six-channel snapshot. Review ownership and visibility before relying on optimized builds; `volatile` alone would not solve buffer races.
- **ADC restart:** the completion callback calls `HAL_ADC_Start_DMA()` even though DMA is circular, and ignores its return status. Revisit this when changing acquisition behavior.
- **Encoder channel selection:** startup uses logical OR (`TIM_CHANNEL_1 || TIM_CHANNEL_2`). With the bundled HAL, the resulting value takes the default branch that enables both channels. `TIM_CHANNEL_ALL` would express the intent clearly; review this dependency before changing HAL versions.
- **Hardware validation:** this documentation/cleanup pass preserves the executable application logic. A full ARM firmware build and on-board measurements have not been performed during this pass.

After building, check the debug console, one complete serial echo block, all four PWM pins, one physical revolution of each encoder in both directions, each analog input, and the digital I/O on the board. Use newly generated firmware rather than old files left in a local build directory.

## Source notices

STMicroelectronics and Arm copyright/license notices are retained in their source files. Consult those notices for the bundled components. This documentation does not assign a new license to the original application or reports.
