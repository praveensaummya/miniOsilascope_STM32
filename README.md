# STM32F103 dual-channel oscilloscope acquisition

This PlatformIO firmware uses the native STM32CubeF1 HAL. `main.c` initializes
the 72 MHz HSE/PLL clock before enabling acquisition. ADC1
and ADC2 operate in regular simultaneous dual mode, TIM2 channel 2 compare
events trigger both conversions, DMA1 channel 1 fills two alternating
512-pair blocks, and
USART3 DMA sends framed samples to the ESP32.

## Upload with the Maple bootloader on Ubuntu

The PlatformIO environment uses STM32Cube, so it uploads through `dfu-util`
directly rather than switching the firmware to the Arduino Maple framework.
The current Maple 003 bootloader reports DFU alternate setting 2 at
`0x08002000`; the linker places the vector table there, leaving the bootloader's
first 8 KiB intact. Install `dfu-util` (`sudo apt install dfu-util`) if needed.

1. Connect the board over USB and double-tap RESET to enter Maple bootloader
   mode. Confirm it appears as `1eaf:0003` with `dfu-util -l`.
2. From the project directory, run `pio run -t upload` (or use PlatformIO's
   **Upload** action in VS Code).
3. If PlatformIO cannot find `pio` in a terminal, use the PlatformIO IDE's
   integrated terminal or run `~/.platformio/penv/bin/pio run -t upload`.
4. Tap RESET once to start the newly uploaded firmware.

The USB device must be in bootloader mode when the upload command starts. The
debug serial monitor is a separate UART/USB-serial connection; configure
`monitor_port` for that adapter if you want to use it.

## Pin assignment

| Signal | STM32 pin | Peripheral |
| --- | --- | --- |
| CH1 high-gain ADC output | PA0 | ADC1_IN0 |
| CH1 low-gain ADC output | PA1 | ADC1_IN1 |
| CH2 high-gain ADC output | PA2 | ADC2_IN2 |
| CH2 low-gain ADC output | PA3 | ADC2_IN3 |
| ESP32 RX | PB10 | USART3_TX |
| ESP32 TX | PB11 | USART3_RX |
| CH340 / USB serial RX/TX | PA9/PA10 | USART1 debug console, 115200 8N1 |
| Common ground | GND | Connect both boards |

The gain bits select the ADC input pin, not an on-chip programmable gain:
bit 0 set selects CH1 PA1 instead of PA0; bit 1 set selects CH2 PA3 instead
of PA2. Only one gain output per channel is sampled at a time. Choose the
appropriate analog front-end output and ensure the input never exceeds the
STM32 analog supply rails.

## Acquisition and throughput

The ADC clock is PCLK2/6 (12 MHz at 72 MHz SYSCLK), with the shortest 1.5
cycle sampling interval. TIM2 is configured with a 72 MHz timer clock and its
channel 2 compare event as the ADC trigger. The runtime sampling command
accepts 10 kSPS through 850 kSPS; timer divisors are rounded up to ensure the
trigger rate does not exceed the requested rate. The F103 ADC conversion takes 14 ADC cycles at this sampling
time, so the 12 MHz ADC clock cannot reliably convert at 1 MSPS.

Each DMA word contains one simultaneous pair: ADC1/CH1 in bits 0-15 and
ADC2/CH2 in bits 16-31. The two DMA halves each hold 512 pairs. A half/full
interrupt only marks a block ready; the main loop packages it and starts UART
DMA. Blocks that are not serviced before the DMA wraps are counted as dropped.
This is necessary because the UART cannot keep up with the ADC at high rates:
the 2057-byte frame takes about 22.4 ms at 921600 baud and 10.3 ms at 2 Mbaud.
Use a capture rate commensurate with the serial bandwidth (about 22 kpair/s
maximum at 921600 baud or 49 kpair/s at 2 Mbaud before protocol/processing
overhead).

## Waveform frame

All multibyte values are little-endian. The fixed-size frame is 2057 bytes:

`AA 55 | 01 | gain-mask | 00 08 | 512 x CH1 uint16 | 512 x CH2 uint16 | XOR | 0D 0A`

The payload-length field is 2048 bytes (`0x0800`). XOR is computed over the
first six header bytes and all payload bytes; the checksum and CR/LF trailer
are excluded.

## ESP32 command frame

Commands use `A5 5A | opcode | payload-length | payload | XOR`. XOR covers the
opcode, length, and payload bytes. Supported opcodes:

| Opcode | Length | Payload |
| --- | ---: | --- |
| `0x01` | 4 | Sampling rate in Hz, unsigned little-endian, 10000-850000 |
| `0x02` | 1 | Gain mask, bit 0 selects CH1 low range and bit 1 CH2 low range |
| `0x03` | 1 | Acquisition pause: `0` resumes, `1` pauses |
| `0x04` | 4 | UART link test: ASCII `PING`; STM32 responds with opcode `0x84` and ASCII `PONG` |
| `0x05` | 1 | Temporary test mode: `1` pauses ADC/DMA capture, `0` resumes it |

The STM32 USART1 debug console is available through the board's CH340 USB
serial connection at 115200 baud, 8N1. Enter `help`, `status`, `esp_ping`,
`test on`, or `test off` in a serial terminal. `esp_ping` sends a PING from
the STM32 to the ESP32 and reports the PONG round-trip time or timeout on the
CH340 terminal. This tests the reverse command/response path independently
of monitoring waveform data. `test on` and `test off` pause/resume only the
STM32 acquisition; use the ESP32 serial console's corresponding `test on`
and `test off` commands when you also want its decoder mode to track capture.

The PONG reply uses the same `A5 5A | opcode | length | payload | XOR`
envelope. Its checksum covers opcode, length, and payload. A pending reply is
sent after any in-progress waveform DMA transfer completes.

Test-mode acknowledgements use reply opcode `0x85`, length 2, with payload
`[requested-mode, status]` (`status=0` means accepted). While test mode is on,
ADC and DMA acquisition are stopped, pending sample blocks are discarded, and
the firmware does not queue waveform frames. `test off` restarts acquisition
with a fresh DMA buffer.

## STM32CubeMX-equivalent setup

The project initializes these settings in HAL code; use the following as the
CubeMX configuration if recreating the project in a CubeMX-generated HAL
application:

1. Select STM32F103C8Tx, external HSE crystal, SYSCLK 72 MHz (HSE x9), AHB
   divide-by-1, APB1 divide-by-2, APB2 divide-by-1, Flash latency 2, and ADC
   prescaler PCLK2/6.
2. Set PA0-PA3 to Analog. Configure ADC1 and ADC2 for 12-bit, right-aligned,
   single regular conversion, no continuous or scan mode, 1.5-cycle sampling.
   Set ADC1 regular external trigger to TIM2_CC2 rising edge. Configure ADC
   multimode as regular simultaneous and DMA access mode 1. Configure DMA1
   channel 1 for ADC1, peripheral-to-memory, word alignment, memory increment,
   circular mode, very-high priority.
3. Configure TIM2 as an up-counter with PSC=0, ARR=7199 and channel 2 output
   compare in timing mode at CCR2=3600 for the default 10 kHz trigger. Enable
   channel 2 compare and select TIM2_CC2 as the ADC trigger. No GPIO
   alternate-function output is needed for the internal compare event; keep
   PA1 in analog mode.
4. Configure PB10/PB11 as USART3 TX/RX, 921600 baud, 8 data bits, no parity,
   one stop bit, no flow control. Configure DMA1 channel 2 for USART3_TX,
   memory-to-peripheral, byte alignment, memory increment, normal mode. Enable
   USART3 and DMA1 channel 2 interrupts; RX uses a byte interrupt.
5. Keep PA9/PA10 assigned to USART1 if a separate debug serial bridge uses
   them. Avoid reassignment of the ADC, USART3, TIM2, and DMA pins/channels.

The project uses PlatformIO's `stm32cube` framework, so `main.c` owns the
startup routine and provides `SystemClock_Config()` directly.
