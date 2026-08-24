# AT32F435 ChibiOS bring-up image

This target validates the first native AT32 platform pieces: ChibiOS startup,
the official 288 MHz clock sequence, contiguous 384 KiB SRAM layout, PAL and
periodic SysTick. The stage-B GPIO test configures only the 72_240DHP green LED
on PB5. The PB7 red LED and all TMR1 power-stage and filter-control pins remain reset-state
inputs.

Build from the repository root with `make at32_bringup`.

The resulting image starts at `0x08000000` and is intended only for direct SWD
bench testing with the motor power stage disabled. It is not compatible with
the existing VESC application/bootloader layout and must not be distributed as
a VESC firmware image.

The temporary target assumptions are `AT32F435RGT7` and an 8 MHz HEXT. The
clock implementation rejects other crystal values at compile time until a new
PLL configuration is reviewed.

## VS Code and J-Link

The repository includes a Cortex-Debug configuration for `AT32F435RGT7` over
SWD at an initial speed of 1 MHz. Select one of these configurations in the
Run and Debug view:

- `AT32 Bring-up: Build, flash, debug (J-Link)` builds the image, programs it
  at `0x08000000`, resets the MCU and stops at `main`.
- `AT32 Bring-up: Attach only, no flash (J-Link)` connects to the image already
  running on the MCU without programming flash. Attaching can still halt the
  processor.

Useful watch expressions are `at32_bringup_core_clock`,
`at32_bringup_data_probe`, `at32_bringup_bss_probe` and
`at32_bringup_heartbeat`. A successful startup reports a core clock of
`288000000`, preserves the data probe, clears the BSS probe and increments the
heartbeat approximately every 100 ms.

The PB5 LED is driven by a separate ChibiOS thread. It toggles every 500 ms,
so PB5 must measure as a 1 Hz square wave with a 50 percent duty cycle.
`at32_bringup_led_edges` and `at32_bringup_led_thread_runs` increment twice per
second. A valid GPIO setup reports `at32_bringup_gpio_status == 0x7f`, while
`at32_bringup_failure` and `at32_bringup_gpio_mismatch_count` remain zero.

Do not run this image with motor power connected. The image intentionally does
not configure TMR1, ADC, DMA, a gate driver, or any hardware brake path.
