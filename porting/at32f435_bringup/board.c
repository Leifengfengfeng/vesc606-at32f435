/* Safe board hooks for the 72_240DHP AT32 bring-up image. */

#include "hal.h"

#if HAL_USE_PAL || defined(__DOXYGEN__)
/* Preserve every GPIO reset state, including SWD and power-stage pins. */
const PALConfig pal_default_config = {
  0U,
  {{0U, 0U, 0U, 0U, 0U, 0U, 0U}}
};
#endif

void __early_init(void) {

  /* ChibiOS generic crt0 does not call the vendor SystemInit hook. */
  SystemInit();
  at32_clock_init();
}

void boardInit(void) {

  /*
   * 72_240DHP identifies PB5 as the green status LED. Set the output latch low
   * before changing the mode so the pin cannot generate a high-going glitch.
   * Moderate drive is sufficient for an indicator and reduces edge current.
   * All motor-control and filter pins remain in their reset input state.
   */
  palClearPad(AT32_BRINGUP_LED_PORT, AT32_BRINGUP_LED_PAD);
  palSetPadMode(AT32_BRINGUP_LED_PORT,
                AT32_BRINGUP_LED_PAD,
                PAL_AT32_MODE_OUTPUT |
                PAL_AT32_OTYPE_PUSHPULL |
                PAL_AT32_DRIVE_MODERATE |
                PAL_AT32_PULL_NONE);
}
