/*
 * AT32F435 ChibiOS scheduler bring-up image.
 *
 * Inspect these volatile variables with a debugger. The main thread updates
 * at32_bringup_heartbeat every 100 ms. A second thread drives only the
 * 72_240DHP green LED on PB5 with a 1 Hz square wave.
 */

#include "ch.h"
#include "hal.h"

#define AT32_BRINGUP_DATA_SIGNATURE         0x43560606U

#define AT32_BRINGUP_FAILURE_NONE           0U
#define AT32_BRINGUP_FAILURE_DATA           1U
#define AT32_BRINGUP_FAILURE_BSS            2U
#define AT32_BRINGUP_FAILURE_CLOCK          3U
#define AT32_BRINGUP_FAILURE_GPIO_CONFIG    4U
#define AT32_BRINGUP_FAILURE_THREAD_CREATE  5U

#define AT32_BRINGUP_GPIO_LED_MODE          (1U << 0U)
#define AT32_BRINGUP_GPIO_LED_PUSHPULL      (1U << 1U)
#define AT32_BRINGUP_GPIO_LED_MODERATE      (1U << 2U)
#define AT32_BRINGUP_GPIO_LED_NO_PULL       (1U << 3U)
#define AT32_BRINGUP_GPIO_LED_INITIAL_LOW   (1U << 4U)
#define AT32_BRINGUP_GPIO_POWERSTAGE_SAFE   (1U << 5U)
#define AT32_BRINGUP_GPIO_AUX_OUTPUTS_SAFE  (1U << 6U)

#define AT32_BRINGUP_GPIO_EXPECTED_STATUS   \
  (AT32_BRINGUP_GPIO_LED_MODE |             \
   AT32_BRINGUP_GPIO_LED_PUSHPULL |         \
   AT32_BRINGUP_GPIO_LED_MODERATE |         \
   AT32_BRINGUP_GPIO_LED_NO_PULL |          \
   AT32_BRINGUP_GPIO_LED_INITIAL_LOW |      \
   AT32_BRINGUP_GPIO_POWERSTAGE_SAFE |      \
   AT32_BRINGUP_GPIO_AUX_OUTPUTS_SAFE)

#define AT32_GPIO_MODE_FIELD(pin)            (3U << ((pin) * 2U))

#define AT32_BRINGUP_PWM_GPIOA_MASK          \
  (AT32_GPIO_MODE_FIELD(8U) |                \
   AT32_GPIO_MODE_FIELD(9U) |                \
   AT32_GPIO_MODE_FIELD(10U))

#define AT32_BRINGUP_PWM_GPIOB_MASK          \
  (AT32_GPIO_MODE_FIELD(13U) |               \
   AT32_GPIO_MODE_FIELD(14U) |               \
   AT32_GPIO_MODE_FIELD(15U))

#define AT32_BRINGUP_LED_MODE_SHIFT          (AT32_BRINGUP_LED_PAD * 2U)
#define AT32_BRINGUP_LED_MODE_MASK            \
  AT32_GPIO_MODE_FIELD(AT32_BRINGUP_LED_PAD)
#define AT32_BRINGUP_LED_BIT                  \
  (1U << AT32_BRINGUP_LED_PAD)

static THD_WORKING_AREA(at32_bringup_led_wa, 256U);

volatile uint32_t at32_bringup_data_probe = AT32_BRINGUP_DATA_SIGNATURE;
volatile uint32_t at32_bringup_bss_probe;
volatile uint32_t at32_bringup_heartbeat;
volatile uint32_t at32_bringup_core_clock;
volatile uint32_t at32_bringup_failure;
volatile uint32_t at32_bringup_gpio_status;
volatile uint32_t at32_bringup_led_state;
volatile uint32_t at32_bringup_led_latch;
volatile uint32_t at32_bringup_led_input;
volatile uint32_t at32_bringup_led_edges;
volatile uint32_t at32_bringup_led_thread_runs;
volatile uint32_t at32_bringup_gpio_mismatch_count;

static void at32_bringup_halt(uint32_t failure) {

  at32_bringup_failure = failure;
  while (true) {
  }
}

static uint32_t at32_bringup_read_gpio_status(void) {
  uint32_t status = 0U;

  if ((AT32_BRINGUP_LED_PORT->cfgr & AT32_BRINGUP_LED_MODE_MASK) ==
      ((uint32_t)GPIO_MODE_OUTPUT << AT32_BRINGUP_LED_MODE_SHIFT)) {
    status |= AT32_BRINGUP_GPIO_LED_MODE;
  }

  if ((AT32_BRINGUP_LED_PORT->omode & AT32_BRINGUP_LED_BIT) == 0U) {
    status |= AT32_BRINGUP_GPIO_LED_PUSHPULL;
  }

  if ((AT32_BRINGUP_LED_PORT->odrvr & AT32_BRINGUP_LED_MODE_MASK) ==
      ((uint32_t)GPIO_DRIVE_STRENGTH_MODERATE <<
       AT32_BRINGUP_LED_MODE_SHIFT)) {
    status |= AT32_BRINGUP_GPIO_LED_MODERATE;
  }

  if ((AT32_BRINGUP_LED_PORT->pull & AT32_BRINGUP_LED_MODE_MASK) ==
      ((uint32_t)GPIO_PULL_NONE << AT32_BRINGUP_LED_MODE_SHIFT)) {
    status |= AT32_BRINGUP_GPIO_LED_NO_PULL;
  }

  if ((AT32_BRINGUP_LED_PORT->odt & AT32_BRINGUP_LED_BIT) == 0U) {
    status |= AT32_BRINGUP_GPIO_LED_INITIAL_LOW;
  }

  /* 72_240DHP TMR1 CH1..3 and complementary outputs remain inputs. */
  if (((GPIOA->cfgr & AT32_BRINGUP_PWM_GPIOA_MASK) == 0U) &&
      ((GPIOB->cfgr & AT32_BRINGUP_PWM_GPIOB_MASK) == 0U)) {
    status |= AT32_BRINGUP_GPIO_POWERSTAGE_SAFE;
  }

  /*
   * PB7 red LED, PC9 phase filter, PC12 reserved AUX and PD2 current filter
   * are deliberately not part of this minimal test and must stay inputs.
   */
  if (((GPIOC->cfgr & AT32_GPIO_MODE_FIELD(9U)) == 0U) &&
      ((GPIOC->cfgr & AT32_GPIO_MODE_FIELD(12U)) == 0U) &&
      ((GPIOD->cfgr & AT32_GPIO_MODE_FIELD(2U)) == 0U) &&
      ((GPIOB->cfgr & AT32_GPIO_MODE_FIELD(7U)) == 0U)) {
    status |= AT32_BRINGUP_GPIO_AUX_OUTPUTS_SAFE;
  }

  return status;
}

static THD_FUNCTION(at32_bringup_led_thread, arg) {
  uint32_t state = PAL_LOW;

  (void)arg;
  chRegSetThreadName("at32-gpio");

  while (true) {
    chThdSleepMilliseconds(AT32_BRINGUP_LED_HALF_PERIOD_MS);

    state ^= 1U;
    palWritePad(AT32_BRINGUP_LED_PORT, AT32_BRINGUP_LED_PAD, state);

    at32_bringup_led_state = state;
    at32_bringup_led_latch =
      (palReadLatch(AT32_BRINGUP_LED_PORT) >> AT32_BRINGUP_LED_PAD) & 1U;
    at32_bringup_led_input =
      palReadPad(AT32_BRINGUP_LED_PORT, AT32_BRINGUP_LED_PAD);
    at32_bringup_led_edges++;
    at32_bringup_led_thread_runs++;

    if ((at32_bringup_led_latch != state) ||
        (at32_bringup_led_input != state)) {
      at32_bringup_gpio_mismatch_count++;
    }
  }
}

int main(void) {

  halInit();
  chSysInit();

  at32_bringup_core_clock = SystemCoreClock;
  if (at32_bringup_data_probe != AT32_BRINGUP_DATA_SIGNATURE) {
    at32_bringup_halt(AT32_BRINGUP_FAILURE_DATA);
  }
  if (at32_bringup_bss_probe != 0U) {
    at32_bringup_halt(AT32_BRINGUP_FAILURE_BSS);
  }
  if (at32_bringup_core_clock != AT32_HCLK) {
    at32_bringup_halt(AT32_BRINGUP_FAILURE_CLOCK);
  }

  at32_bringup_gpio_status = at32_bringup_read_gpio_status();
  if (at32_bringup_gpio_status != AT32_BRINGUP_GPIO_EXPECTED_STATUS) {
    at32_bringup_halt(AT32_BRINGUP_FAILURE_GPIO_CONFIG);
  }

  if (chThdCreateStatic(at32_bringup_led_wa,
                        sizeof(at32_bringup_led_wa),
                        NORMALPRIO,
                        at32_bringup_led_thread,
                        NULL) == NULL) {
    at32_bringup_halt(AT32_BRINGUP_FAILURE_THREAD_CREATE);
  }

  while (true) {
    at32_bringup_heartbeat++;
    chThdSleepMilliseconds(100U);
  }
}
