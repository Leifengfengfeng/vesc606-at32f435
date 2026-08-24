/* ChibiOS PAL low-level driver for the native AT32 GPIO register layout. */

#include "hal.h"

#if HAL_USE_PAL || defined(__DOXYGEN__)

static gpio_type *const gpio_ports[8] = {
  GPIOA, GPIOB, GPIOC, GPIOD, GPIOE, GPIOF, GPIOG, GPIOH
};

static const crm_periph_clock_type gpio_clocks[8] = {
  CRM_GPIOA_PERIPH_CLOCK, CRM_GPIOB_PERIPH_CLOCK,
  CRM_GPIOC_PERIPH_CLOCK, CRM_GPIOD_PERIPH_CLOCK,
  CRM_GPIOE_PERIPH_CLOCK, CRM_GPIOF_PERIPH_CLOCK,
  CRM_GPIOG_PERIPH_CLOCK, CRM_GPIOH_PERIPH_CLOCK
};

static void initgpio(gpio_type *gpiop, const at32_gpio_setup_t *config) {

  /* Program the latch and electrical attributes before enabling outputs. */
  gpiop->odt   = config->odt;
  gpiop->omode = config->omode;
  gpiop->odrvr = config->odrvr;
  gpiop->pull  = config->pull;
  gpiop->muxl  = config->muxl;
  gpiop->muxh  = config->muxh;
  gpiop->cfgr  = config->cfgr;
}

void _pal_lld_init(const PALConfig *config) {
  uint32_t i;

  for (i = 0U; i < 8U; i++) {
    crm_periph_clock_enable(gpio_clocks[i], TRUE);
  }

  if (config == NULL) {
    return;
  }

  for (i = 0U; i < 8U; i++) {
    if ((config->configured_ports & (1U << i)) != 0U) {
      initgpio(gpio_ports[i], &config->ports[i]);
    }
  }
}

void _pal_lld_setgroupmode(ioportid_t port,
                           ioportmask_t mask,
                           iomode_t mode) {
  uint32_t pin = 0U;
  uint32_t gpio_mode = (mode & PAL_AT32_MODE_MASK) >> 0U;
  uint32_t output_type = (mode & PAL_AT32_OTYPE_MASK) >> 2U;
  uint32_t drive = (mode & PAL_AT32_DRIVE_MASK) >> 3U;
  uint32_t pull = (mode & PAL_AT32_PULL_MASK) >> 5U;
  uint32_t mux = (mode & PAL_AT32_MUX_MASK) >> 7U;

  osalDbgAssert(drive != 3U, "reserved AT32 GPIO drive value");

  while (mask != 0U) {
    if ((mask & 1U) != 0U) {
      uint32_t bit1 = 1U << pin;
      uint32_t bit2 = 3U << (pin * 2U);
      uint32_t mux_shift = (pin & 7U) * 4U;
      uint32_t mux_mask = 15U << mux_shift;

      if (pin < 8U) {
        port->muxl = (port->muxl & ~mux_mask) | (mux << mux_shift);
      } else {
        port->muxh = (port->muxh & ~mux_mask) | (mux << mux_shift);
      }

      port->omode = (port->omode & ~bit1) | (output_type << pin);
      port->odrvr = (port->odrvr & ~bit2) | (drive << (pin * 2U));
      port->pull  = (port->pull & ~bit2) | (pull << (pin * 2U));

      /* Mode is written last so an output cannot glitch during reconfigure. */
      port->cfgr = (port->cfgr & ~bit2) | (gpio_mode << (pin * 2U));
    }

    mask >>= 1U;
    pin++;
  }
}

#endif /* HAL_USE_PAL */
