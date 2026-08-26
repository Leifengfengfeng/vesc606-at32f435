#ifndef __AT32F435_437_CONF_H
#define __AT32F435_437_CONF_H

#if !defined(HEXT_VALUE)
#define HEXT_VALUE ((uint32_t)8000000U)
#endif

#define HEXT_STARTUP_TIMEOUT ((uint16_t)0x3000U)
#define HICK_VALUE           ((uint32_t)8000000U)
#define LEXT_VALUE           ((uint32_t)32768U)

/* The bootloader deliberately enables only the peripherals it uses. */
#define CRM_MODULE_ENABLED
#define GPIO_MODULE_ENABLED
#define FLASH_MODULE_ENABLED
#define WDT_MODULE_ENABLED

#include "at32f435_437_crm.h"
#include "at32f435_437_gpio.h"
#include "at32f435_437_flash.h"
#include "at32f435_437_wdt.h"

#endif
