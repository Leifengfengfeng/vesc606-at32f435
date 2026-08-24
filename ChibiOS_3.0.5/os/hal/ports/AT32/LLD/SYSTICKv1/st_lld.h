/* Cortex-M SysTick low-level driver for the AT32 bring-up port. */

#ifndef _ST_LLD_H_
#define _ST_LLD_H_

#include "mcuconf.h"

#if !defined(AT32_ST_IRQ_PRIORITY)
#define AT32_ST_IRQ_PRIORITY                8U
#endif

void st_lld_init(void);

/* Alarm APIs are not meaningful in periodic mode, but st.c needs them. */
static inline systime_t st_lld_get_counter(void) {
  return (systime_t)0;
}

static inline void st_lld_start_alarm(systime_t time) {
  (void)time;
}

static inline void st_lld_stop_alarm(void) {
}

static inline void st_lld_set_alarm(systime_t time) {
  (void)time;
}

static inline systime_t st_lld_get_alarm(void) {
  return (systime_t)0;
}

static inline bool st_lld_is_alarm_active(void) {
  return false;
}

#endif /* _ST_LLD_H_ */
