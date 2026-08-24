/*
	AT32F435 TMR1 foundation for the VESC FOC PWM path.

	This is the native AT32 implementation of the first hardware-dependent
	part of mcpwm_foc. The ordinary/preempt ADC sequences, synchronized
	TMR2 sampling trigger and common DMA foundation are also implemented.
	The FOC ISR and every path that lets ADC data change PWM remain disabled.
*/

#ifndef MCPWM_FOC_AT32_H_
#define MCPWM_FOC_AT32_H_

#include <stdbool.h>
#include <stdint.h>

#define MCPWM_FOC_AT32_TIMER_CLOCK_HZ     288000000U
#define MCPWM_FOC_AT32_F_ZV_HZ            24000U
#define MCPWM_FOC_AT32_PERIOD              \
	(MCPWM_FOC_AT32_TIMER_CLOCK_HZ / MCPWM_FOC_AT32_F_ZV_HZ)
#define MCPWM_FOC_AT32_OUTPUT_HZ           \
	(MCPWM_FOC_AT32_TIMER_CLOCK_HZ / (2U * MCPWM_FOC_AT32_PERIOD))
#define MCPWM_FOC_AT32_DEADTIME_REG        0x85U
#define MCPWM_FOC_AT32_ADC_CLOCK_HZ        72000000U
#define MCPWM_FOC_AT32_ADC_STATUS_EXPECTED 0xFFU

extern volatile uint16_t ADC_Value[];
extern volatile uint32_t at32_adc_dma_full_count;
extern volatile uint32_t at32_adc_dma_error_count;
extern volatile uint32_t at32_adc1_overflow_count;
extern volatile uint32_t at32_adc2_overflow_count;
extern volatile uint32_t at32_adc3_overflow_count;
extern volatile uint32_t at32_adc_fault_latched;

void mcpwm_foc_at32_init(void);
bool mcpwm_foc_at32_adc_init(void);
void mcpwm_foc_at32_adc_stop(void);
void mcpwm_foc_at32_stop(void);
uint32_t mcpwm_foc_at32_status(void);
uint32_t mcpwm_foc_at32_adc_status(void);

#endif /* MCPWM_FOC_AT32_H_ */
