/* ChibiOS MCU configuration for AT32F435RGT7. */

#ifndef _MCUCONF_H_
#define _MCUCONF_H_

#define AT32_ST_IRQ_PRIORITY                8U
#define AT32_SERIAL_USE_USART1              TRUE
#define AT32_SERIAL_USART1_PRIORITY         7U
#define AT32_SERIAL_USE_USART3              TRUE
#define AT32_SERIAL_USART3_PRIORITY         7U
#define AT32_SERIAL_USE_UART4                TRUE
#define AT32_SERIAL_UART4_PRIORITY           7U
#define AT32_CAN_USE_CAN1                   TRUE
#define AT32_CAN_CAN1_IRQ_PRIORITY          9U
#define AT32_I2C_USE_I2C2                   TRUE
#define AT32_I2C_I2C2_IRQ_PRIORITY          10U
#define AT32_SPI_USE_SPI1                    TRUE
#define AT32_SPI_SPI1_IRQ_PRIORITY           10U
#define AT32_ICU_USE_TMR4                    TRUE
#define AT32_ICU_IRQ_PRIORITY                7U
#define AT32_USB_OTGFS1_IRQ_PRIORITY         10U

/* Keep the complete upstream halconf.h intact. These HAL frontends remain
 * disabled only until their native AT32 LLDs are implemented. USB CDC uses
 * the Artery device middleware directly and therefore does not use the
 * ChibiOS USB/SERIAL_USB frontend yet. */
#define HAL_USE_PAL                         TRUE
#define HAL_USE_ADC                         FALSE
#define HAL_USE_CAN                         TRUE
#define HAL_USE_DAC                         FALSE
#define HAL_USE_EXT                         FALSE
#define HAL_USE_GPT                         FALSE
#define HAL_USE_I2C                         TRUE
#define HAL_USE_I2S                         FALSE
#define HAL_USE_ICU                         TRUE
#define HAL_USE_MAC                         FALSE
#define HAL_USE_MMC_SPI                     FALSE
#define HAL_USE_PWM                         FALSE
#define HAL_USE_RTC                         FALSE
#define HAL_USE_SDC                         FALSE
#define HAL_USE_SERIAL                      TRUE
#define HAL_USE_SERIAL_USB                  FALSE
#define HAL_USE_SPI                         TRUE
#define HAL_USE_UART                        FALSE
#define HAL_USE_USB                         FALSE
#define CAN_USE_SLEEP_MODE                  FALSE

#endif /* _MCUCONF_H_ */
