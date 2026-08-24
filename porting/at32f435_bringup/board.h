/* Hardware-neutral AT32F435 bring-up board definition. */

#ifndef _BOARD_H_
#define _BOARD_H_

#define BOARD_AT32F435_BRINGUP
#define BOARD_NAME                          "AT32F435 ChibiOS bring-up"

/* 72_240DHP stage-B bench output. No power-stage pin is enabled. */
#define AT32_BRINGUP_LED_PORT                GPIOB
#define AT32_BRINGUP_LED_PAD                 5U
#define AT32_BRINGUP_LED_HALF_PERIOD_MS      500U

#ifdef __cplusplus
extern "C" {
#endif
  void boardInit(void);
#ifdef __cplusplus
}
#endif

#endif /* _BOARD_H_ */
