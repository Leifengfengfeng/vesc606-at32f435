#ifndef _BOARD_H_
#define _BOARD_H_

/* Shared ChibiOS board declaration. Pin ownership stays in each hw_*.c/.h. */
#define BOARD_VESC_AT32F435
#define BOARD_NAME                  "VESC AT32F435"

#if !defined(_FROM_ASM_)
#ifdef __cplusplus
extern "C" {
#endif
void boardInit(void);
#ifdef __cplusplus
}
#endif
#endif

#endif /* _BOARD_H_ */
