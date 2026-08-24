/*
    ChibiOS - Copyright (C) 2006..2015 Giovanni Di Sirio.

    This file is part of ChibiOS.

    ChibiOS is free software; you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation; either version 3 of the License, or
    (at your option) any later version.
*/

/**
 * @file    AT32F435_437/cmparams.h
 * @brief   ARM Cortex-M4 parameters for the AT32F435/437 family.
 *
 * The external IRQ range is 0..114 in the Artery V2.2.6 CMSIS header.
 * ChibiOS requires the vector count to be rounded up to a multiple of eight.
 */

#ifndef _CMPARAMS_H_
#define _CMPARAMS_H_

#define CORTEX_MODEL            4
#define CORTEX_HAS_FPU          1
#define CORTEX_PRIORITY_BITS    4
#define CORTEX_NUM_VECTORS      120

#if !defined(_FROM_ASM_)

/*
 * The build must define the exact ordering code, for example
 * AT32F435RGT7. The vendor header deliberately emits an error when no exact
 * device is selected, preventing an accidental generic or STM32 build.
 */
/*
 * ChibiOS defines TRUE/FALSE as macros before including cmparams.h, while
 * Artery's CMSIS header declares enum constants with those names. Temporarily
 * hide the ChibiOS macros so the unmodified vendor header remains usable.
 */
#if defined(FALSE) || defined(TRUE)
#define AT32_RESTORE_CHIBIOS_BOOL_MACROS
#undef FALSE
#undef TRUE
#endif

#include "at32f435_437.h"

#if defined(AT32_RESTORE_CHIBIOS_BOOL_MACROS)
#define FALSE                   0
#define TRUE                    1
#undef AT32_RESTORE_CHIBIOS_BOOL_MACROS
#endif

#if CORTEX_MODEL != __CORTEX_M
#error "CMSIS __CORTEX_M mismatch"
#endif

#if CORTEX_HAS_FPU != __FPU_PRESENT
#error "CMSIS __FPU_PRESENT mismatch"
#endif

#if CORTEX_PRIORITY_BITS != __NVIC_PRIO_BITS
#error "CMSIS __NVIC_PRIO_BITS mismatch"
#endif

#endif /* !defined(_FROM_ASM_) */

#endif /* _CMPARAMS_H_ */
