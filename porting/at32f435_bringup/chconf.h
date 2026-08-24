/* The first AT32 image uses the same reviewed RT kernel policy as VESC. */

#ifndef _AT32_BRINGUP_CHCONF_WRAPPER_H_
#define _AT32_BRINGUP_CHCONF_WRAPPER_H_

#include "../../chconf.h"

/* The production hook calls VESC motor shutdown code. This neutral image has
   no power-stage code, so a kernel halt needs no board callback. */
#undef CH_CFG_SYSTEM_HALT_HOOK
#define CH_CFG_SYSTEM_HALT_HOOK(reason) { (void)(reason); }

#endif /* _AT32_BRINGUP_CHCONF_WRAPPER_H_ */
