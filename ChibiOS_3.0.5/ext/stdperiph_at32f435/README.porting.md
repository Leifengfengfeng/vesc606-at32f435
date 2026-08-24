# AT32F435/437 StdPeriph import

The `inc` and `src` directories are copied without source changes from:

```text
AT32F435_437_Firmware_Library_V2.2.6/libraries/drivers
```

The initial SHA-256 comparison found every copied driver header and source
identical to the V2.2.6 source. `inc/at32f435_437_conf.h` is copied from the
AT-START-F435 template because the driver sources include that project-level
configuration header.

`at32lib.mk` only describes source and include paths. It does not imply that
the STM32 ChibiOS HAL/LLD can drive AT32 peripherals. The future AT32 platform
makefile must select this library explicitly; the existing STM32 makefile and
library remain the default during the port.

