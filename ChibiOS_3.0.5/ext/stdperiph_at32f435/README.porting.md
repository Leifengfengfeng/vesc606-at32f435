# AT32F435/437 StdPeriph import

The `inc` and `src` directories were imported without source changes from:

```text
AT32F435_437_Firmware_Library_V2.2.6/libraries/drivers
```

The initial SHA-256 comparison found every copied driver header and source
identical to the V2.2.6 source. The project-level module selection header is
kept at `hwconf/at32f435_437_conf.h`, matching the role of
`hwconf/stm32f4xx_conf.h` in the upstream VESC tree. Application and LLD
code include that one header rather than listing individual peripheral headers.

`at32lib.mk` describes the imported source and include paths. The AT32
platform makefile selects it explicitly. Driver release notes are retained
beside this file; CMSIS/SVD, USB middleware and vendor manuals live in their
own corresponding platform and documentation directories.
