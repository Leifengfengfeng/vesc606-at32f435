# AT32F435 source layout

The VESC application is selected by board, while all three boards use the same
AT32F435RGT7 platform port.

- `hwconf/board.c` and `hwconf/board.h`: shared ChibiOS board hooks.
- `hwconf/<board>/hw_*.c` and `hwconf/<board>/hw_*.h`: the only two
  files owned by each hardware configuration.
- `hwconf/at32f435_437_conf.h`: project-wide AT32 module selection.
- `ChibiOS_3.0.5/ext/stdperiph_at32f435`: AT32 peripheral drivers.
- `ChibiOS_3.0.5/ext/usb_at32f435`: AT32 USB core and CDC middleware.
- `ChibiOS_3.0.5/os/ext/CMSIS/AT32/AT32F435_437`: CMSIS support,
  vendor startup/linker references and the debugger SVD.
- `documentation/vendor/at32f435_437`: V2.2.6 manuals and help files.

The root Makefile exposes `72_240DHP`, `GK72260` and
`hw_40_6`. Their outputs are kept in `build/<board>/<board>.elf`
(and matching `.bin`/`.hex` files). `fw` is only a
convenience alias for `72_240DHP`; it is not a chip-selection switch.
