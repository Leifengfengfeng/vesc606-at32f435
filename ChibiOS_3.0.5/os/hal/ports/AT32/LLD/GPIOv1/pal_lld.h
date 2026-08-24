/* ChibiOS PAL low-level driver for the AT32F435/437 GPIO block. */

#ifndef _PAL_LLD_H_
#define _PAL_LLD_H_

#if HAL_USE_PAL || defined(__DOXYGEN__)

#undef PAL_MODE_RESET
#undef PAL_MODE_UNCONNECTED
#undef PAL_MODE_INPUT
#undef PAL_MODE_INPUT_PULLUP
#undef PAL_MODE_INPUT_PULLDOWN
#undef PAL_MODE_INPUT_ANALOG
#undef PAL_MODE_OUTPUT_PUSHPULL
#undef PAL_MODE_OUTPUT_OPENDRAIN

/* AT32 GPIO mode encoding. */
#define PAL_AT32_MODE_MASK                 (3U << 0U)
#define PAL_AT32_MODE_INPUT                (0U << 0U)
#define PAL_AT32_MODE_OUTPUT               (1U << 0U)
#define PAL_AT32_MODE_MUX                  (2U << 0U)
#define PAL_AT32_MODE_ANALOG               (3U << 0U)

#define PAL_AT32_OTYPE_MASK                (1U << 2U)
#define PAL_AT32_OTYPE_PUSHPULL            (0U << 2U)
#define PAL_AT32_OTYPE_OPENDRAIN           (1U << 2U)

/* Values 1 and 2 are the two documented AT32 drive-strength selections. */
#define PAL_AT32_DRIVE_MASK                (3U << 3U)
#define PAL_AT32_DRIVE_STRONGER            (1U << 3U)
#define PAL_AT32_DRIVE_MODERATE            (2U << 3U)

#define PAL_AT32_PULL_MASK                 (3U << 5U)
#define PAL_AT32_PULL_NONE                 (0U << 5U)
#define PAL_AT32_PULL_UP                   (1U << 5U)
#define PAL_AT32_PULL_DOWN                 (2U << 5U)

#define PAL_AT32_MUX_MASK                  (15U << 7U)
#define PAL_AT32_MUX(n)                    ((uint32_t)(n) << 7U)

#define PAL_MODE_ALTERNATE(n)              (PAL_AT32_MODE_MUX |             \
                                             PAL_AT32_DRIVE_STRONGER |       \
                                             PAL_AT32_MUX(n))

#define PAL_MODE_RESET                     PAL_AT32_MODE_INPUT
#define PAL_MODE_UNCONNECTED               PAL_AT32_MODE_INPUT
#define PAL_MODE_INPUT                     PAL_AT32_MODE_INPUT
#define PAL_MODE_INPUT_PULLUP              (PAL_AT32_MODE_INPUT |           \
                                             PAL_AT32_PULL_UP)
#define PAL_MODE_INPUT_PULLDOWN            (PAL_AT32_MODE_INPUT |           \
                                             PAL_AT32_PULL_DOWN)
#define PAL_MODE_INPUT_ANALOG              PAL_AT32_MODE_ANALOG
#define PAL_MODE_OUTPUT_PUSHPULL            (PAL_AT32_MODE_OUTPUT |          \
                                             PAL_AT32_OTYPE_PUSHPULL |       \
                                             PAL_AT32_DRIVE_STRONGER)
#define PAL_MODE_OUTPUT_OPENDRAIN           (PAL_AT32_MODE_OUTPUT |          \
                                             PAL_AT32_OTYPE_OPENDRAIN |      \
                                             PAL_AT32_DRIVE_STRONGER)

typedef struct {
  uint32_t cfgr;
  uint32_t omode;
  uint32_t odrvr;
  uint32_t pull;
  uint32_t odt;
  uint32_t muxl;
  uint32_t muxh;
} at32_gpio_setup_t;

/*
 * Bit n in configured_ports controls whether port A+n is overwritten during
 * palInit(). A zero mask preserves all reset/debug pin states.
 */
typedef struct {
  uint32_t configured_ports;
  at32_gpio_setup_t ports[8];
} PALConfig;

#define PAL_IOPORTS_WIDTH                   16U
#define PAL_WHOLE_PORT                      ((ioportmask_t)0xFFFFU)

typedef uint32_t ioportmask_t;
typedef uint32_t iomode_t;
typedef gpio_type *ioportid_t;

#define IOPORT1                             GPIOA
#define IOPORT2                             GPIOB
#define IOPORT3                             GPIOC
#define IOPORT4                             GPIOD
#define IOPORT5                             GPIOE
#define IOPORT6                             GPIOF
#define IOPORT7                             GPIOG
#define IOPORT8                             GPIOH

#define pal_lld_init(config)                _pal_lld_init(config)
#define pal_lld_readport(port)              ((port)->idt)
#define pal_lld_readlatch(port)             ((port)->odt)
#define pal_lld_writeport(port, bits)        ((port)->odt = (bits))
#define pal_lld_setport(port, bits)          ((port)->scr = (uint16_t)(bits))
#define pal_lld_clearport(port, bits)        ((port)->clr = (uint16_t)(bits))

#define pal_lld_writegroup(port, mask, offset, bits)                        \
  ((port)->scr = (((~(bits)) & (mask)) << (16U + (offset))) |               \
                 (((bits) & (mask)) << (offset)))

#define pal_lld_setgroupmode(port, mask, offset, mode)                      \
  _pal_lld_setgroupmode(port, (mask) << (offset), mode)

#define pal_lld_writepad(port, pad, bit)                                    \
  pal_lld_writegroup(port, 1U, pad, bit)

extern const PALConfig pal_default_config;

#ifdef __cplusplus
extern "C" {
#endif
  void _pal_lld_init(const PALConfig *config);
  void _pal_lld_setgroupmode(ioportid_t port,
                             ioportmask_t mask,
                             iomode_t mode);
#ifdef __cplusplus
}
#endif

#endif /* HAL_USE_PAL */

#endif /* _PAL_LLD_H_ */
