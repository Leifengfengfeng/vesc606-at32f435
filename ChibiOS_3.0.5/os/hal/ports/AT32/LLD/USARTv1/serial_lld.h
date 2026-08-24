/* ChibiOS Serial low-level driver for the AT32F435/437 USART block. */

#ifndef _AT32_SERIAL_LLD_H_
#define _AT32_SERIAL_LLD_H_

#if HAL_USE_SERIAL || defined(__DOXYGEN__)

#if !defined(AT32_SERIAL_USE_USART1) || defined(__DOXYGEN__)
#define AT32_SERIAL_USE_USART1             FALSE
#endif

#if !defined(AT32_SERIAL_USART1_PRIORITY) || defined(__DOXYGEN__)
#define AT32_SERIAL_USART1_PRIORITY        7U
#endif

#if !defined(AT32_SERIAL_USE_USART2) || defined(__DOXYGEN__)
#define AT32_SERIAL_USE_USART2             FALSE
#endif

#if !defined(AT32_SERIAL_USART2_PRIORITY) || defined(__DOXYGEN__)
#define AT32_SERIAL_USART2_PRIORITY        7U
#endif

#if !defined(AT32_SERIAL_USE_USART3) || defined(__DOXYGEN__)
#define AT32_SERIAL_USE_USART3             FALSE
#endif

#if !defined(AT32_SERIAL_USART3_PRIORITY) || defined(__DOXYGEN__)
#define AT32_SERIAL_USART3_PRIORITY        7U
#endif

#if !defined(AT32_SERIAL_USE_UART4) || defined(__DOXYGEN__)
#define AT32_SERIAL_USE_UART4              FALSE
#endif

#if !defined(AT32_SERIAL_UART4_PRIORITY) || defined(__DOXYGEN__)
#define AT32_SERIAL_UART4_PRIORITY          7U
#endif

#if !defined(AT32_SERIAL_USE_UART5) || defined(__DOXYGEN__)
#define AT32_SERIAL_USE_UART5               FALSE
#endif

#if !defined(AT32_SERIAL_UART5_PRIORITY) || defined(__DOXYGEN__)
#define AT32_SERIAL_UART5_PRIORITY          7U
#endif

#if !defined(AT32_SERIAL_USE_USART6) || defined(__DOXYGEN__)
#define AT32_SERIAL_USE_USART6              FALSE
#endif

#if !defined(AT32_SERIAL_USART6_PRIORITY) || defined(__DOXYGEN__)
#define AT32_SERIAL_USART6_PRIORITY         7U
#endif

#if !defined(AT32_SERIAL_USE_UART7) || defined(__DOXYGEN__)
#define AT32_SERIAL_USE_UART7               FALSE
#endif

#if !defined(AT32_SERIAL_UART7_PRIORITY) || defined(__DOXYGEN__)
#define AT32_SERIAL_UART7_PRIORITY          7U
#endif

#if !defined(AT32_SERIAL_USE_UART8) || defined(__DOXYGEN__)
#define AT32_SERIAL_USE_UART8               FALSE
#endif

#if !defined(AT32_SERIAL_UART8_PRIORITY) || defined(__DOXYGEN__)
#define AT32_SERIAL_UART8_PRIORITY          7U
#endif

#if !AT32_SERIAL_USE_USART1 && !AT32_SERIAL_USE_USART2 && \
    !AT32_SERIAL_USE_USART3 && !AT32_SERIAL_USE_UART4 &&  \
    !AT32_SERIAL_USE_UART5 && !AT32_SERIAL_USE_USART6 &&  \
    !AT32_SERIAL_USE_UART7 && !AT32_SERIAL_USE_UART8
#error "SERIAL enabled but no reviewed AT32 USART is assigned"
#endif

#if AT32_SERIAL_USE_USART1 && \
    !OSAL_IRQ_IS_VALID_PRIORITY(AT32_SERIAL_USART1_PRIORITY)
#error "Invalid IRQ priority assigned to AT32 USART1"
#endif

#if AT32_SERIAL_USE_USART2 && \
    !OSAL_IRQ_IS_VALID_PRIORITY(AT32_SERIAL_USART2_PRIORITY)
#error "Invalid IRQ priority assigned to AT32 USART2"
#endif

#if AT32_SERIAL_USE_USART3 && \
    !OSAL_IRQ_IS_VALID_PRIORITY(AT32_SERIAL_USART3_PRIORITY)
#error "Invalid IRQ priority assigned to AT32 USART3"
#endif

#if AT32_SERIAL_USE_UART4 && \
    !OSAL_IRQ_IS_VALID_PRIORITY(AT32_SERIAL_UART4_PRIORITY)
#error "Invalid IRQ priority assigned to AT32 UART4"
#endif

#if AT32_SERIAL_USE_UART5 && \
    !OSAL_IRQ_IS_VALID_PRIORITY(AT32_SERIAL_UART5_PRIORITY)
#error "Invalid IRQ priority assigned to AT32 UART5"
#endif

#if AT32_SERIAL_USE_USART6 && \
    !OSAL_IRQ_IS_VALID_PRIORITY(AT32_SERIAL_USART6_PRIORITY)
#error "Invalid IRQ priority assigned to AT32 USART6"
#endif

#if AT32_SERIAL_USE_UART7 && \
    !OSAL_IRQ_IS_VALID_PRIORITY(AT32_SERIAL_UART7_PRIORITY)
#error "Invalid IRQ priority assigned to AT32 UART7"
#endif

#if AT32_SERIAL_USE_UART8 && \
    !OSAL_IRQ_IS_VALID_PRIORITY(AT32_SERIAL_UART8_PRIORITY)
#error "Invalid IRQ priority assigned to AT32 UART8"
#endif

typedef struct {
  uint32_t speed;
  uint32_t ctrl1;
  uint32_t ctrl2;
  uint32_t ctrl3;
} SerialConfig;

#define _serial_driver_data                                                 \
  _base_asynchronous_channel_data                                           \
  sdstate_t                 state;                                          \
  input_queue_t             iqueue;                                         \
  output_queue_t            oqueue;                                         \
  uint8_t                   ib[SERIAL_BUFFERS_SIZE];                        \
  uint8_t                   ob[SERIAL_BUFFERS_SIZE];                        \
  usart_type                *usart;

#define AT32_USART_CTRL1_REN             (1U << 2U)
#define AT32_USART_CTRL1_TEN             (1U << 3U)
#define AT32_USART_CTRL1_RDBFIEN         (1U << 5U)
#define AT32_USART_CTRL1_TDCIEN          (1U << 6U)
#define AT32_USART_CTRL1_TDBEIEN         (1U << 7U)
#define AT32_USART_CTRL1_PERRIEN         (1U << 8U)
#define AT32_USART_CTRL1_UEN             (1U << 13U)

#define AT32_USART_CTRL2_STOP1_BITS      (0U << 12U)
#define AT32_USART_CTRL2_STOP0P5_BITS    (1U << 12U)
#define AT32_USART_CTRL2_STOP2_BITS      (2U << 12U)
#define AT32_USART_CTRL2_STOP1P5_BITS    (3U << 12U)
#define AT32_USART_CTRL2_LINEN            (1U << 14U)

#define AT32_USART_CTRL3_ERRIEN          (1U << 0U)

#if AT32_SERIAL_USE_USART1 && !defined(__DOXYGEN__)
extern SerialDriver SD1;
#endif

#if AT32_SERIAL_USE_USART2 && !defined(__DOXYGEN__)
extern SerialDriver SD2;
#endif

#if AT32_SERIAL_USE_USART3 && !defined(__DOXYGEN__)
extern SerialDriver SD3;
extern volatile uint32_t at32_serial_usart3_irq_count;
extern volatile uint32_t at32_serial_usart3_rx_irq_count;
extern volatile uint32_t at32_serial_usart3_tx_irq_count;
extern volatile uint32_t at32_serial_usart3_error_count;
#endif


#if AT32_SERIAL_USE_UART4 && !defined(__DOXYGEN__)
extern SerialDriver SD4;
extern volatile uint32_t at32_serial_uart4_irq_count;
extern volatile uint32_t at32_serial_uart4_rx_irq_count;
extern volatile uint32_t at32_serial_uart4_tx_irq_count;
extern volatile uint32_t at32_serial_uart4_error_count;
#endif

#if AT32_SERIAL_USE_UART5 && !defined(__DOXYGEN__)
extern SerialDriver SD5;
#endif

#if AT32_SERIAL_USE_USART6 && !defined(__DOXYGEN__)
extern SerialDriver SD6;
#endif

#if AT32_SERIAL_USE_UART7 && !defined(__DOXYGEN__)
extern SerialDriver SD7;
#endif

#if AT32_SERIAL_USE_UART8 && !defined(__DOXYGEN__)
extern SerialDriver SD8;
#endif

#ifdef __cplusplus
extern "C" {
#endif
  void sd_lld_init(void);
  void sd_lld_start(SerialDriver *sdp, const SerialConfig *config);
  void sd_lld_stop(SerialDriver *sdp);
#ifdef __cplusplus
}
#endif

#endif /* HAL_USE_SERIAL */

#endif /* _AT32_SERIAL_LLD_H_ */
