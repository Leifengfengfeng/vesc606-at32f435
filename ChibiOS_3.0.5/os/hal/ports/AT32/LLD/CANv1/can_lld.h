/*
    ChibiOS - Copyright (C) 2006..2015 Giovanni Di Sirio

    Licensed under the Apache License, Version 2.0 (the "License");
    you may not use this file except in compliance with the License.
*/

/*
 * Native AT32F435/437 CAN low level driver interface.
 *
 * The frame layout and BTR helper macros intentionally match the ChibiOS 3
 * bxCAN API used by VESC. Register access in can_lld.c is AT32-native.
 */

#ifndef _CAN_LLD_H_
#define _CAN_LLD_H_

#if HAL_USE_CAN || defined(__DOXYGEN__)

#define CAN_SUPPORTS_SLEEP          FALSE
#define CAN_TX_MAILBOXES            3
#define CAN_RX_MAILBOXES            2

#define CAN_BTR_BRP(n)              ((uint32_t)(n))
#define CAN_BTR_TS1(n)              ((uint32_t)(n) << 16U)
#define CAN_BTR_TS2(n)              ((uint32_t)(n) << 20U)
#define CAN_BTR_SJW(n)              ((uint32_t)(n) << 24U)

#define CAN_IDE_STD                 0U
#define CAN_IDE_EXT                 1U
#define CAN_RTR_DATA                0U
#define CAN_RTR_REMOTE              1U

#if !defined(AT32_CAN_USE_CAN1)
#define AT32_CAN_USE_CAN1           FALSE
#endif

#if !defined(AT32_CAN_CAN1_IRQ_PRIORITY)
#define AT32_CAN_CAN1_IRQ_PRIORITY  9U
#endif

#if !AT32_CAN_USE_CAN1
#error "CAN driver enabled but AT32 CAN1 is not assigned"
#endif

#if CAN_USE_SLEEP_MODE
#error "AT32 CAN sleep mode is not implemented in this port"
#endif

typedef uint32_t canmbx_t;

typedef struct {
  struct {
    uint8_t DLC:4;
    uint8_t RTR:1;
    uint8_t IDE:1;
  };
  union {
    struct { uint32_t SID:11; };
    struct { uint32_t EID:29; };
  };
  union {
    uint8_t data8[8];
    uint16_t data16[4];
    uint32_t data32[2];
  };
} CANTxFrame;

typedef struct {
  struct {
    uint8_t FMI;
    uint16_t TIME;
  };
  struct {
    uint8_t DLC:4;
    uint8_t RTR:1;
    uint8_t IDE:1;
  };
  union {
    struct { uint32_t SID:11; };
    struct { uint32_t EID:29; };
  };
  union {
    uint8_t data8[8];
    uint16_t data16[4];
    uint32_t data32[2];
  };
} CANRxFrame;

typedef struct {
  uint32_t mcr;
  uint32_t btr;
  can_mode_type mode;
} CANConfig;

typedef struct {
  canstate_t state;
  const CANConfig *config;
  threads_queue_t txqueue;
  threads_queue_t rxqueue;
  event_source_t rxfull_event;
  event_source_t txempty_event;
  event_source_t error_event;
  can_type *can;
} CANDriver;

extern CANDriver CAND1;
extern volatile uint32_t at32_can_lld_start_status;
extern volatile uint32_t at32_can_lld_tx_irq_count;
extern volatile uint32_t at32_can_lld_rx0_irq_count;
extern volatile uint32_t at32_can_lld_rx1_irq_count;
extern volatile uint32_t at32_can_lld_error_irq_count;

#ifdef __cplusplus
extern "C" {
#endif
  void can_lld_init(void);
  void can_lld_start(CANDriver *canp);
  void can_lld_stop(CANDriver *canp);
  bool can_lld_is_tx_empty(CANDriver *canp, canmbx_t mailbox);
  void can_lld_transmit(CANDriver *canp, canmbx_t mailbox,
                        const CANTxFrame *ctfp);
  bool can_lld_is_rx_nonempty(CANDriver *canp, canmbx_t mailbox);
  void can_lld_receive(CANDriver *canp, canmbx_t mailbox,
                       CANRxFrame *crfp);
#ifdef __cplusplus
}
#endif

#endif /* HAL_USE_CAN */

#endif /* _CAN_LLD_H_ */
