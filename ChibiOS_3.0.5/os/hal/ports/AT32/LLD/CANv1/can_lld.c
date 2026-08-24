/*
    ChibiOS - Copyright (C) 2006..2015 Giovanni Di Sirio

    Licensed under the Apache License, Version 2.0 (the "License");
    you may not use this file except in compliance with the License.
*/

/* Native AT32F435/437 CAN1 LLD for the ChibiOS 3 CAN API. */

#include "hal.h"

#if HAL_USE_CAN || defined(__DOXYGEN__)

#include <string.h>

CANDriver CAND1;

volatile uint32_t at32_can_lld_start_status;
volatile uint32_t at32_can_lld_tx_irq_count;
volatile uint32_t at32_can_lld_rx0_irq_count;
volatile uint32_t at32_can_lld_rx1_irq_count;
volatile uint32_t at32_can_lld_error_irq_count;

static uint32_t mailbox_empty_mask(canmbx_t mailbox) {
  switch (mailbox) {
  case 1U:
    return CAN1->tsts_bit.tm0ef;
  case 2U:
    return CAN1->tsts_bit.tm1ef;
  case 3U:
    return CAN1->tsts_bit.tm2ef;
  default:
    return CAN1->tsts_bit.tm0ef | CAN1->tsts_bit.tm1ef |
           CAN1->tsts_bit.tm2ef;
  }
}

static uint32_t select_mailbox(canmbx_t mailbox) {
  if (mailbox != CAN_ANY_MAILBOX) {
    return mailbox - 1U;
  }
  if (CAN1->tsts_bit.tm0ef != 0U) {
    return 0U;
  }
  if (CAN1->tsts_bit.tm1ef != 0U) {
    return 1U;
  }
  return 2U;
}

void can_lld_init(void) {
  canObjectInit(&CAND1);
  CAND1.can = CAN1;
}

void can_lld_start(CANDriver *canp) {
  can_base_type base;
  can_baudrate_type baud;
  can_filter_init_type filter;
  const CANConfig *config = canp->config;

  at32_can_lld_start_status = 0U;
  crm_periph_clock_enable(CRM_CAN1_PERIPH_CLOCK, TRUE);
  can_reset(CAN1);
  if (CRM->apb1en_bit.can1en != 0U) {
    at32_can_lld_start_status |= 1U << 0U;
  }

  can_default_para_init(&base);
  base.mode_selection = config->mode;
  base.aebo_enable = TRUE;
  base.aed_enable = TRUE;
  base.mmssr_selection = CAN_SENDING_BY_REQUEST;
  if (can_base_init(CAN1, &base) == SUCCESS) {
    at32_can_lld_start_status |= 1U << 1U;
  }

  can_baudrate_default_para_init(&baud);
  baud.baudrate_div = (uint16_t)((config->btr & 0xFFFU) + 1U);
  baud.bts1_size = (can_bts1_type)((config->btr >> 16U) & 0xFU);
  baud.bts2_size = (can_bts2_type)((config->btr >> 20U) & 0x7U);
  baud.rsaw_size = (can_rsaw_type)((config->btr >> 24U) & 0x3U);
  if (can_baudrate_set(CAN1, &baud) == SUCCESS) {
    at32_can_lld_start_status |= 1U << 2U;
  }

  can_filter_default_para_init(&filter);
  filter.filter_activate_enable = TRUE;
  filter.filter_mode = CAN_FILTER_MODE_ID_MASK;
  filter.filter_fifo = CAN_FILTER_FIFO0;
  filter.filter_number = 0U;
  filter.filter_bit = CAN_FILTER_32BIT;
  filter.filter_id_high = 0U;
  filter.filter_id_low = 0U;
  filter.filter_mask_high = 0U;
  filter.filter_mask_low = 0U;
  can_filter_init(CAN1, &filter);
  if ((CAN1->facfg & 1U) != 0U) {
    at32_can_lld_start_status |= 1U << 3U;
  }

  can_interrupt_enable(CAN1, CAN_TCIEN_INT | CAN_RF0MIEN_INT |
      CAN_RF0OIEN_INT | CAN_RF1MIEN_INT | CAN_RF1OIEN_INT |
      CAN_EAIEN_INT | CAN_EPIEN_INT | CAN_BOIEN_INT |
      CAN_ETRIEN_INT | CAN_EOIEN_INT, TRUE);
  nvicEnableVector((uint32_t)CAN1_TX_IRQn, AT32_CAN_CAN1_IRQ_PRIORITY);
  nvicEnableVector((uint32_t)CAN1_RX0_IRQn, AT32_CAN_CAN1_IRQ_PRIORITY);
  nvicEnableVector((uint32_t)CAN1_RX1_IRQn, AT32_CAN_CAN1_IRQ_PRIORITY);
  nvicEnableVector((uint32_t)CAN1_SE_IRQn, AT32_CAN_CAN1_IRQ_PRIORITY);
  if ((NVIC_GetEnableIRQ(CAN1_TX_IRQn) != 0U) &&
      (NVIC_GetEnableIRQ(CAN1_RX0_IRQn) != 0U) &&
      (NVIC_GetEnableIRQ(CAN1_RX1_IRQn) != 0U) &&
      (NVIC_GetEnableIRQ(CAN1_SE_IRQn) != 0U)) {
    at32_can_lld_start_status |= 1U << 4U;
  }
}

void can_lld_stop(CANDriver *canp) {
  (void)canp;
  can_interrupt_enable(CAN1, 0xFFFFFFFFU, FALSE);
  nvicDisableVector((uint32_t)CAN1_TX_IRQn);
  nvicDisableVector((uint32_t)CAN1_RX0_IRQn);
  nvicDisableVector((uint32_t)CAN1_RX1_IRQn);
  nvicDisableVector((uint32_t)CAN1_SE_IRQn);
  can_reset(CAN1);
  crm_periph_clock_enable(CRM_CAN1_PERIPH_CLOCK, FALSE);
}

bool can_lld_is_tx_empty(CANDriver *canp, canmbx_t mailbox) {
  (void)canp;
  return mailbox_empty_mask(mailbox) != 0U;
}

void can_lld_transmit(CANDriver *canp, canmbx_t mailbox,
                      const CANTxFrame *ctfp) {
  uint32_t index = select_mailbox(mailbox);
  can_tx_mailbox_type *mb = &canp->can->tx_mailbox[index];

  mb->tmi = 0U;
  if (ctfp->IDE == CAN_IDE_EXT) {
    mb->tmi = (ctfp->EID & 0x1FFFFFFFU) << 3U;
    mb->tmi_bit.tmidsel = CAN_ID_EXTENDED;
  } else {
    mb->tmi_bit.tmsid = ctfp->SID & 0x7FFU;
    mb->tmi_bit.tmidsel = CAN_ID_STANDARD;
  }
  mb->tmi_bit.tmfrsel = ctfp->RTR != 0U ? CAN_TFT_REMOTE : CAN_TFT_DATA;
  mb->tmc_bit.tmdtbl = ctfp->DLC & 0xFU;
  memcpy((void *)&mb->tmdtl, &ctfp->data8[0], 4U);
  memcpy((void *)&mb->tmdth, &ctfp->data8[4], 4U);
  mb->tmi_bit.tmsr = TRUE;
}

bool can_lld_is_rx_nonempty(CANDriver *canp, canmbx_t mailbox) {
  (void)canp;
  switch (mailbox) {
  case 1U:
    return CAN1->rf0_bit.rf0mn != 0U;
  case 2U:
    return CAN1->rf1_bit.rf1mn != 0U;
  default:
    return (CAN1->rf0_bit.rf0mn != 0U) ||
           (CAN1->rf1_bit.rf1mn != 0U);
  }
}

void can_lld_receive(CANDriver *canp, canmbx_t mailbox, CANRxFrame *crfp) {
  can_rx_message_type rx;
  can_rx_fifo_num_type fifo;
  (void)canp;

  if (mailbox == 2U) {
    fifo = CAN_RX_FIFO1;
  } else if (mailbox == 1U) {
    fifo = CAN_RX_FIFO0;
  } else {
    fifo = CAN1->rf0_bit.rf0mn != 0U ? CAN_RX_FIFO0 : CAN_RX_FIFO1;
  }

  crfp->TIME = (uint16_t)CAN1->fifo_mailbox[fifo].rfc_bit.rfts;
  can_message_receive(CAN1, fifo, &rx);
  crfp->FMI = rx.filter_index;
  crfp->DLC = rx.dlc;
  crfp->RTR = rx.frame_type == CAN_TFT_REMOTE ? CAN_RTR_REMOTE : CAN_RTR_DATA;
  crfp->IDE = rx.id_type == CAN_ID_EXTENDED ? CAN_IDE_EXT : CAN_IDE_STD;
  if (crfp->IDE == CAN_IDE_EXT) {
    crfp->EID = rx.extended_id;
  } else {
    crfp->SID = rx.standard_id;
  }
  memcpy(crfp->data8, rx.data, sizeof(crfp->data8));

  if (fifo == CAN_RX_FIFO0) {
    can_interrupt_enable(CAN1, CAN_RF0MIEN_INT, TRUE);
  } else {
    can_interrupt_enable(CAN1, CAN_RF1MIEN_INT, TRUE);
  }
}

OSAL_IRQ_HANDLER(Vector8C) {
  uint32_t tsts;
  eventflags_t flags = 0U;

  OSAL_IRQ_PROLOGUE();
  at32_can_lld_tx_irq_count++;
  tsts = CAN1->tsts;
  if ((tsts & CAN_TSTS_TM0TCF_VAL) != 0U) {
    flags |= CAN_MAILBOX_TO_MASK(1U);
    can_flag_clear(CAN1, CAN_TM0TCF_FLAG);
  }
  if ((tsts & CAN_TSTS_TM1TCF_VAL) != 0U) {
    flags |= CAN_MAILBOX_TO_MASK(2U);
    can_flag_clear(CAN1, CAN_TM1TCF_FLAG);
  }
  if ((tsts & CAN_TSTS_TM2TCF_VAL) != 0U) {
    flags |= CAN_MAILBOX_TO_MASK(3U);
    can_flag_clear(CAN1, CAN_TM2TCF_FLAG);
  }
  osalSysLockFromISR();
  osalThreadDequeueAllI(&CAND1.txqueue, MSG_OK);
  osalEventBroadcastFlagsI(&CAND1.txempty_event, flags);
  osalSysUnlockFromISR();
  OSAL_IRQ_EPILOGUE();
}

OSAL_IRQ_HANDLER(Vector90) {
  OSAL_IRQ_PROLOGUE();
  at32_can_lld_rx0_irq_count++;
  CAN1->inten_bit.rf0mien = FALSE;
  if (CAN1->rf0_bit.rf0of != 0U) {
    can_flag_clear(CAN1, CAN_RF0OF_FLAG);
  }
  osalSysLockFromISR();
  osalThreadDequeueAllI(&CAND1.rxqueue, MSG_OK);
  osalEventBroadcastFlagsI(&CAND1.rxfull_event,
                           CAN_MAILBOX_TO_MASK(1U));
  osalSysUnlockFromISR();
  OSAL_IRQ_EPILOGUE();
}

OSAL_IRQ_HANDLER(Vector94) {
  OSAL_IRQ_PROLOGUE();
  at32_can_lld_rx1_irq_count++;
  CAN1->inten_bit.rf1mien = FALSE;
  if (CAN1->rf1_bit.rf1of != 0U) {
    can_flag_clear(CAN1, CAN_RF1OF_FLAG);
  }
  osalSysLockFromISR();
  osalThreadDequeueAllI(&CAND1.rxqueue, MSG_OK);
  osalEventBroadcastFlagsI(&CAND1.rxfull_event,
                           CAN_MAILBOX_TO_MASK(2U));
  osalSysUnlockFromISR();
  OSAL_IRQ_EPILOGUE();
}

OSAL_IRQ_HANDLER(Vector98) {
  eventflags_t flags = CAN_FRAMING_ERROR;

  OSAL_IRQ_PROLOGUE();
  at32_can_lld_error_irq_count++;
  if (CAN1->ests_bit.eaf != 0U) {
    flags |= CAN_LIMIT_WARNING;
  }
  if (CAN1->ests_bit.epf != 0U) {
    flags |= CAN_LIMIT_ERROR;
  }
  if (CAN1->ests_bit.bof != 0U) {
    flags |= CAN_BUS_OFF_ERROR;
  }
  can_flag_clear(CAN1, CAN_ETR_FLAG);
  osalSysLockFromISR();
  osalEventBroadcastFlagsI(&CAND1.error_event, flags);
  osalSysUnlockFromISR();
  OSAL_IRQ_EPILOGUE();
}

#endif /* HAL_USE_CAN */
