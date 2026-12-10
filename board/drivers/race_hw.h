#ifndef BOARD_DRIVERS_RACE_HW_H
#define BOARD_DRIVERS_RACE_HW_H

// The hardware race.h uses, on the H7's FDCAN: dedicated transmit buffers, which go out ahead of
// the transmit FIFO by priority and report their completion, and two compare channels of the
// microsecond timer. Included by fdcan.h, which only calls in: race_rx for each received frame,
// race_tx_complete from the TX interrupts and race_hw_init from can_init. The buffers and their
// interrupt are set up in llcan_init.

#define RACE_TIMER_IRQ TIM2_IRQn  // MICROSECOND_TIMER's vector

// A classic CAN frame into dedicated buffer buf (the TX elements before the TX FIFO's). The TX
// section starts where llcan_init tells the core it does (TXBC.TBSA, in words).
static void race_write_tx_element(uint8_t can_number, uint32_t buf, const CANPacket_t *to_send) {
  uint32_t TxSA = FDCAN_START_ADDRESS + (can_number * FDCAN_OFFSET) + (FDCAN_TX_FIFO_OFFSET * 4UL);
  canfd_fifo *el = (canfd_fifo *)(TxSA + (buf * FDCAN_TX_FIFO_EL_SIZE));
  el->header[0] = (to_send->extended << 30) | ((to_send->extended != 0U) ? (to_send->addr) : (to_send->addr << 18));
  uint32_t brs_enabled_header = bus_config[can_number].brs_enabled ? (1UL << 20) : 0UL;
  el->header[1] = (to_send->data_len_code << 16) | brs_enabled_header;
  uint8_t data_len_w = (dlc_to_len[to_send->data_len_code] / 4U);
  data_len_w += ((dlc_to_len[to_send->data_len_code] % 4U) > 0U) ? 1U : 0U;
  for (unsigned int i = 0; i < data_len_w; i++) {
    BYTE_ARRAY_TO_WORD(el->data_word[i], &to_send->data[i*4U]);
  }
}

// Dedicated buffers whose completion race_tx_complete has passed on. TXBTO stays set until the
// buffer is requested again, so each request clears its bit here.
static uint32_t race_tx_reported[PANDA_CAN_CNT] = {0U, 0U, 0U};

static uint8_t race_can_number(uint8_t bus) {
  return (bus < PANDA_CAN_CNT) ? CAN_NUM_FROM_BUS_NUM(bus) : 0xFFU;
}

// A classic CAN frame into a free dedicated buffer; with echo it comes back to USB as its TX echo
// (our frame does, the hold frames do not).
bool race_hw_send(uint8_t bus, uint8_t buf, const CANPacket_t *pkt, bool echo) {
  bool sent = false;
  uint8_t can_number = race_can_number(bus);
  if ((can_number < PANDA_CAN_CNT) && (buf < FDCAN_TX_BUF_EL_CNT)) {
    ENTER_CRITICAL();
    FDCAN_GlobalTypeDef *FDCANx = CANIF_FROM_CAN_NUM(can_number);
    if (((FDCANx->TXBRP & (1UL << buf)) == 0U) && ((FDCANx->PSR & FDCAN_PSR_BO) == 0U)) {
      race_write_tx_element(can_number, buf, pkt);
      race_tx_reported[can_number] &= ~(1UL << buf);
      FDCANx->TXBAR = (1UL << buf);
      can_health[can_number].total_tx_cnt += 1U;
      sent = true;
      if (echo) {
        CANPacket_t to_push = *pkt;
        to_push.fd = 0U;
        to_push.returned = 1U;
        to_push.rejected = 0U;
        to_push.bus = bus;
        can_set_checksum(&to_push);
        rx_buffer_overflow += can_push(&can_rx_q, &to_push) ? 0U : 1U;
      }
    }
    EXIT_CRITICAL();
  }
  return sent;
}

// A dedicated buffer's frame again: the element stays in message RAM after it goes out.
bool race_hw_resend(uint8_t bus, uint8_t buf) {
  bool sent = false;
  uint8_t can_number = race_can_number(bus);
  if ((can_number < PANDA_CAN_CNT) && (buf < FDCAN_TX_BUF_EL_CNT)) {
    ENTER_CRITICAL();
    FDCAN_GlobalTypeDef *FDCANx = CANIF_FROM_CAN_NUM(can_number);
    if (((FDCANx->TXBRP & (1UL << buf)) == 0U) && ((FDCANx->PSR & FDCAN_PSR_BO) == 0U)) {
      race_tx_reported[can_number] &= ~(1UL << buf);
      FDCANx->TXBAR = (1UL << buf);
      can_health[can_number].total_tx_cnt += 1U;
      sent = true;
    }
    EXIT_CRITICAL();
  }
  return sent;
}

bool race_hw_pending(uint8_t bus, uint8_t buf) {
  bool pending = false;
  uint8_t can_number = race_can_number(bus);
  if ((can_number < PANDA_CAN_CNT) && (buf < FDCAN_TX_BUF_EL_CNT)) {
    pending = (CANIF_FROM_CAN_NUM(can_number)->TXBRP & (1UL << buf)) != 0U;
  }
  return pending;
}

void race_hw_cancel(uint8_t bus, uint8_t buf) {
  uint8_t can_number = race_can_number(bus);
  if ((can_number < PANDA_CAN_CNT) && (buf < FDCAN_TX_BUF_EL_CNT)) {
    CANIF_FROM_CAN_NUM(can_number)->TXBCR = (1UL << buf);
  }
}

uint32_t race_hw_errors(uint8_t bus) {
  uint8_t can_number = race_can_number(bus);
  return (can_number < PANDA_CAN_CNT) ? can_health[can_number].total_error_cnt : 0U;
}

// The microsecond timer's compare channels: CCR1 a delayed fire, CCR2 the start of a hold. Both
// interrupts stay enabled; the handler acts only on an armed channel, so the compare match each
// timer wrap (71 minutes) does nothing.
static volatile bool race_timer_armed[2] = {false, false};

void race_hw_timer_arm(uint8_t timer, uint32_t at_us) {
  if (timer < 2U) {
    ENTER_CRITICAL();
    if (timer == RACE_TIMER_FIRE) {
      MICROSECOND_TIMER->CCR1 = at_us;
      MICROSECOND_TIMER->SR = ~TIM_SR_CC1IF;
    } else {
      MICROSECOND_TIMER->CCR2 = at_us;
      MICROSECOND_TIMER->SR = ~TIM_SR_CC2IF;
    }
    race_timer_armed[timer] = true;
    EXIT_CRITICAL();
  }
}

static void race_timer_irq_handler(void) {
  uint32_t sr = MICROSECOND_TIMER->SR;
  MICROSECOND_TIMER->SR = ~(sr & (TIM_SR_CC1IF | TIM_SR_CC2IF));
  if (((sr & TIM_SR_CC2IF) != 0U) && race_timer_armed[RACE_TIMER_HOLD]) {
    race_timer_armed[RACE_TIMER_HOLD] = false;
    race_timer_hold();
  }
  if (((sr & TIM_SR_CC1IF) != 0U) && race_timer_armed[RACE_TIMER_FIRE]) {
    race_timer_armed[RACE_TIMER_FIRE] = false;
    race_timer_fire();
  }
}

// Transmission complete on the dedicated buffers: tell the race each one that left the bus.
static void race_tx_complete(uint8_t can_number) {
  FDCAN_GlobalTypeDef *FDCANx = CANIF_FROM_CAN_NUM(can_number);
  if ((FDCANx->IR & FDCAN_IR_TC) != 0U) {
    uint32_t now = microsecond_timer_get();
    FDCANx->IR = FDCAN_IR_TC;
    uint32_t done = FDCANx->TXBTO & ((1UL << FDCAN_TX_BUF_EL_CNT) - 1UL);
    for (uint8_t buf = 0U; buf < FDCAN_TX_BUF_EL_CNT; buf++) {
      uint32_t bit = 1UL << buf;
      if (((done & bit) != 0U) && ((race_tx_reported[can_number] & bit) == 0U)) {
        race_tx_reported[can_number] |= bit;
        race_tx_done(buf, now);
      }
    }
  }
}

// can_init, before llcan_init reads llcan_no_tx_pause: the bus a race slot holds sends its hold
// frames back to back. And the timer compares, the same for every bus.
static void race_hw_init(uint8_t can_number) {
  COMPILE_TIME_ASSERT(RACE_BUFS <= FDCAN_TX_BUF_EL_CNT);
  mpu_safety_open();
  const RaceSlot *race_slot = safety_race_slot();
  llcan_no_tx_pause[can_number] = (race_slot != NULL) && (race_slot->period_us != 0U) &&
                                  (race_can_number(race_slot->bus) == can_number);
  mpu_safety_close();

  REGISTER_INTERRUPT(RACE_TIMER_IRQ, race_timer_irq_handler, 2000U, FAULT_INTERRUPT_RATE_CAN_1)
  register_set(&(MICROSECOND_TIMER->DIER), TIM_DIER_CC1IE | TIM_DIER_CC2IE, 0x5F5FU);
  timer_irq_enable(MICROSECOND_TIMER, RACE_TIMER_IRQ);
}

#endif  // BOARD_DRIVERS_RACE_HW_H
