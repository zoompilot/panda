#include "config.h"
#include "can.h"

bool can_init(uint8_t can_number) { return true; }
void process_can(uint8_t can_number) { }

// race.h hardware, recorded for the host tests: the test plays the bus and the timer.
#include <stdint.h>
#include <stdbool.h>
#define RACE_HW_LOG 64
typedef struct { uint8_t bus; uint8_t buf; uint8_t pad[2]; uint32_t addr; uint8_t extended; uint8_t len; uint8_t data[8]; } race_hw_frame_t;
race_hw_frame_t race_hw_log[RACE_HW_LOG];
uint32_t race_hw_log_n = 0;
uint32_t race_hw_pending_mask = 0;
uint32_t race_hw_timer_at[2] = {0, 0};
uint32_t race_hw_timer_armed[2] = {0, 0};
uint32_t race_hw_error_cnt = 0;
//int safety_tx_hook(CANPacket_t *to_send) { return 1; }

typedef struct harness_configuration harness_configuration;
void can_tx_comms_resume_usb(void) { };
void can_tx_comms_resume_spi(void) { };
void fault_safe_state(void) { }
void mpu_safety_open(void) { }
void mpu_safety_close(void) { }

#include "health.h"
#include "sys/faults.h"
#include "libc.h"
#include "boards/board_declarations.h"
#include "opendbc/safety/safety.h"
#include "main_definitions.h"
#include "drivers/can_common.h"

can_ring *rx_q = &can_rx_q;
can_ring *tx1_q = &can_tx1_q;
can_ring *tx2_q = &can_tx2_q;
can_ring *tx3_q = &can_tx3_q;

#include "comms_definitions.h"
#include "can_comms.h"

static race_hw_frame_t race_hw_bufs[8];  // each buffer's element, as message RAM keeps it
bool race_hw_send(uint8_t bus, uint8_t buf, const CANPacket_t *pkt, bool echo) {
  (void)echo;
  bool sent = (race_hw_pending_mask & (1U << buf)) == 0U;
  if (sent) {
    race_hw_pending_mask |= (1U << buf);
    race_hw_frame_t *f = &race_hw_bufs[buf];
    f->bus = bus; f->buf = buf; f->addr = pkt->addr; f->extended = pkt->extended; f->len = GET_LEN(pkt);
    for (int i = 0; i < 8; i++) f->data[i] = pkt->data[i];
    race_hw_log[race_hw_log_n % RACE_HW_LOG] = *f;
    race_hw_log_n++;
  }
  return sent;
}
bool race_hw_resend(uint8_t bus, uint8_t buf) {
  (void)bus;
  bool sent = (race_hw_pending_mask & (1U << buf)) == 0U;
  if (sent) {
    race_hw_pending_mask |= (1U << buf);
    race_hw_log[race_hw_log_n % RACE_HW_LOG] = race_hw_bufs[buf];
    race_hw_log_n++;
  }
  return sent;
}
bool race_hw_pending(uint8_t bus, uint8_t buf) { (void)bus; return (race_hw_pending_mask & (1U << buf)) != 0U; }
void race_hw_cancel(uint8_t bus, uint8_t buf) { (void)bus; race_hw_pending_mask &= ~(1U << buf); }
uint32_t race_hw_errors(uint8_t bus) { (void)bus; return race_hw_error_cnt; }
void race_hw_timer_arm(uint8_t timer, uint32_t at_us) { race_hw_timer_at[timer] = at_us; race_hw_timer_armed[timer] = 1; }

// the test's bus: a race buffer's frame left the bus at now
void race_test_tx_done(uint8_t buf, uint32_t now) {
  race_hw_pending_mask &= ~(1U << buf);
  race_tx_done(buf, now);
}
// a frame was received on the bus at now (timer set by the caller)
void race_test_rx(const CANPacket_t *pkt, uint8_t bus) {
  const RaceSlot *slot = safety_race_slot();
  race_rx(slot, pkt, bus);
}
// the same for the shadow slot: true with the copy the panda would queue
bool shadow_test_rx(const CANPacket_t *pkt, uint8_t bus, CANPacket_t *out) {
  const ShadowSlot *slot = safety_shadow_slot();
  return shadow_rx(slot, pkt, bus, out);
}
// the safety state the race reads (no rx hooks run in these tests)
void race_test_set_state(bool allowed, bool moving) {
  safety.controls_allowed = allowed;
  safety.vehicle_moving = moving;
}

// back to power-up: no schedules tracked, nothing held or pending
void race_test_reset(void) {
  race_reset();
  race_hw_log_n = 0U;
  race_hw_error_cnt = 0U;
  race_hw_pending_mask = 0U;
  race_hw_timer_armed[0] = 0U;
  race_hw_timer_armed[1] = 0U;
}
