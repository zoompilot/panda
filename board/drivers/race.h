#ifndef BOARD_DRIVERS_RACE_H
#define BOARD_DRIVERS_RACE_H

// Racing a stock sender for its next counter value (opendbc safety, RaceSlot). openpilot's
// approved frame for the slot is held here instead of being queued. delay_us after the sender's
// own frame the safety mode builds the frame to send from the two, while openpilot's is younger
// than max_age_us; the receiver takes it and drops the sender's next frame as a repeat. The sent
// frame comes back to openpilot as its TX echo. A mode without a slot changes nothing here.

#include "board/drivers/drivers.h"

static CANPacket_t race_op;
static uint32_t race_op_ts = 0U;
static bool race_op_held = false;

static bool race_matches(const RaceSlot *slot, const CANPacket_t *msg, uint8_t bus_number) {
  return (slot != NULL) && (msg->extended == 0U) && (msg->addr == slot->addr) && (bus_number == slot->bus);
}

// can_send: true when the frame was held for the slot, so it is not queued.
static bool race_hold(const RaceSlot *slot, const CANPacket_t *to_push, uint8_t bus_number) {
  bool held = race_matches(slot, to_push, bus_number);
  if (held) {
    ENTER_CRITICAL();
    race_op = *to_push;
    race_op_ts = microsecond_timer_get();
    race_op_held = true;
    EXIT_CRITICAL();
  }
  return held;
}

// can_rx, for every frame received on any bus: the sender's frame arms the slot, and the first
// frame received delay_us later fires it.
static void race_rx(const RaceSlot *slot, const CANPacket_t *rx, uint8_t bus_number) {
  if (slot != NULL) {
    static CANPacket_t race_stock;
    static uint32_t race_stock_ts = 0U;
    static bool race_armed = false;
    uint32_t now = microsecond_timer_get();
    if (race_matches(slot, rx, bus_number)) {
      race_stock = *rx;
      race_stock_ts = now;
      race_armed = true;
    } else if (race_armed && (get_ts_elapsed(now, race_stock_ts) >= slot->delay_us)) {
      race_armed = false;
      if (race_op_held && (get_ts_elapsed(now, race_op_ts) < slot->max_age_us)) {
        CANPacket_t out = race_stock;
        mpu_safety_open();
        bool built = safety_race_build(&race_stock, &race_op, &out);
        mpu_safety_close();
        if (built) {
          can_set_checksum(&out);
          can_send(&out, slot->bus, true);
        }
      }
    } else {
      // nothing armed, or not yet time
    }
  }
}

#endif  // BOARD_DRIVERS_RACE_H
