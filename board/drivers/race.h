#ifndef BOARD_DRIVERS_RACE_H
#define BOARD_DRIVERS_RACE_H

// Racing a stock sender for its next counter value (opendbc safety, RaceSlot). openpilot's
// approved frame for the slot is held here instead of being queued. delay_us after the sender's
// own frame the safety mode builds the frame to send from the two; the receiver takes it and drops
// the sender's next frame as a repeat. openpilot's frame starts a race only while younger than
// max_age_us. An older one is offered to the mode (with its age) only while the race is unbroken,
// so the mode can hand back gently instead of letting the sender's own command jump in; once a
// cycle builds nothing, only a fresh frame races again. The sent frame comes back to openpilot as
// its TX echo. A mode without a slot changes nothing here.
//
// Arbitration hold (slot period_us != 0). A receiver that does not check each frame as it arrives
// but reads the newest one on its own schedule (the Mitsubishi Mazda PCM: once per 20 ms) can read
// after the sender's frame and before ours. It then sees the sender's frame, a repeat, and keeps
// its last value for that read; the two clocks drift, so the read sits there for seconds. That
// receiver's read falls inside a burst of its own frames, which its periodic frame (the beacon)
// starts and which beats the sender's frame onto the bus. So a sender frame due after the beacon
// is kept past the read by the burst alone. Only one that would get in just ahead of the beacon,
// with the burst then between it and ours, needs help: the panda tracks both schedules and holds
// the bus from just before that sender frame until the beacon is seen, with a hold frame always
// pending whose extended ID wins arbitration against the sender, loses to every frame that would
// beat the sender anyway, and that no receiver accepts. The receiver then reads our previous
// frame, and the sender's frame and ours follow the burst.

#include "board/drivers/drivers.h"

// Hardware the race uses (fdcan.h on the panda, stubbed by the host tests): dedicated transmit
// buffers that go out ahead of the transmit FIFO by priority, and microsecond timer compares.
#define RACE_BUF_FRAME 0U   // our frame for the slot
#define RACE_BUF_HOLD 1U    // first of RACE_HOLD_FRAMES hold frames
#define RACE_HOLD_FRAMES 2U
#define RACE_BUFS (RACE_BUF_HOLD + RACE_HOLD_FRAMES)
#define RACE_TIMER_FIRE 0U  // a delayed fire
#define RACE_TIMER_HOLD 1U  // the start of a hold
bool race_hw_send(uint8_t bus, uint8_t buf, const CANPacket_t *pkt, bool echo);
bool race_hw_resend(uint8_t bus, uint8_t buf);
bool race_hw_pending(uint8_t bus, uint8_t buf);
void race_hw_cancel(uint8_t bus, uint8_t buf);
void race_hw_timer_arm(uint8_t timer, uint32_t at_us);
uint32_t race_hw_errors(uint8_t bus);  // bus errors counted so far

// Called by the hardware side and the USB requests.
void race_timer_fire(void);
void race_timer_hold(void);
void race_tx_done(uint8_t buf, uint32_t now);
void race_probe_set(uint32_t delay_us, uint8_t hold_mode);
void race_probe_skip(uint32_t fires);
void race_reset(void);

// What the race is doing, for the race telemetry request (0xa9) and the calibration tool.
typedef struct __attribute__((packed)) {
  uint32_t seq;            // sender frames seen
  uint32_t fires;          // frames built for the slot
  uint32_t holds;          // holds started
  uint32_t hold_hits;      // holds that kept the sender's frame off the bus until the beacon
  uint32_t hold_misses;    // holds the sender's frame beat
  uint32_t sender_start;   // last sender frame: start on the bus (us, panda clock)
  uint32_t sender_end;     // and end
  uint32_t ours_end;       // our last frame's end on the bus
  uint32_t beacon_start;   // last beacon frame start
  uint32_t sender_next;    // earliest predicted start of the sender's next frame
  uint32_t beacon_next;    // predicted start of the next beacon frame
  uint32_t sender_per_q8;  // learned sender period, 1/256 us
  uint32_t beacon_per_q8;
  uint32_t gap_us;         // end of the sender's frame to the end of ours, last cycle
  uint32_t hold_frames;    // hold frames queued
  uint32_t hold_done;      // hold frames that left the bus
  uint32_t bus_errors;     // bus errors seen while a slot was live
  uint32_t hold_t0;        // the last hold: when its timer ran,
  uint32_t hold_last;      // and when its last frame left the bus
  uint8_t hold_due;        // the next sender frame gets a hold
  uint8_t probe;           // calibration overrides active
  uint8_t hold_paused;     // holds are off after a bus error
  uint8_t pad;
} race_telemetry_t;
extern race_telemetry_t race_telemetry;
race_telemetry_t race_telemetry;

// Calibration overrides (0xaa/0xab/0xac), honoured only while the mode's slot allows them (probe).
typedef struct {
  bool active;
  uint32_t delay_us;   // fire this long after the sender's frame ends
  uint8_t hold_mode;   // 0: as the slot says, 1: never
  uint32_t skip;       // build nothing for this many sender frames (a missed race frame)
} race_probe_t;
static race_probe_t race_probe = {.active = false, .delay_us = 0U, .hold_mode = 0U, .skip = 0U};

static CANPacket_t race_op;
static uint32_t race_op_ts = 0U;
static bool race_op_held = false;
// openpilot's held frame has been seen past max_age_us: its age never reads young again, even
// once the microsecond timer wraps
static bool race_op_stale = false;

static const RaceSlot *race_cur_slot = NULL;  // the slot of the last frame seen, for the timers

// openpilot's last frame for the shadow slot (shadowing, below)
static CANPacket_t shadow_op;
static uint32_t shadow_op_ts = 0U;
static bool shadow_op_held = false;

static CANPacket_t race_fire_stock;           // the sender's frame a delayed fire builds from
static bool race_fire_pending = false;
static bool race_live = false;                // the last fire built a frame

// ---- exact frame length on the bus

typedef struct {
  uint16_t crc;
  uint8_t run_bit;
  uint8_t run_len;
  uint32_t bits;
} RaceBits;

static void race_bit(RaceBits *b, uint32_t bit, bool crc) {
  if (crc) {
    uint32_t next = ((((uint32_t)b->crc) >> 14U) & 1U) ^ bit;
    b->crc = (uint16_t)((((uint32_t)b->crc) << 1U) & 0x7FFFU);
    if (next != 0U) {
      b->crc ^= 0x4599U;
    }
  }
  b->bits += 1U;
  if (bit == (uint32_t)b->run_bit) {
    b->run_len += 1U;
  } else {
    b->run_bit = (uint8_t)bit;
    b->run_len = 1U;
  }
  if (b->run_len == 5U) {  // a stuff bit of the opposite level starts the next run
    b->bits += 1U;
    b->run_bit = (uint8_t)(bit ^ 1U);
    b->run_len = 1U;
  }
}

static void race_bits(RaceBits *b, uint32_t value, uint32_t count, bool crc) {
  for (uint32_t i = count; i > 0U; i--) {
    race_bit(b, (value >> (i - 1U)) & 1U, crc);
  }
}

// Classic CAN data frame length in bits, stuff bits included, SOF to the end of EOF.
static uint32_t race_frame_bits(const CANPacket_t *p) {
  RaceBits b = {.crc = 0U, .run_bit = 2U, .run_len = 0U, .bits = 0U};
  uint32_t len = GET_LEN(p);
  race_bit(&b, 0U, true);  // SOF
  if (p->extended != 0U) {
    race_bits(&b, (p->addr >> 18U) & 0x7FFU, 11U, true);
    race_bits(&b, 3U, 2U, true);  // SRR, IDE
    race_bits(&b, p->addr & 0x3FFFFU, 18U, true);
    race_bits(&b, 0U, 3U, true);  // RTR, r1, r0
  } else {
    race_bits(&b, p->addr & 0x7FFU, 11U, true);
    race_bits(&b, 0U, 3U, true);  // RTR, IDE, r0
  }
  race_bits(&b, p->data_len_code, 4U, true);
  for (uint32_t i = 0U; i < len; i++) {
    race_bits(&b, p->data[i], 8U, true);
  }
  race_bits(&b, b.crc, 15U, false);
  return b.bits + 10U;  // CRC delimiter, ACK slot and delimiter, EOF
}

static uint32_t race_frame_us(const CANPacket_t *p, uint8_t bus) {
  uint32_t speed = bus_config[bus].can_speed;  // kbps * 10
  uint32_t bit_ns = (speed > 0U) ? (10000000U / speed) : 2000U;
  return ((race_frame_bits(p) * bit_ns) + 999U) / 1000U;
}

// signed difference of two microsecond timestamps (a - b)
static int32_t race_diff(uint32_t a, uint32_t b) {
  uint32_t d = a - b;
  int32_t r;
  if (d >= 0x80000000U) {
    uint32_t m = 0xFFFFFFFFU - d;
    r = -(int32_t)m - 1;
  } else {
    r = (int32_t)d;
  }
  return r;
}

// ---- schedule tracking

// One periodic sender's next start, from its recent frames' starts on the bus. A frame only ever
// starts late (its sender's task, then a busy bus), so the prediction is the earliest of the last
// RACE_TRACK_N starts carried forward by the period. The window is short, so a frame that sits on
// the sender's release for many cycles (two clocks drifting slowly past each other) sets the
// prediction while it lasts: the sender then gets the bus when that frame ends. The period starts
// at the nominal one and is learned from the prediction's own drift over RACE_PER_SPAN frames;
// carried a few periods, its error costs well under a microsecond.
#define RACE_TRACK_N 16U
#define RACE_TRACK_LOCKED 32U
#define RACE_PER_SPAN 1024U       // frames between period measurements at first
#define RACE_PER_SPAN_LONG 4096U  // and once it is learned, so a held-back end skews it less
#define RACE_PER_PPM_MAX 1000U  // a learned period this far off the nominal one is not taken
typedef struct {
  uint32_t start[RACE_TRACK_N];
  uint32_t index[RACE_TRACK_N];  // each start's frame number
  uint32_t n;       // the last frame's number
  uint32_t last;    // and its start
  uint32_t head;
  uint32_t count;   // starts stored
  uint32_t seen;    // frames since the last resync
  uint32_t per_q8;  // the period, 1/256 us
  uint32_t snap_n;  // the prediction at frame snap_n was snap_at, for learning the period
  uint32_t snap_at;
  bool snap;
  uint32_t learned;  // periods taken
  uint32_t rejects;  // spans in a row that disagreed, all in one direction
  bool reject_up;
} RaceTrack;

static uint32_t race_track_ahead(const RaceTrack *t, uint32_t frames) {
  return (uint32_t)((((uint64_t)frames * t->per_q8) + 128U) >> 8U);
}

// the predicted start of frame number m (m > n)
static uint32_t race_track_at(const RaceTrack *t, uint32_t m) {
  uint32_t best = t->last + race_track_ahead(t, m - t->n);
  int32_t best_off = 0x7FFFFFFF;
  for (uint32_t i = 0U; i < t->count; i++) {
    uint32_t p = t->start[i] + race_track_ahead(t, m - t->index[i]);
    int32_t off = race_diff(p, t->last);
    if (off < best_off) {
      best_off = off;
      best = p;
    }
  }
  return best;
}

// How far the prediction may be late because the period is not exact: the starts it rests on are
// old when the hold has kept the sender back for many frames in a row (its held frames say nothing
// about its schedule). Until the period is learned it may be as far off as two crystals allow.
#define RACE_EXTRAP_RAW_Q8 512U   // 2 us a frame, 100 ppm of 20 ms: nominal period
#define RACE_EXTRAP_Q8 64U        // 1/4 us, 12 ppm: after the first short spans
#define RACE_EXTRAP_FINE_Q8 16U   // 1/16 us, 3 ppm: after long spans (learned within ~2.5 ppm)
#define RACE_SLACK_MAX_US 1500U   // past this the schedule is lost
static uint32_t race_track_slack(const RaceTrack *t) {
  uint32_t newest = RACE_TRACK_N;
  if (t->count > 0U) {
    newest = t->n + 1U - t->index[(t->head + RACE_TRACK_N - 1U) % RACE_TRACK_N];
  }
  uint32_t frames = (newest > RACE_TRACK_N) ? (newest - RACE_TRACK_N) : 0U;
  uint32_t per_frame = RACE_EXTRAP_FINE_Q8;
  if (t->learned < 2U) {
    per_frame = RACE_EXTRAP_RAW_Q8;
  } else if (t->learned < 4U) {
    per_frame = RACE_EXTRAP_Q8;
  } else {
    // learned over long spans
  }
  return (MIN(frames, 0xFFFFU) * per_frame) >> 8U;
}

static uint32_t race_track_next(const RaceTrack *t) {
  return race_track_at(t, t->n + 1U);
}

static bool race_track_locked(const RaceTrack *t) {
  return (t->seen >= RACE_TRACK_LOCKED) && (t->count >= 4U) && (race_track_slack(t) < RACE_SLACK_MAX_US);
}

// The period is learned from where the prediction lands RACE_PER_SPAN frames apart, each end
// resting on a frame that was not held back (a span the hold kept the sender back throughout only
// measures the period it was carried by). A span the sender spent held back by a slowly drifting
// frame measures that frame's clock instead, so a period more than RACE_PER_CLOSE_PPM off the learned
// one is taken only once RACE_PER_REJECTS spans in a row agree it moved the same way.
#define RACE_PER_REJECTS 3U
#define RACE_PER_CLOSE_PPM 20U
static void race_track_learn(RaceTrack *t, uint32_t period_us) {
  uint32_t newest = t->n - t->index[(t->head + RACE_TRACK_N - 1U) % RACE_TRACK_N];
  if ((t->count == RACE_TRACK_N) && (newest == 0U)) {
    uint32_t span_frames = (t->learned < 2U) ? RACE_PER_SPAN : RACE_PER_SPAN_LONG;
    if (!t->snap || ((t->n - t->snap_n) > (2U * span_frames))) {
      t->snap = true;
      t->snap_n = t->n;
      t->snap_at = race_track_at(t, t->n);
    } else if ((t->n - t->snap_n) >= span_frames) {
      uint32_t at = race_track_at(t, t->n);
      uint32_t frames = t->n - t->snap_n;
      uint32_t span = at - t->snap_at;
      uint32_t meas = ((span / frames) << 8U) + (((span % frames) << 8U) / frames);
      uint32_t ppm_q8 = (period_us << 8U) / 1000000U;  // about 1 ppm, 1/256 us
      uint32_t nominal = period_us << 8U;
      if ((meas > (nominal - (RACE_PER_PPM_MAX * ppm_q8))) && (meas < (nominal + (RACE_PER_PPM_MAX * ppm_q8)))) {
        bool up = meas > t->per_q8;
        uint32_t diff = up ? (meas - t->per_q8) : (t->per_q8 - meas);
        bool first = t->learned < 2U;
        if (first || (diff <= (RACE_PER_CLOSE_PPM * ppm_q8)) || ((t->rejects + 1U) >= RACE_PER_REJECTS)) {
          uint32_t step = first ? diff : (diff / 4U);
          if ((t->rejects + 1U) >= RACE_PER_REJECTS) {
            step = diff / 2U;
          }
          t->per_q8 = up ? (t->per_q8 + step) : (t->per_q8 - step);
          t->learned = MIN(t->learned + 1U, 0xFFU);
          t->rejects = 0U;
        } else if ((t->rejects == 0U) || (up == t->reject_up)) {
          t->rejects += 1U;
          t->reject_up = up;
        } else {
          t->rejects = 1U;
          t->reject_up = up;
        }
      }
      t->snap_n = t->n;
      t->snap_at = at;
    } else {
      // keep counting
    }
  }
}

// start: the frame's start on the bus; ok: it was not held back by our own hold
static void race_track_update(RaceTrack *t, uint32_t start, bool ok, uint32_t period_us) {
  uint32_t k = 0U;
  if (t->seen > 0U) {
    k = ((start - t->last) + (period_us / 2U)) / period_us;
  }
  if ((t->seen == 0U) || (k == 0U) || (k > 4U)) {
    t->n = 0U;
    t->head = 0U;
    t->count = 0U;
    t->seen = 0U;
    t->snap = false;
    if (t->per_q8 == 0U) {
      t->per_q8 = period_us << 8U;
    }
  } else {
    t->n += k;
  }
  t->last = start;
  if (ok) {
    t->start[t->head] = start;
    t->index[t->head] = t->n;
    t->head = (t->head + 1U) % RACE_TRACK_N;
    t->count = MIN(t->count + 1U, RACE_TRACK_N);
  }
  if (t->seen < 0xFFFFU) {
    t->seen += 1U;
  }
  race_track_learn(t, period_us);
}

static RaceTrack race_sender;
static RaceTrack race_beacon;

// ---- the hold

static bool race_hold_armed = false;    // a hold is set up for the sender's next frame
static bool race_hold_sent = false;     // it ran: a hold frame stays pending until the beacon's frame
static uint32_t race_hold_until = 0U;   // or until then
static uint32_t race_hold_beacon = 0U;  // the beacon start it waits for
static uint32_t race_hold_t0 = 0U;      // when its first frame was queued
static uint32_t race_sender_dur = 0U;   // the sender's last frame, us on the bus

#define RACE_HOLD_MAX_US 4000  // the longest the bus is held
// Hold frames stop being queued this long after the beacon's earliest start, seen or not: it starts
// late by its sender's interrupt latency and by a hold frame already on the bus.
#define RACE_HOLD_OVER_US 700U
// A sender frame that starts within this of a hold's start was kept back by it and by the burst:
// it says nothing about the sender's schedule.
#define RACE_HELD_US 5000
// A hold never queues more frames than fit in RACE_HOLD_MAX_US (the shortest hold frame is over
// 200 us), whatever the timer says.
#define RACE_HOLD_QUEUE_MAX 24U
static uint32_t race_hold_queued = 0U;
// A bus error switches the holds off for this many sender frames (5 s at 50 Hz): the race goes on
// without them, and a bus in trouble is not loaded further.
#define RACE_ERROR_PAUSE 250U
static bool race_errors_known = false;
static uint32_t race_hold_pause = 0U;

static void race_hold_errors(const RaceSlot *slot) {
  static uint32_t race_errors_seen = 0U;
  uint32_t errors = race_hw_errors(slot->bus);
  if (race_errors_known && (errors != race_errors_seen)) {
    race_telemetry.bus_errors += errors - race_errors_seen;
    race_hold_pause = RACE_ERROR_PAUSE;
  } else if (race_hold_pause > 0U) {
    race_hold_pause -= 1U;
  } else {
    // no error, no pause
  }
  race_errors_seen = errors;
  race_errors_known = true;
  race_telemetry.hold_paused = (race_hold_pause > 0U) ? 1U : 0U;
}

// The time of a periodic event at t, nearest ref.
static uint32_t race_nearest(const RaceSlot *slot, uint32_t t, uint32_t ref) {
  int32_t x = race_diff(t, ref);
  int32_t per = (int32_t)slot->period_us;
  while (x > (per / 2)) {
    x -= per;
  }
  while (x <= -(per / 2)) {
    x += per;
  }
  return ref + (uint32_t)x;
}

static void race_hold_frame(const RaceSlot *slot, CANPacket_t *h) {
  (void)memset(h, 0, sizeof(CANPacket_t));
  h->extended = 1U;
  h->addr = slot->hold_addr;
  h->bus = slot->bus;
  h->data_len_code = 8U;  // eight zero bytes: the longest frame stuffing allows
  can_set_checksum(h);
}

// Decides, at the sender's frame, whether its next frame needs a hold, and arms it. It does when
// its frame and ours would not both be done before the beacon starts (hold_gap_us after its
// frame), and still when it is due up to hold_after_us past the beacon's earliest start, since the
// beacon may start that late. The hold runs from its earliest start minus the lead.
static void race_hold_plan(const RaceSlot *slot, uint32_t now) {
  bool due = false;
  uint32_t slack = race_track_slack(&race_sender);
  uint32_t next = race_track_next(&race_sender) - slack;  // the earliest it can be
  uint32_t start = next - slot->hold_lead_us;
  uint32_t beacon = 0U;
  race_hold_armed = false;
  race_hold_errors(slot);
  if (race_track_locked(&race_sender) && race_track_locked(&race_beacon)) {
    beacon = race_nearest(slot, race_track_next(&race_beacon), next);
    int32_t x = race_diff(beacon, next);  // the beacon's start after the sender's earliest start
    int32_t before = (int32_t)race_sender_dur + (int32_t)slot->hold_gap_us + (int32_t)slack;
    due = (x > -(int32_t)slot->hold_after_us) && (x <= before) &&
          (race_diff(beacon + RACE_HOLD_OVER_US, start) <= RACE_HOLD_MAX_US);
  }
  if ((race_probe.active && (race_probe.hold_mode == 1U)) || (race_hold_pause > 0U)) {
    due = false;
  }
  if (due && (race_diff(start, now) > 1000)) {
    race_hold_beacon = beacon;
    race_hold_until = beacon + RACE_HOLD_OVER_US;
    race_hw_timer_arm(RACE_TIMER_HOLD, start);
    race_hold_armed = true;
  }
  race_telemetry.sender_next = next;
  race_telemetry.hold_due = race_hold_armed ? 1U : 0U;
}

// The hold timer: a hold frame in each hold buffer, so one is always pending while the other is
// on the bus. race_tx_done queues each again until race_hold_until.
void race_timer_hold(void) {
  const RaceSlot *slot = race_cur_slot;
  if (race_hold_armed && (slot != NULL) && (slot->period_us != 0U)) {
    CANPacket_t h;
    race_hold_frame(slot, &h);
    race_hold_sent = true;
    race_hold_t0 = microsecond_timer_get();
    race_hold_queued = 0U;
    for (uint8_t i = 0U; i < RACE_HOLD_FRAMES; i++) {
      if (race_hw_send(slot->bus, RACE_BUF_HOLD + i, &h, false)) {
        race_hold_queued += 1U;
      }
    }
    race_telemetry.holds += 1U;
    race_telemetry.hold_frames += race_hold_queued;
    race_telemetry.hold_t0 = race_hold_t0;
  }
  race_hold_armed = false;
}

static void race_hold_requeue(uint8_t buf, uint32_t now) {
  const RaceSlot *slot = race_cur_slot;
  if (race_hold_sent && (slot != NULL) && (race_diff(race_hold_until, now) > 0) && (race_hold_queued < RACE_HOLD_QUEUE_MAX)) {
    if (race_hw_resend(slot->bus, buf)) {
      race_hold_queued += 1U;
      race_telemetry.hold_frames += 1U;
    }
  }
}

// No more hold frames: none queued again, and the pending ones dropped.
static void race_hold_end(const RaceSlot *slot, uint32_t now) {
  race_hold_until = now;
  for (uint8_t i = 0U; i < RACE_HOLD_FRAMES; i++) {
    if (race_hw_pending(slot->bus, RACE_BUF_HOLD + i)) {
      race_hw_cancel(slot->bus, RACE_BUF_HOLD + i);
    }
  }
}

// At the sender's frame (start: its start on the bus): the hold, if one ran, is over. Returns
// whether it kept this frame back.
static bool race_hold_stop(const RaceSlot *slot, uint32_t now, uint32_t start, uint32_t dur) {
  bool delayed = false;
  if (race_hold_sent) {
    race_hold_end(slot, now);  // before ours is queued: a hold frame beats it
    if (race_diff(start + dur, race_hold_beacon) <= 0) {
      race_telemetry.hold_misses += 1U;  // the sender's frame got in ahead of the beacon
    } else {
      race_telemetry.hold_hits += 1U;
    }
    delayed = (race_diff(start, race_hold_t0) > 0) && (race_diff(start, race_hold_t0) <= RACE_HELD_US);
  }
  race_hold_sent = false;
  return delayed;
}

// ---- racing

static bool race_is(const RaceSlot *slot, const CANPacket_t *msg, uint8_t bus_number, uint32_t addr) {
  return (slot != NULL) && (addr != 0U) && (msg->extended == 0U) && (msg->addr == addr) && (bus_number == slot->bus);
}

// can_send: true when the frame was held for the slot, so it is not queued.
static bool race_hold(const RaceSlot *slot, const CANPacket_t *to_push, uint8_t bus_number) {
  bool held = race_is(slot, to_push, bus_number, (slot != NULL) ? slot->addr : 0U);
  if (held) {
    ENTER_CRITICAL();
    race_op = *to_push;
    race_op_ts = microsecond_timer_get();
    race_op_held = true;
    race_op_stale = false;
    EXIT_CRITICAL();
  }
  return held;
}

// Builds and sends the race frame from the sender's frame and openpilot's held one.
static void race_fire(const RaceSlot *slot, const CANPacket_t *stock, uint32_t now) {
  bool built = false;
  uint32_t op_age = get_ts_elapsed(now, race_op_ts);
  if (race_op_stale || (op_age >= slot->max_age_us)) {
    race_op_stale = true;
    if (op_age < slot->max_age_us) {
      op_age = slot->max_age_us;
    }
  }
  bool skip = race_probe.active && (race_probe.skip > 0U);
  if (skip) {
    race_probe.skip -= 1U;
  }
  if (race_op_held && (race_live || !race_op_stale) && !skip) {
    CANPacket_t out = *stock;
    mpu_safety_open();
    built = safety_race_build(stock, &race_op, op_age, &out);
    mpu_safety_close();
    if (built) {
      out.returned = 0U;
      out.rejected = 0U;
      out.bus = slot->bus;
      can_set_checksum(&out);
      if (!race_hw_send(slot->bus, RACE_BUF_FRAME, &out, true)) {
        can_send(&out, slot->bus, true);
      }
      race_telemetry.fires += 1U;
    }
  }
  race_live = built;
}

// The delayed-fire timer.
void race_timer_fire(void) {
  if ((race_cur_slot != NULL) && race_fire_pending) {
    race_fire_pending = false;
    race_fire(race_cur_slot, &race_fire_stock, microsecond_timer_get());
  }
}

// A race buffer's frame left the bus.
void race_tx_done(uint8_t buf, uint32_t now) {
  if (buf == RACE_BUF_FRAME) {
    race_telemetry.ours_end = now;
    race_telemetry.gap_us = now - race_telemetry.sender_end;
  } else if ((buf >= RACE_BUF_HOLD) && (buf < RACE_BUFS)) {
    race_telemetry.hold_done += 1U;
    race_telemetry.hold_last = now;
    race_hold_requeue(buf, now);
  } else {
    // not a race buffer
  }
}

// The sender's frame: fire (at once, or on the timer), then track its schedule and plan the next
// hold. Firing comes first so nothing else queues ahead of ours meanwhile.
static void race_rx_sender(const RaceSlot *slot, const CANPacket_t *rx, uint8_t bus_number, uint32_t now) {
  uint32_t delay_us = race_probe.active ? race_probe.delay_us : slot->delay_us;
  uint32_t dur = race_frame_us(rx, bus_number);
  bool delayed = race_hold_stop(slot, now, now - dur, dur);
  if ((delay_us == 0U) || (slot->period_us == 0U)) {
    race_fire_pending = false;
    race_fire(slot, rx, now);
  } else {
    race_fire_stock = *rx;
    race_fire_pending = true;
    race_hw_timer_arm(RACE_TIMER_FIRE, now + delay_us);
  }
  race_sender_dur = dur;
  race_telemetry.seq += 1U;
  race_telemetry.sender_start = now - dur;
  race_telemetry.sender_end = now;
  if (slot->period_us != 0U) {
    // a frame the hold kept back says nothing about the sender's schedule
    race_track_update(&race_sender, now - dur, !delayed, slot->period_us);
    race_telemetry.sender_per_q8 = race_sender.per_q8;
  }
  if ((slot->period_us != 0U) && (race_live || race_fire_pending)) {
    race_hold_plan(slot, now);
  } else {
    race_hold_armed = false;
    race_telemetry.hold_due = 0U;
  }
}

// set_safety_mode: back to power-up, so nothing learned or held under the old mode carries over
// (the calibration tool sets its overrides after the mode).
void race_reset(void) {
  ENTER_CRITICAL();
  race_probe.active = false;
  race_probe.skip = 0U;
  (void)memset(&race_sender, 0, sizeof(race_sender));
  (void)memset(&race_beacon, 0, sizeof(race_beacon));
  (void)memset(&race_telemetry, 0, sizeof(race_telemetry));
  race_op_held = false;
  race_op_stale = false;
  shadow_op_held = false;
  race_live = false;
  race_fire_pending = false;
  race_hold_armed = false;
  race_hold_sent = false;
  race_sender_dur = 0U;
  race_hold_queued = 0U;
  race_hold_pause = 0U;
  race_errors_known = false;
  EXIT_CRITICAL();
}

// can_rx, for every frame received on any bus.
static void race_rx(const RaceSlot *slot, const CANPacket_t *rx, uint8_t bus_number) {
  race_cur_slot = slot;
  if (slot != NULL) {
    uint32_t now = microsecond_timer_get();
    if (!slot->probe) {
      race_probe.active = false;
    }
    race_telemetry.probe = race_probe.active ? 1U : 0U;
    if (race_is(slot, rx, bus_number, slot->addr)) {
      race_rx_sender(slot, rx, bus_number, now);
    } else if ((slot->period_us != 0U) && race_is(slot, rx, bus_number, slot->beacon_addr)) {
      uint32_t start = now - race_frame_us(rx, bus_number);
      if (race_hold_sent) {
        race_hold_end(slot, now);  // the burst has the bus from here, and no hold frame follows it
      }
      race_track_update(&race_beacon, start, true, slot->period_us);
      race_telemetry.beacon_start = start;
      race_telemetry.beacon_next = race_track_next(&race_beacon);
      race_telemetry.beacon_per_q8 = race_beacon.per_q8;
    } else {
      // not the slot's
    }
  } else {
    race_live = false;
    race_hold_armed = false;
    race_fire_pending = false;
  }
}

// ---- shadowing
//
// A stock frame with no counter (opendbc safety, ShadowSlot) cannot be raced. openpilot's approved
// frame for the slot is kept here instead of queued, and right after each of the sender's frames
// the safety mode builds a copy from the two that goes out through the transmit FIFO: the newest
// frame on the bus is then ours until the sender's next one. No timing is kept: a copy a little
// late only shortens that. A mode without a slot changes nothing here.

static bool shadow_is(const ShadowSlot *slot, const CANPacket_t *msg, uint8_t bus_number) {
  return (slot != NULL) && (msg->extended == 0U) && (msg->addr == slot->addr) && (bus_number == slot->bus);
}

// can_send: true when the frame was kept for the slot, so it is not queued.
static bool shadow_hold(const ShadowSlot *slot, const CANPacket_t *to_push, uint8_t bus_number) {
  bool held = shadow_is(slot, to_push, bus_number);
  if (held) {
    ENTER_CRITICAL();
    shadow_op = *to_push;
    shadow_op_ts = microsecond_timer_get();
    shadow_op_held = true;
    EXIT_CRITICAL();
  }
  return held;
}

// can_rx, for every frame received on any bus: true with the copy to send in out.
static bool shadow_rx(const ShadowSlot *slot, const CANPacket_t *rx, uint8_t bus_number, CANPacket_t *out) {
  bool built = false;
  if (slot == NULL) {
    shadow_op_held = false;
  } else if (shadow_op_held && shadow_is(slot, rx, bus_number)) {
    uint32_t op_age = get_ts_elapsed(microsecond_timer_get(), shadow_op_ts);
    *out = *rx;
    mpu_safety_open();
    built = safety_shadow_build(rx, &shadow_op, op_age, out);
    mpu_safety_close();
    if (built) {
      out->returned = 0U;
      out->rejected = 0U;
      out->bus = slot->bus;
      can_set_checksum(out);
    }
  } else {
    // not the slot's, or nothing asked for
  }
  return built;
}

// 0xaa/0xab: calibration overrides. Ignored unless the current mode's slot allows them.
void race_probe_set(uint32_t delay_us, uint8_t hold_mode) {
  mpu_safety_open();
  const RaceSlot *slot = safety_race_slot();
  mpu_safety_close();
  if ((slot != NULL) && slot->probe) {
    race_probe.delay_us = MIN(delay_us, slot->period_us);
    race_probe.hold_mode = MIN(hold_mode, 1U);
    race_probe.active = true;
  } else {
    race_probe.active = false;
  }
}

// 0xac: the next fires build nothing, as when a race frame is missed. Only with the overrides on.
void race_probe_skip(uint32_t fires) {
  if (race_probe.active) {
    race_probe.skip = MIN(fires, 50U);
  }
}

#endif  // BOARD_DRIVERS_RACE_H
