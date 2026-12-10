"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The race slot driver (board/drivers/race.h) on the Mazda slot, through libpanda: a radar sends
CRZ_INFO every 20 ms, the PCM sends 0xFD and the burst behind it every 20 ms and reads CRZ_INFO
1 ms after 0xFD is due, and this test plays the bus in between: the lowest ID pending goes next,
so the burst beats the panda's hold frames, and those beat the radar.
"""
import ctypes
import unittest

from opendbc.car.mazda.mazdacan import crz_info_checksum
from opendbc.car.mazda.values import MazdaSafetyFlags
from opendbc.car.structs import CarParams
from panda.tests.libpanda import libpanda_py

lib = libpanda_py.libpanda
CANPacket = libpanda_py.CANPacket

RADAR_RACE, PCM_HOLD, RACE_PROBE = (f.value for f in (MazdaSafetyFlags.RADAR_RACE, MazdaSafetyFlags.PCM_HOLD,
                                                     MazdaSafetyFlags.RACE_PROBE))
CRZ_INFO, CRZ_CTRL, ENGINE = 0x21B, 0x21C, 0xFD
HOLD_ID = 0x21A << 18
PERIOD = 20000
RADAR_US = 236   # CRZ_INFO on the bus
OURS_US = 230
OURS_LATENCY_US = 200  # from the radar's frame ending to ours being queued (433 us end to end on the car)
BEACON_US = 230
HOLD_US = 292
RADAR = 1_000_000  # the radar's first frame
BURST_US = 1900  # 0xFD and the PCM frames queued behind it
READ_US = 1000   # the PCM reads this long after 0xFD is due

for name, argtypes, restype in (
  ("can_send", [ctypes.POINTER(CANPacket), ctypes.c_uint8, ctypes.c_bool], None),
  ("race_test_rx", [ctypes.POINTER(CANPacket), ctypes.c_uint8], None),
  ("race_test_tx_done", [ctypes.c_uint8, ctypes.c_uint32], None),
  ("race_test_set_state", [ctypes.c_bool, ctypes.c_bool], None),
  ("race_test_reset", [], None),
  ("race_timer_hold", [], None),
  ("race_probe_set", [ctypes.c_uint32, ctypes.c_uint8], None),
  ("race_probe_skip", [ctypes.c_uint32], None),
  ("shadow_test_rx", [ctypes.POINTER(CANPacket), ctypes.c_uint8, ctypes.POINTER(CANPacket)], ctypes.c_bool),
):
  getattr(lib, name).argtypes = argtypes
  getattr(lib, name).restype = restype


class HwFrame(ctypes.Structure):
  _fields_ = [("bus", ctypes.c_uint8), ("buf", ctypes.c_uint8), ("pad", ctypes.c_uint8 * 2), ("addr", ctypes.c_uint32),
              ("extended", ctypes.c_uint8), ("len", ctypes.c_uint8), ("data", ctypes.c_uint8 * 8)]


class Telemetry(ctypes.LittleEndianStructure):
  _pack_ = 1
  _fields_ = [(n, ctypes.c_uint32) for n in ("seq", "fires", "holds", "hold_hits", "hold_misses", "sender_start",
                                               "sender_end", "ours_end", "beacon_start", "sender_next", "beacon_next",
                                               "sender_per_q8", "beacon_per_q8", "gap_us", "hold_frames", "hold_done",
                                               "bus_errors", "hold_t0", "hold_last")] + \
             [(n, ctypes.c_uint8) for n in ("hold_due", "probe", "hold_paused", "pad")]


timer = ctypes.c_uint32.in_dll(lib, "timer")
hw_log = (HwFrame * 64).in_dll(lib, "race_hw_log")
hw_log_n = ctypes.c_uint32.in_dll(lib, "race_hw_log_n")
hw_pending = ctypes.c_uint32.in_dll(lib, "race_hw_pending_mask")
timer_at = (ctypes.c_uint32 * 2).in_dll(lib, "race_hw_timer_at")
timer_armed = (ctypes.c_uint32 * 2).in_dll(lib, "race_hw_timer_armed")
hw_errors = ctypes.c_uint32.in_dll(lib, "race_hw_error_cnt")
tel = Telemetry.in_dll(lib, "race_telemetry")


def crz_info(ctr, accel_raw=4095, active=True):
  d = bytearray(8)
  f1 = 4095
  d[0] = (f1 >> 11) & 0x03
  d[1] = (f1 >> 3) & 0xFF
  d[2] = ((f1 << 5) & 0xE0) | ((accel_raw >> 11) & 0x03)
  d[3] = (accel_raw >> 3) & 0xFF
  d[4] = ((accel_raw << 5) & 0xE0) | (0x02 if active else 0)
  d[6] = ctr & 0x0F
  d[7] = crz_info_checksum(d)
  return bytes(d)


class Bus:
  """Just enough bus. Each cycle the radar's frame is due at its time and 0xFD at its own; the
  PCM's burst follows 0xFD; a hold frame goes whenever one is pending and 0xFD is not; the radar
  goes when nothing else is pending; ours follows the radar unless the burst is pending. stale
  counts the PCM's reads that found the radar's frame newer than ours."""

  def __init__(self, test, radar_phase, beacon_phase, radar_per=PERIOD, beacon_per=PERIOD, beacon_late=lambda n: 0):
    self.beacon_late = beacon_late  # 0xFD starts this long after its timer tick; the read does not move
    self.test = test
    self.radar_phase, self.beacon_phase = radar_phase, beacon_phase
    self.radar_per, self.beacon_per = radar_per, beacon_per
    self.ctr = 0
    self.seen = 0
    self.stale = []        # cycles
    self.held = []         # cycles a hold ran in
    self.hold_frames = []  # per hold
    self.stray = 0         # hold frames still pending once 0xFD was seen

  def at(self, t):
    timer.value = int(t) & 0xFFFFFFFF

  def ours(self):
    n = 0
    while self.seen < hw_log_n.value:
      f = hw_log[self.seen % 64]
      if f.buf == 0:
        self.test.assertEqual((CRZ_INFO, 0), (f.addr, f.extended))
        self.test.assertEqual((self.ctr + 1) & 0xF, f.data[6] & 0xF)
        n += 1
      else:
        self.test.assertEqual((HOLD_ID, 1, 8), (f.addr, f.extended, f.len))
      self.seen += 1
    return n

  def rx(self, addr, dat, t):
    self.at(t)
    lib.race_test_rx(ctypes.byref(libpanda_py.make_CANPacket(addr, 0, dat)), 0)

  def cycle(self, n, op_accel_raw=4095, radar_active=True):
    radar = int(n * self.radar_per + self.radar_phase)
    tick = int(n * self.beacon_per + self.beacon_phase)
    beacon = tick + self.beacon_late(n)
    self.at(radar - 5000)
    lib.can_send(ctypes.byref(libpanda_py.make_CANPacket(CRZ_INFO, 0, crz_info(0, op_accel_raw))), 0, False)
    # the bus from the earliest event on: (time it is free, what has gone)
    t = min(radar, beacon)
    hold_at = None
    if timer_armed[1]:
      hold_at = radar + (((timer_at[1] - radar + 0x80000000) & 0xFFFFFFFF) - 0x80000000)
      t = min(t, hold_at)
    beacon_end = radar_end = ours_end = None
    frames = 0
    for _ in range(64):
      if hold_at is not None and t >= hold_at:
        self.at(hold_at)
        timer_armed[1] = 0
        lib.race_timer_hold()
        hold_at = None
        self.held.append(n)
      pending_hold = hw_pending.value & 0b110
      if beacon_end is None and t >= beacon:
        beacon_end = t + BEACON_US  # 0xFD, then the burst behind it
        self.rx(ENGINE, bytes(8), beacon_end)
        self.stray += bin(hw_pending.value & 0b110).count("1")
        t += BURST_US
      elif pending_hold:
        buf = 1 if pending_hold & 0b10 else 2
        t += HOLD_US + 6
        self.at(t)
        lib.race_test_tx_done(buf, t)
        frames += 1
      elif radar_end is None and t >= radar:
        radar_end = t + RADAR_US
        self.ctr = (self.ctr + 1) & 0xF
        self.rx(CRZ_INFO, crz_info(self.ctr, active=radar_active), radar_end)
        self.sent = self.ours()
        t = radar_end + 6
      elif radar_end is not None and ours_end is None and self.sent and t >= radar_end + OURS_LATENCY_US:
        ours_end = t + OURS_US
        self.at(ours_end)
        lib.race_test_tx_done(0, ours_end)
        t = ours_end + 6
      elif radar_end is not None and beacon_end is not None and (ours_end is not None or not self.sent):
        break
      else:
        t = min(x for x in (radar if radar_end is None else None, beacon if beacon_end is None else None, hold_at,
                            radar_end + OURS_LATENCY_US if radar_end is not None and ours_end is None and self.sent else None)
                if x is not None and x > t)
    else:
      self.test.fail(f"cycle {n} never ended")
    if frames:
      self.hold_frames.append(frames)
    read = tick + READ_US
    if self.sent and radar_end <= read < ours_end:
      self.stale.append(n)
    return self.sent


class TestRace(unittest.TestCase):
  def setUp(self):
    self.configure(RADAR_RACE | PCM_HOLD)

  def configure(self, param, allowed=True, moving=True):
    self.assertEqual(0, lib.set_safety_hooks(CarParams.SafetyModel.mazda, param))
    lib.race_test_reset()
    lib.race_test_set_state(allowed, moving)

  def run_bus(self, bus, cycles, start=0, **kw):
    for n in range(start, cycles):
      self.assertEqual(1, bus.cycle(n, **kw))  # our frame after every radar frame

  def test_denso_slot_never_holds(self):
    self.configure(RADAR_RACE)
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + 100)
    self.run_bus(bus, 200)
    self.assertEqual(0, tel.holds)
    self.assertEqual(0, timer_armed[1])
    self.assertGreater(len(bus.stale), 100)  # this bus would freeze a PCM that reads on a schedule

  def test_holds_a_radar_frame_due_just_ahead_of_the_beacon(self):
    # The radar's frame is due to end 100 us before 0xFD: unheld it gets in ahead of the PCM's
    # burst, which then goes between it and ours, and the PCM reads the radar's frame. Held until
    # 0xFD is on the bus, it follows the burst, and so does ours.
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + 100)
    self.run_bus(bus, 700)
    first = bus.held[0]
    self.assertLess(first, 100)
    self.assertEqual(list(range(first, 700)), bus.held)  # every cycle, to the end: held frames do not move the prediction
    self.assertEqual([], [n for n in bus.stale if n >= first])
    self.assertEqual(tel.holds, tel.hold_hits)
    self.assertEqual(0, bus.stray)  # none left for after the burst
    self.assertLessEqual(max(bus.hold_frames), 10)  # longer as the prediction ages, never past the hold's 4 ms

  def test_holds_a_radar_frame_due_just_after_the_beacon(self):
    # Due 100 us after 0xFD's tick: the burst keeps the radar's frame back, unless 0xFD starts late
    # (its interrupt's latency, 250 us on every other cycle here) and the radar gets in first.
    def late(n):
      return 250 * (n % 2)
    self.configure(RADAR_RACE)  # unheld
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR - 100, beacon_late=late)
    self.run_bus(bus, 100)
    self.assertEqual(50, len(bus.stale))
    self.configure(RADAR_RACE | PCM_HOLD)
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR - 100, beacon_late=late)
    self.run_bus(bus, 400)
    self.assertGreater(tel.holds, 200)
    self.assertEqual([], [n for n in bus.stale if n >= bus.held[0]])

  def test_no_hold_with_the_radar_clear_of_the_beacon(self):
    for name, beacon in (("ours is long done before 0xFD", RADAR + RADAR_US + 3000),
                         ("the burst keeps the radar's frame anyway", RADAR - 1000),
                         ("half a period apart", RADAR + 10000)):
      with self.subTest(name):
        self.configure(RADAR_RACE | PCM_HOLD)
        bus = Bus(self, radar_phase=RADAR, beacon_phase=beacon)
        self.run_bus(bus, 300)
        self.assertEqual(0, tel.holds)
        self.assertEqual([], bus.stale)

  def test_the_radar_drifting_across_the_beacon_is_never_read(self):
    # The radar runs 0.5 us a cycle fast against the PCM, so its frame comes up on 0xFD from
    # behind the burst, crosses it and moves clear: about 3000 cycles in the hold's window, every
    # one resting on a prediction from before it.
    bus = Bus(self, radar_phase=RADAR + 3000, beacon_phase=RADAR, radar_per=PERIOD - 0.5, beacon_per=PERIOD)
    self.run_bus(bus, 12000)
    self.assertGreater(tel.holds, 1500)
    # the first cycle the radar gets in ahead of the burst is seen before it can be predicted
    self.assertLessEqual(len(bus.stale), 2)
    self.assertLess(tel.hold_misses, 5)
    self.assertLess(abs(tel.sender_per_q8 / 256 - (PERIOD - 0.5)), 0.05)

  def test_probe_overrides_need_the_probe_slot(self):
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + 100)
    lib.race_probe_set(0, 1)  # never hold: refused without RACE_PROBE
    self.run_bus(bus, 100)
    self.assertGreater(tel.holds, 0)
    self.assertEqual(0, tel.probe)

  def test_probe_can_switch_the_hold_off(self):
    self.configure(RADAR_RACE | PCM_HOLD | RACE_PROBE, allowed=False, moving=False)
    lib.race_probe_set(0, 1)
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + 100)
    self.run_bus(bus, 100, op_accel_raw=4095 + 300, radar_active=False)  # parked, radar's ACC off
    self.assertEqual(1, tel.probe)
    self.assertEqual(0, tel.holds)

  def test_a_bus_error_pauses_the_holds(self):
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + 100)
    self.run_bus(bus, 100)
    holds = tel.holds
    self.assertGreater(holds, 20)
    hw_errors.value += 3
    self.run_bus(bus, 340, start=100)  # the race itself goes on
    self.assertLessEqual(tel.holds, holds + 1)  # at most the one already armed
    self.assertEqual(3, tel.bus_errors)
    self.assertEqual(1, tel.hold_paused)
    self.run_bus(bus, 440, start=340)
    self.assertEqual(0, tel.hold_paused)
    self.assertGreater(tel.holds, holds + 50)

  def test_a_hold_stops_without_the_beacon(self):
    # 0xFD never comes: the hold frames stop on their own, well inside the hold's 4 ms
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + 100)
    self.run_bus(bus, 100)
    self.assertTrue(timer_armed[1])
    t = timer_at[1]
    bus.at(t)
    timer_armed[1] = 0
    lib.race_timer_hold()
    frames = 0
    while hw_pending.value & 0b110:
      t += HOLD_US + 6
      bus.at(t)
      lib.race_test_tx_done(1 if hw_pending.value & 0b10 else 2, t)
      frames += 1
      self.assertLess(frames, 24)
    self.assertLessEqual(frames * (HOLD_US + 6), 4000)

  def test_probe_skips_a_fire(self):
    self.configure(RADAR_RACE | PCM_HOLD | RACE_PROBE, allowed=False, moving=False)
    lib.race_probe_set(0, 1)
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + 10000)
    sent = []
    for n in range(40):
      if n == 20:
        lib.race_probe_skip(1)
      sent.append(bus.cycle(n, op_accel_raw=4095 + 300, radar_active=False))
    self.assertEqual([1] * 20 + [0] + [1] * 19, sent)

  def test_probe_skip_needs_the_probe(self):
    bus = Bus(self, radar_phase=RADAR, beacon_phase=RADAR + 10000)
    self.run_bus(bus, 10)
    lib.race_probe_skip(5)
    self.run_bus(bus, 20, start=10)



def crz_ctrl(setting, base="0a018b2000001000"):
  d = bytearray.fromhex(base)
  d[2] = (d[2] & ~0x1C & 0xFF) | (setting << 2)
  return bytes(d)


class TestShadow(unittest.TestCase):
  """The shadow slot on Mazda's CRZ_CTRL: openpilot's frame is kept, and each of the radar's frames
  is followed by a copy carrying openpilot's distance bars."""

  def setUp(self):
    self.configure(RADAR_RACE | PCM_HOLD)

  def configure(self, param):
    self.assertEqual(0, lib.set_safety_hooks(CarParams.SafetyModel.mazda, param))
    lib.race_test_reset()
    self.drain()
    timer.value = 1_000_000

  def tearDown(self):
    self.drain()  # a blocked frame comes back on the rx queue

  @staticmethod
  def drain():
    for q in (lib.tx1_q, lib.rx_q):
      while lib.can_pop(q, ctypes.byref(CANPacket())):
        pass

  def ask(self, setting):
    lib.can_send(ctypes.byref(libpanda_py.make_CANPacket(CRZ_CTRL, 0, crz_ctrl(setting, "0000000000000000"))), 0, False)

  def radar(self, setting, addr=CRZ_CTRL, bus=0):
    out = CANPacket()
    built = lib.shadow_test_rx(ctypes.byref(libpanda_py.make_CANPacket(addr, bus, crz_ctrl(setting))), bus, ctypes.byref(out))
    return bytes(out.data[0:8]) if built else None

  def test_openpilots_frame_is_kept_not_sent(self):
    self.ask(3)
    self.assertFalse(lib.can_pop(lib.tx1_q, ctypes.byref(CANPacket())))

  def test_the_radars_frame_is_followed_by_ours(self):
    self.ask(3)
    for radar_setting in (1, 2, 4):
      self.assertEqual(crz_ctrl(3), self.radar(radar_setting))

  def test_nothing_without_openpilots_frame(self):
    self.assertIsNone(self.radar(1))

  def test_nothing_when_the_radar_already_shows_it_or_shows_no_bars(self):
    self.ask(3)
    self.assertIsNone(self.radar(3))
    self.assertIsNone(self.radar(0))

  def test_only_the_slots_frame_on_its_bus(self):
    self.ask(3)
    self.assertIsNone(self.radar(1, addr=CRZ_INFO))
    self.assertIsNone(self.radar(1, bus=2))

  def test_a_stale_frame_is_dropped(self):
    self.ask(3)
    timer.value += 900_000
    self.assertEqual(crz_ctrl(3), self.radar(1))
    timer.value += 200_000
    self.assertIsNone(self.radar(1))

  def test_a_mode_change_forgets_the_frame(self):
    self.ask(3)
    self.configure(RADAR_RACE | PCM_HOLD)
    self.assertIsNone(self.radar(1))

  def test_no_slot_without_the_race(self):
    self.configure(0)
    self.ask(3)  # not in the stock tx list: blocked
    self.assertFalse(lib.can_pop(lib.tx1_q, ctypes.byref(CANPacket())))
    self.assertIsNone(self.radar(1))


if __name__ == "__main__":
  unittest.main()
