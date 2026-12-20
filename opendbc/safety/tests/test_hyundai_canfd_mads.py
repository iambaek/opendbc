#!/usr/bin/env python3
import unittest

from opendbc.car.hyundai.values import HyundaiSafetyFlags

from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.common import state_buffer
from opendbc.safety.tests.hyundai_common import Buttons
from opendbc.safety.tests.test_hyundai_canfd import TestHyundaiCanfdBase, TestHyundaiCanfdLKASteeringEV, TestHyundaiCanfdLFASteeringAltButtons


class MadsBase(TestHyundaiCanfdBase):
  """MADS: lateral allowed independently of longitudinal, via controls_allowed_lateral.

  Mixed into a full Hyundai CAN-FD test class, so with MADS enabled but lateral not engaged
  every stock safety test still runs and must still pass.
  """
  ALT_EXP = ALTERNATIVE_EXPERIENCE.ENABLE_MADS
  LFA_BUTTONS_MSG = "CRUISE_BUTTONS"

  def setUp(self):
    super().setUp()
    self.safety.set_alternative_experience(self.ALT_EXP)
    self.safety.safety_heartbeat_mads(True)

  def _lfa_button_msg(self, pressed):
    return self.packer.make_can_msg_safety(self.LFA_BUTTONS_MSG, self.PT_BUS, {"LDA_BTN": pressed})

  def _acc_main_msg(self, on):
    return self.packer.make_can_msg_safety("SCC_CONTROL", self.SCC_BUS, {"MainMode_ACC": on})

  def _rx_invalid(self, msg, err_msg):
    """A failing msg must also exit lateral, and change nothing else but the RX and MADS status"""
    ffi = libsafety_py.ffi
    excluded = [(ffi.offsetof("SafetyState", "rx_status"), ffi.sizeof("RxStatus[%d]" % len(self.safety.safety_a.state.rx_status))),
                (ffi.offsetof("SafetyState", "mads"), ffi.sizeof("MadsState")),
                (ffi.offsetof("SafetyState", "controls_allowed_lateral"), ffi.sizeof("bool"))]

    def state():
      buf = bytearray(state_buffer("safety_a")[:ffi.sizeof("SafetyState")])
      for start, size in excluded:
        buf[start:start + size] = bytes(size)
      return bytes(buf)

    self.safety.set_controls_allowed(True)
    before = state()
    if self._rx(msg):
      return False
    self.assertFalse(self.safety.get_controls_allowed(), err_msg)
    self.assertFalse(self.safety.get_controls_allowed_lateral(), err_msg)
    self.safety.set_controls_allowed(True)
    self.assertEqual(before, state(), err_msg)
    return True

  def _press_lfa(self):
    self.assertTrue(self._rx(self._lfa_button_msg(1)))
    self.assertTrue(self._rx(self._lfa_button_msg(0)))

  def _engage_lateral(self):
    self._press_lfa()
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self.safety.get_controls_allowed())

  def test_mads_lfa_button_engages_lateral_only(self):
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self._engage_lateral()
    # steering allowed, longitudinal still not
    self.assertTrue(self._tx(self._torque_cmd_msg(self.MAX_RATE_UP)))

  def test_mads_no_torque_without_lateral(self):
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self._tx(self._torque_cmd_msg(self.MAX_RATE_UP)))

  def test_mads_disabled_never_engages(self):
    self.safety.set_alternative_experience(0)
    self._press_lfa()
    self._rx(self._acc_main_msg(1))
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self._tx(self._torque_cmd_msg(self.MAX_RATE_UP)))

  def test_mads_acc_main_edges(self):
    self._rx(self._acc_main_msg(0))
    self._rx(self._acc_main_msg(1))
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self._rx(self._acc_main_msg(0))
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_mads_openpilot_engagement_engages_lateral(self):
    self._rx(self._pcm_status_msg(False))
    self._rx(self._button_msg(Buttons.SET))
    self._rx(self._pcm_status_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self.safety.get_controls_allowed_lateral())

  def test_mads_brake_remain_active(self):
    self._engage_lateral()
    self._rx(self._speed_msg(10))
    self._rx(self._user_brake_msg(1))
    self.assertTrue(self.safety.get_controls_allowed_lateral())

  def test_mads_heartbeat_mismatch(self):
    self._engage_lateral()
    self.safety.safety_heartbeat_mads(False)
    for _ in range(2):
      self.safety.safety_heartbeat_check()
      self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.safety.safety_heartbeat_check()
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_mads_rx_lag_exits_lateral(self):
    self._engage_lateral()
    self.safety.set_rx_checks_received(0, 2_000_000)
    self.safety.safety_tick()
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_mads_invalid_rx_exits_lateral(self):
    self._engage_lateral()
    msg = self._torque_driver_msg(0)
    msg.data[0] ^= 0xFF  # checksum
    self.assertFalse(self._rx(msg))
    self.assertFalse(self.safety.get_controls_allowed_lateral())


class MadsDisengageOnBrakeBase(MadsBase):
  ALT_EXP = ALTERNATIVE_EXPERIENCE.ENABLE_MADS | ALTERNATIVE_EXPERIENCE.MADS_DISENGAGE_LATERAL_ON_BRAKE

  def test_mads_brake_remain_active(self):
    self._engage_lateral()
    self._rx(self._user_brake_msg(1))
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self._rx(self._user_brake_msg(0))
    self.assertFalse(self.safety.get_controls_allowed_lateral())


class MadsPauseOnBrakeBase(MadsBase):
  ALT_EXP = ALTERNATIVE_EXPERIENCE.ENABLE_MADS | ALTERNATIVE_EXPERIENCE.MADS_PAUSE_LATERAL_ON_BRAKE

  def test_mads_brake_remain_active(self):
    self._engage_lateral()
    self._rx(self._user_brake_msg(1))
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    # LFA press while braking doesn't engage
    self._press_lfa()
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    # brake release resumes, brake was the only reason
    self._rx(self._user_brake_msg(0))
    self.assertTrue(self.safety.get_controls_allowed_lateral())

  def test_mads_pause_no_resume_after_other_reason(self):
    self._engage_lateral()
    self._rx(self._user_brake_msg(1))
    self.safety.set_rx_checks_received(0, 2_000_000)
    self.safety.safety_tick()
    self.safety.set_rx_checks_received(-1, 0)
    self._rx(self._user_brake_msg(0))
    self.assertFalse(self.safety.get_controls_allowed_lateral())


# KIA EV6 HDA2: LKA steering msg, EV
class TestHyundaiCanfdLKASteeringEVMads(MadsBase, TestHyundaiCanfdLKASteeringEV):
  pass


class TestHyundaiCanfdLKASteeringEVMadsDisengageOnBrake(MadsDisengageOnBrakeBase, TestHyundaiCanfdLKASteeringEV):
  pass


class TestHyundaiCanfdLKASteeringEVMadsPauseOnBrake(MadsPauseOnBrakeBase, TestHyundaiCanfdLKASteeringEV):
  pass


class TestHyundaiCanfdLFASteeringAltButtonsMads(MadsBase, TestHyundaiCanfdLFASteeringAltButtons):
  LFA_BUTTONS_MSG = "CRUISE_BUTTONS_ALT"
  GAS_MSG = ("ACCELERATOR", "ACCELERATOR_PEDAL")
  SCC_BUS = 0
  EXTRA_SAFETY_PARAM = HyundaiSafetyFlags.EV_GAS


if __name__ == "__main__":
  unittest.main()
