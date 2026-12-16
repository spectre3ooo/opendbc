import unittest
from types import SimpleNamespace

from opendbc.can import CANPacker, CANParser
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai.hyundaicanfd import CanBus, create_acc_control
from opendbc.sunnypilot.car.hyundai.lead_data_ext import CanFdLeadData

V_CRUISE_UNSET = 255 * CV.KPH_TO_MS


class TestAccControlPaused(unittest.TestCase):
  """Stock SCC shows paused (ACCMode 4) with the set speed while main is on and disengaged, so the cluster keeps it."""

  def setUp(self):
    self.packer = CANPacker("hyundai_canfd_generated")
    self.CAN = CanBus(None, {0: {}, 1: {}, 2: {}})
    self.parser = CANParser("hyundai_canfd_generated", [("SCC_CONTROL", 50)], self.CAN.ECAN)
    self.tuning = SimpleNamespace(stopping=False, actual_accel=0.5, jerk_lower=0, jerk_upper=0, comfort_band_upper=0, comfort_band_lower=0)

  def send(self, enabled, main_on, set_speed_ms, gas=False):
    hud = SimpleNamespace(leadDistanceBars=2, setSpeed=set_speed_ms)
    lead = CanFdLeadData(3, 30.0, 0.0, True)
    lead.target_distance = 204.6
    set_speed_units = set_speed_ms * CV.MS_TO_MPH
    msg = create_acc_control(self.packer, self.CAN, enabled, 0, 0.5, False, gas, set_speed_units, hud, lead, main_on, self.tuning)
    self.parser.update([(0, [msg])])
    return self.parser.vl["SCC_CONTROL"]

  def test_acc_mode(self):
    set_60 = 60 * CV.MPH_TO_MS
    cases = (
      # enabled, main_on, set speed, gas, ACCMode
      (True, True, set_60, False, 1),
      (True, True, set_60, True, 2),
      (False, True, set_60, False, 4),  # paused: remembered set speed shown
      (False, True, V_CRUISE_UNSET, False, 0),  # main just turned on, nothing set yet: "---"
      (False, False, set_60, False, 0),  # main off
      (False, True, 0.0, False, 0),
    )
    for enabled, main_on, set_speed, gas, acc_mode in cases:
      with self.subTest(enabled=enabled, main_on=main_on, set_speed=set_speed, gas=gas):
        vl = self.send(enabled, main_on, set_speed, gas)
        self.assertEqual(vl["ACCMode"], acc_mode)
        self.assertEqual(vl["MainMode_ACC"], int(main_on))

  def test_paused_keeps_set_speed(self):
    # aReq comes from the tuning controller, which zeroes it while not longActive (and safety requires 0 when disengaged)
    self.tuning.actual_accel = 0.0
    vl = self.send(False, True, 60 * CV.MPH_TO_MS)
    self.assertEqual(vl["ACCMode"], 4)
    self.assertEqual(vl["aReqValue"], 0)
    self.assertEqual(vl["VSetDis"], 60)


if __name__ == "__main__":
  unittest.main()
