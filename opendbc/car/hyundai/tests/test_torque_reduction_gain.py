import unittest

from opendbc.car.hyundai.carcontroller import compute_torque_reduction_gain
from opendbc.testing import parameterized


def settle(steering_torque, angle_error, v_ego=15., lat_active=True, gain=1.0):
  for _ in range(200):
    gain = compute_torque_reduction_gain(steering_torque, angle_error, v_ego, lat_active, gain)
  return gain


class TestTorqueReductionGain(unittest.TestCase):
  @parameterized("case, steering_torque, angle_error, expected", [
    ("no torque", 0, 5.0, 1.0),
    ("light torque toward target", 200, 5.0, 1.0),
    ("light torque toward target, right", -200, -5.0, 1.0),
    ("light torque against target", 200, -5.0, 0.752),
    ("light torque, error within noise", 200, 0.3, 0.752),
    ("strong torque toward target", 600, 5.0, 0.328),
    ("strong torque against target", 600, -5.0, 0.328),
  ])
  def test_settled_gain(self, case, steering_torque, angle_error, expected):
    self.assertAlmostEqual(settle(steering_torque, angle_error), expected, places=3)

  def test_inactive(self):
    self.assertEqual(settle(200, 5.0, lat_active=False), 0.0)

  def test_rate_limited(self):
    gain = compute_torque_reduction_gain(600, -5.0, 15., True, 1.0)
    self.assertAlmostEqual(gain, 0.98, places=3)
