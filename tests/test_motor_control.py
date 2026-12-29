#!/usr/bin/env python3
"""Unit tests: PID, Clarke/Park transforms, SVPWM, DC + FOC simulation.
Run: python3 -m unittest discover -s tests -v   (pytest also works)"""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "simulation"))

from foc_sim import (clarke, foc_metrics, inverse_clarke, inverse_park, park,
                     simulate_foc, svpwm_duties)
from motor_sim import (MANUAL_GAINS, PID, DCMotorParams, PIDGains, Scenario,
                       grid_search_autotune, pole_placement_gains,
                       robustness_check, simulate_dc, step_metrics)


class TestPID(unittest.TestCase):
    def test_output_clamped_and_antiwindup(self):
        pid = PID(PIDGains(1.0, 10.0), dt=0.01, out_min=-5, out_max=5)
        for _ in range(1000):           # long saturation, err > 0
            u = pid.step(setpoint=100.0, measurement=0.0)
        self.assertEqual(u, 5.0)
        # Integral must not have wound up: reversing error recovers fast
        u = pid.step(setpoint=0.0, measurement=100.0)
        self.assertLess(u, 0.0)

    def test_derivative_on_measurement_no_kick(self):
        pid = PID(PIDGains(0.0, 0.0, kd=1.0), dt=0.01,
                  out_min=-1e6, out_max=1e6)
        pid.step(0.0, 0.0)
        u = pid.step(100.0, 0.0)        # setpoint step, meas unchanged
        self.assertAlmostEqual(u, 0.0)

    def test_feedforward_added(self):
        pid = PID(PIDGains(0.0, 0.0), dt=0.01, out_min=-12, out_max=12)
        self.assertAlmostEqual(pid.step(0, 0, feedforward=7.5), 7.5)


class TestTransforms(unittest.TestCase):
    def test_clarke_balanced(self):
        a, b = clarke(1.0, -0.5, -0.5)
        self.assertAlmostEqual(a, 1.0)
        self.assertAlmostEqual(b, 0.0)

    def test_clarke_inverse_roundtrip(self):
        for ia, ib in [(2.0, -1.0), (-0.3, 1.7), (0.0, 0.0)]:
            ic = -ia - ib
            a, b = clarke(ia, ib, ic)
            ra, rb, rc = inverse_clarke(a, b)
            self.assertAlmostEqual(ra, ia, places=9)
            self.assertAlmostEqual(rb, ib, places=9)
            self.assertAlmostEqual(rc, ic, places=9)

    def test_park_inverse_roundtrip(self):
        for theta in (0.0, 0.7, -2.1, math.pi):
            d, q = park(1.3, -0.4, theta)
            a, b = inverse_park(d, q, theta)
            self.assertAlmostEqual(a, 1.3, places=9)
            self.assertAlmostEqual(b, -0.4, places=9)

    def test_park_aligned_current_is_pure_d(self):
        # Current vector aligned with rotor flux -> iq = 0, no torque
        theta = 0.9
        a, b = inverse_park(2.0, 0.0, theta)
        d, q = park(a, b, theta)
        self.assertAlmostEqual(d, 2.0, places=9)
        self.assertAlmostEqual(q, 0.0, places=9)

    def test_svpwm_duties_in_range_and_ordered(self):
        for va, vb in [(6, 0), (0, 6), (-5, -5), (13, 0), (0, 0)]:
            duties = svpwm_duties(va, vb, 24.0)
            for d in duties:
                self.assertGreaterEqual(d, 0.0)
                self.assertLessEqual(d, 1.0)
        da, db, dc = svpwm_duties(6.0, 0.0, 24.0)
        self.assertGreater(da, db)
        self.assertAlmostEqual(db, dc)


class TestDCSimulation(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.manual = step_metrics(simulate_dc(MANUAL_GAINS))

    def test_manual_gains_meet_spec(self):
        m = self.manual
        self.assertLess(m["overshoot_pct"], 10.0)
        self.assertLess(m["settling_time_s"], 1.5)
        self.assertLess(abs(m["steady_state_error_rpm"]), 5.0)

    def test_current_limit_respected(self):
        self.assertLessEqual(self.manual["max_current_a"], 4.1)

    def test_load_step_recovers(self):
        self.assertGreater(self.manual["load_dip_rpm"], 20.0)   # dip exists
        self.assertLess(self.manual["load_recovery_s"], 1.0)    # and recovers

    def test_encoder_quantisation_adds_noise(self):
        q = step_metrics(simulate_dc(MANUAL_GAINS))
        ideal = step_metrics(simulate_dc(
            MANUAL_GAINS, scenario=Scenario(encoder_quantisation=False)))
        self.assertGreater(q["meas_noise_std_rpm"],
                           ideal["meas_noise_std_rpm"] + 0.5)

    def test_pole_placement_beats_manual_itae(self):
        pp = step_metrics(simulate_dc(pole_placement_gains()))
        self.assertLess(pp["itae"], self.manual["itae"])
        self.assertLess(pp["overshoot_pct"], 2.0)

    def test_autotune_coarse_grid_improves(self):
        gains, m = grid_search_autotune(
            kp_grid=[0.04, 0.08, 0.12], ki_grid=[0.15, 0.4, 0.8],
            kd_grid=(0.0, 0.0003))
        self.assertLess(m["itae"], self.manual["itae"])
        self.assertLessEqual(gains.kp, 0.12)

    def test_robustness_perturbed_plants_stable(self):
        for name, m in robustness_check(pole_placement_gains()).items():
            self.assertLess(m["overshoot_pct"], 15.0, name)
            self.assertLess(abs(m["steady_state_error_rpm"]), 10.0, name)

    def test_motor_params_sanity(self):
        p = DCMotorParams()
        self.assertAlmostEqual(p.stall_current, 10.0)
        self.assertTrue(2400 < p.no_load_rpm < 2700)
        self.assertAlmostEqual(p.Kt, p.Ke)  # SI identity


class TestFOCSimulation(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = foc_metrics(simulate_foc())

    def test_foc_tracks_speed(self):
        self.assertLess(self.m["overshoot_pct"], 5.0)
        self.assertLess(self.m["settling_time_s"], 1.0)
        self.assertAlmostEqual(self.m["final_rpm"], 2000.0, delta=20.0)

    def test_id_held_at_zero(self):
        self.assertLess(abs(self.m["id_steady_a"]), 0.05)
        self.assertLess(self.m["id_rms_a"], 0.05)

    def test_iq_produces_load_torque(self):
        # Steady iq must supply load + friction: (0.15 + B*w)/Kt ~ 2.66 A
        self.assertTrue(2.3 < self.m["iq_steady_a"] < 3.0)
        self.assertLessEqual(self.m["iq_max_a"], 6.1)  # current limit

    def test_angle_offset_wastes_current(self):
        off = foc_metrics(simulate_foc(angle_offset_deg=15.0))
        self.assertLess(off["id_steady_a"], -0.3)       # parasitic id
        self.assertGreater(off["id_rms_a"], self.m["id_rms_a"] + 0.2)


if __name__ == "__main__":
    unittest.main()
