"""Regression checks of toy simulator integrity, not aerospace safety tests."""
import unittest
import numpy as np
from coupled_aircraft_v3 import simulate, Parameters, v2_disturbance, MODES

class TestToyModel(unittest.TestCase):
    def test_zero_disturbance_zero_response(self):
        for mode in MODES:
            r=simulate(np.zeros(100),mode)
            self.assertLess(r['rms_cabin_acc_ms2'],1e-12)
            self.assertEqual(r['maximum_relative_travel_m'],0)
    def test_rigid_response_identical_to_gust(self):
        a=v2_disturbance(1000)
        r,tr=simulate(a,'baseline_rigid',return_trace=True)
        np.testing.assert_allclose(tr['cabin_acc_ms2'],a,rtol=0,atol=0)
    def test_morph_only_cabin_rigidly_attached_to_frame(self):
        a=v2_disturbance(1001)
        r,tr=simulate(a,'morph_only',return_trace=True)
        np.testing.assert_allclose(tr['cabin_acc_ms2'],tr['frame_acc_ms2'])
        self.assertEqual(r['maximum_relative_travel_m'],0)
    def test_actuator_bounds(self):
        a=v2_disturbance(1002,scale=2)
        p=Parameters()
        r,tr=simulate(a,'coordinated',return_trace=True)
        self.assertLessEqual(max(abs(tr['morph_equiv_ms2'])),p.morph_cap+1e-10)
        self.assertLessEqual(max(abs(tr['suspension_u_ms2'])),p.suspension_accel_cap+1e-10)
    def test_no_anticipation(self):
        a=np.zeros(120); a[60:]=2.5
        r,tr=simulate(a,'morph_only',return_trace=True)
        self.assertTrue(np.all(tr['morph_equiv_ms2'][:61]==0))
    def test_repeatable(self):
        a=v2_disturbance(1003)
        self.assertEqual(simulate(a,'coordinated'),simulate(a,'coordinated'))

if __name__=='__main__':unittest.main()
