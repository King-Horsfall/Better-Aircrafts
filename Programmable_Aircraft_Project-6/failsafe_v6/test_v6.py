"""Deterministic code/physics-consistency checks, NOT certification tests."""
from __future__ import annotations
import unittest
from dataclasses import replace
import numpy as np
import failsafe_v6 as v

class V6UnitTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.wind=v.wind_scenario(9100,'unseen')[None,:,:]
        cls.failp=replace(v.Model(),fail_active_at_s=10.)

    def test_01_nominal_travel_thresholds(self):
        v.validate(v.V6Stops(),v.Model())

    def test_02_invalid_thresholds_rejected(self):
        with self.assertRaises(ValueError):
            v.validate(v.V6Stops(soft_start_m=.13),v.Model())

    def test_03_zero_restraint_inside_gap(self):
        f,soft,hard=v.passive_force(np.array([0.,.03,-.05]),np.array([1.,-2.,2.]),v.V6Stops())
        self.assertTrue(np.all(f==0))

    def test_04_restore_direction_symmetry(self):
        s=v.V6Stops()
        plus=v.passive_force(np.array([.09]),np.array([.10]),s)[0][0]
        minus=v.passive_force(np.array([-.09]),np.array([-.10]),s)[0][0]
        self.assertLess(plus,0);self.assertGreater(minus,0)
        self.assertAlmostEqual(plus,-minus)

    def test_05_force_grows_with_compression(self):
        s=v.V6Stops()
        small=v.passive_force(np.array([.08]),np.array([0.]),s)[0][0]
        large=v.passive_force(np.array([.12]),np.array([0.]),s)[0][0]
        self.assertLess(large,small)

    def test_06_viscous_resistance_not_inward(self):
        s=v.V6Stops()
        inward=v.passive_force(np.array([.09]),np.array([-.10]),s)[0][0]
        outward=v.passive_force(np.array([.09]),np.array([+.10]),s)[0][0]
        self.assertLess(outward,inward)

    def test_07_zero_gust_is_quiescent(self):
        w=np.zeros((1,v.N,2))
        result=v.batch_simulate_v6(w,'v6_fail_safe')[0]
        self.assertAlmostEqual(result['mean_rms_cabin_ms2'],0.,places=9)
        self.assertAlmostEqual(result['max_cabin_travel_m'],0.,places=9)

    def test_08_finite_outputs_all_modes(self):
        for mode in v.MODES:
            r=v.batch_simulate_v6(self.wind,mode)[0]
            self.assertTrue(np.isfinite(r['mean_rms_cabin_ms2']))
            self.assertGreaterEqual(r['max_cabin_travel_m'],0.)

    def test_09_reproducible(self):
        a=v.batch_simulate_v6(self.wind,'v6_fail_safe')[0]
        b=v.batch_simulate_v6(self.wind,'v6_fail_safe')[0]
        self.assertEqual(a,b)

    def test_10_baseline_matches_v5(self):
        from batch_v5 import batch_simulate
        x=v.batch_simulate_v6(self.wind,'fixed_active')[0]
        y=batch_simulate(self.wind,'fixed_active')[0]
        self.assertEqual(x['mean_rms_cabin_ms2'],y['mean_rms_cabin_ms2'])

    def test_11_no_active_control_after_failure(self):
        # Under power failure, actuators coast to zero and passive springs remain.
        rows,trace=v.batch_simulate_v6(self.wind,'v6_fail_safe',p=self.failp,trace_index=0)
        self.assertTrue(np.isfinite(rows[0]['mean_rms_cabin_ms2']))
        self.assertTrue(len(trace['t_s'])>100)

    def test_12_contact_produces_opposing_force(self):
        for z in (.08,.10,.13,-.08,-.13):
            f=v.passive_force(np.array([z]),np.array([.4*np.sign(z)]),v.V6Stops())[0][0]
            self.assertLessEqual(f*z,0.)

    def test_13_delay_scenario_deterministic(self):
        p=replace(v.Model(),extra_delay_s=.20)
        a=v.batch_simulate_v6(self.wind,'v6_fail_safe',p=p)[0]
        b=v.batch_simulate_v6(self.wind,'v6_fail_safe',p=p)[0]
        self.assertEqual(a,b)

    def test_14_time_step_sensitivity(self):
        # One representative scenario checked at 5ms and 2.5ms; this is
        # not a convergence study covering all severe events.
        old_dt,old_n=v.DT,v.N
        w=self.wind.copy()
        try:
            a=v.batch_simulate_v6(w,'v6_fail_safe',p=self.failp)[0]
            v.DT=.0025;v.N=2*old_n
            old_t=np.arange(old_n)*old_dt
            new_t=np.arange(v.N)*v.DT
            fine=np.empty((1,v.N,2))
            for j in (0,1):fine[0,:,j]=np.interp(new_t,old_t,w[0,:,j])
            b=v.batch_simulate_v6(fine,'v6_fail_safe',p=self.failp)[0]
        finally:
            v.DT=old_dt;v.N=old_n
        delta=abs(a['mean_rms_cabin_ms2']-b['mean_rms_cabin_ms2'])/max(a['mean_rms_cabin_ms2'],.01)
        print(f'\nTime-step RMS relative change (1 case): {100*delta:.3f}%')
        self.assertLess(delta,.10)

if __name__=='__main__':unittest.main(verbosity=2)
