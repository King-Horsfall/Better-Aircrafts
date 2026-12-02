import unittest
from dataclasses import replace
import numpy as np
from programmable_v5 import Model, DT,N,MODES,simulate,wind_scenario,run_suite

class TestModel(unittest.TestCase):
    def test_shape_and_finite(self):
        w=wind_scenario(9100,'unseen')
        self.assertEqual(w.shape,(N,2))
        self.assertTrue(np.isfinite(w).all())

    def test_deterministic_winds(self):
        self.assertTrue(np.array_equal(wind_scenario(9100,'unseen'),wind_scenario(9100,'unseen')))

    def test_zero_wind_zero_acceleration(self):
        zero=np.zeros((N,2))
        for m in MODES:
            v=simulate(zero,m)
            self.assertAlmostEqual(v['mean_rms_cabin_ms2'],0.,places=9)
            self.assertAlmostEqual(v['max_cabin_travel_m'],0.,places=9)

    def test_deterministic_response(self):
        w=wind_scenario(9101,'unseen')
        self.assertEqual(simulate(w,'coordinated_variable'),simulate(w,'coordinated_variable'))

    def test_nonnegative_metrics(self):
        w=wind_scenario(9102,'stress')
        for m in MODES:
            r=simulate(w,m)
            for key in ('mean_rms_cabin_ms2','max_cabin_travel_m','peak_stop_force_N',
                        'material_positive_modulation_work_J','material_damping_dissipation_J'):
                self.assertGreaterEqual(r[key],0.)

    def test_rigid_no_cabin_travel(self):
        r=simulate(wind_scenario(9103,'unseen'),'rigid_reference')
        self.assertEqual(r['max_cabin_travel_m'],0.)
        self.assertEqual(r['cabin_stop_engagements'],0)

    def test_delayed_and_failed_distinct(self):
        w=wind_scenario(9104,'unseen')
        baseline=simulate(w,'coordinated_variable')
        delayed=simulate(w,'coordinated_variable',replace(Model(),extra_delay_s=.2))
        failed=simulate(w,'coordinated_variable',replace(Model(),fail_active_at_s=10.))
        self.assertNotEqual(baseline['mean_rms_cabin_ms2'],delayed['mean_rms_cabin_ms2'])
        self.assertNotEqual(baseline['mean_rms_cabin_ms2'],failed['mean_rms_cabin_ms2'])

    def test_local_panels_differ(self):
        w=wind_scenario(9105,'unseen')
        r,tr=simulate(w,'coordinated_variable',trace=True)
        self.assertTrue(any(abs(a-b)>1. for a,b in zip(tr['k_left_Npm'],tr['k_right_Npm'])))

    def test_invalid_wind_rejected(self):
        with self.assertRaises(ValueError):simulate(np.zeros((3,2)),'fixed_active')
        with self.assertRaises(ValueError):simulate(np.full((N,2),np.nan),'fixed_active')

    def test_batch_solver_matches_reference(self):
        from batch_v5 import batch_simulate
        winds=np.stack([wind_scenario(9100,'unseen'),wind_scenario(9101,'unseen')])
        for mode in MODES:
            batch=batch_simulate(winds,mode)
            for wind,b in zip(winds,batch):
                single=simulate(wind,mode)
                for field in ('mean_rms_cabin_ms2','peak_cabin_ms2',
                              'max_cabin_travel_m','max_panel_deflection_m',
                              'material_positive_modulation_work_J'):
                    self.assertAlmostEqual(float(b[field]),float(single[field]),delta=1e-5)

    def test_challenging_material_has_finite_response(self):
        candidate=replace(Model(),variable_k_rest_Npm=3e6,variable_zeta_max=1.2)
        result=simulate(wind_scenario(9201,'unseen'),'coordinated_variable',candidate)
        self.assertTrue(np.isfinite(result['mean_rms_cabin_ms2']))
        self.assertLess(result['mean_rms_cabin_ms2'],100.)

    def test_suite_count(self):
        rows=run_suite('unseen',2)
        self.assertEqual(len(rows),2*len(MODES))

if __name__=='__main__':unittest.main()
