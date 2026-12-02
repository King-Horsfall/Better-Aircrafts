#!/usr/bin/env python3
"""Small unit tests for V4, not verification of aerospace safety."""
import unittest
import numpy as np
from dataclasses import replace
from passive_active_v4 import Model, N, gust_series, simulate, run_suite, MODES, actuator

class TestModel(unittest.TestCase):
    def test_zero_gust(self):
        for mode in MODES:
            out=simulate(np.zeros(N),mode)
            self.assertAlmostEqual(out['rms_cabin_acc_ms2'],0,places=9)
            self.assertEqual(out['cabin_travel_failure'],0)
    def test_repeatable(self):
        self.assertTrue(np.array_equal(gust_series(9000,'unseen'),gust_series(9000,'unseen')))
    def test_finite_outputs(self):
        w=gust_series(1000,'train')
        for mode in MODES:
            result=simulate(w,mode)
            self.assertTrue(all(np.isfinite(v) for v in result.values() if isinstance(v,(int,float))))
    def test_actuator_clamps(self):
        self.assertLessEqual(abs(actuator(0,1e10,.1,1e6,100)),100)
        self.assertLessEqual(abs(actuator(0,1e10,.1,500,1e6)),500*.01+1e-8)
    def test_invalid_input_rejected(self):
        with self.assertRaises(ValueError):simulate(np.zeros(5),'hybrid')
        with self.assertRaises(ValueError):simulate(np.full(N,np.nan),'hybrid')
        with self.assertRaises(ValueError):simulate(np.zeros(N),'unknown')
    def test_suite_outputs(self):
        rows=run_suite('unseen',scenarios=2)
        self.assertEqual(len(rows),8)
        self.assertEqual(set(x['mode'] for x in rows),set(MODES))
    def test_failure_changed_response(self):
        w=gust_series(9000,'unseen')
        a=simulate(w,'hybrid')
        b=simulate(w,'hybrid',replace(Model(),disable_active_at_s=11))
        self.assertNotEqual(a['rms_cabin_acc_ms2'],b['rms_cabin_acc_ms2'])

if __name__=='__main__':unittest.main()
