"""振り子の解析解、ログ同定、電流遅れと停止後の慣性を確認する。"""

import math
import unittest

from swing_model import (AMPLITUDE, MODES, TRAVEL_LIMIT, Plant, braking_current,
                         feedforward, identify, metrics, simulate, trajectory)


class SwingModelTest(unittest.TestCase):
    def test_reference_and_terms(self):
        p = Plant()
        x, v, a = trajectory(0.5)
        self.assertAlmostEqual(x, math.pi/4)
        self.assertAlmostEqual(v, 0)
        self.assertAlmostEqual(a, -math.pi**3/4)
        self.assertEqual(feedforward(p, (x, v, a), "PD"), 0)
        g = p.gravity * math.sin(x) / p.kt
        self.assertAlmostEqual(feedforward(p, (x, v, a), "gravity"), g)
        self.assertAlmostEqual(feedforward(p, (x, v, a), "full"), g + p.inertia*a/p.kt)
        self.assertAlmostEqual(feedforward(p, trajectory(0), "full"),
                               p.damping * math.pi**2 / (4 * p.kt))

    def test_delayed_current_and_rotation_in_simulation_only(self):
        old = list(simulate("PD", ki=40000, periods=3, guard=False))
        self.assertTrue(any(abs(r[2]) >= math.tau for r in old))
        self.assertTrue(any(r[2] > AMPLITUDE and r[5] < 0 < r[7] for r in old))
        stopped = list(simulate("PD", ki=40000, periods=3))
        self.assertIsNotNone(metrics(stopped)[-1])
        self.assertLess(max(abs(r[2]) for r in stopped), math.tau)
        self.assertFalse(stopped[-1][-1])
        self.assertEqual(stopped[-1][5:8], (0, 0, 0))

    def test_comparison_and_continuous_braking(self):
        for mode in MODES:
            rows = list(simulate(mode, kd=1.5, periods=3))
            self.assertIsNone(metrics(rows)[-1])
            self.assertLess(max(abs(r[2]) for r in rows), AMPLITUDE)
        # 従来は全補償で約 2.54 秒後に停止した合成負荷。
        rows = list(simulate("full", periods=10))
        self.assertTrue(all(r[-1] for r in rows))
        for i in range(0, len(rows), 2000):
            cycle = rows[i:i+2000]
            self.assertLess(min(r[2] for r in cycle), 0)
            self.assertGreater(max(r[2] for r in cycle), 0)
            self.assertLess(max(abs(r[2]) for r in cycle), AMPLITUDE)
        self.assertEqual(sum(a[4]*b[4] < 0 for a, b in zip(rows, rows[1:])), 20)
        # 重力だけのモデルは慣性の補正なし。目標を超えても水平までは通電を続ける。
        rows = list(simulate("gravity", periods=1))
        self.assertTrue(any(AMPLITUDE < abs(r[2]) < TRAVEL_LIMIT and r[-1] for r in rows))

    def test_energy_braking_opposes_motion_at_both_endpoints(self):
        for sign in [-1, 1]:
            p = Plant()
            x = sign*AMPLITUDE
            v = sign*2.0
            brake = braking_current(p, x, v)
            self.assertLess(v*brake, 0)
            self.assertEqual(braking_current(p, x, 0), 0)
            self.assertEqual(braking_current(p, x, -v), -brake)
            self.assertAlmostEqual(braking_current(p, x, v/2), brake/4)
            self.assertLess(abs(braking_current(p, 0, v)), abs(brake))
            self.assertAlmostEqual(braking_current(p, x*1.01, v), brake)

    def test_identify_from_measured_current_and_continuous_angle(self):
        try:
            import numpy  # noqa: F401
        except ImportError:
            self.skipTest("ログ同定には NumPy が必要")
        p = Plant()
        logs = []
        for period in (2, 4):
            rows = []
            for i in range(100):
                ref = trajectory((i+0.5)*period/100, period=period)
                rows.append(dict(end_ms=(i+1)*10*period, n=20*period,
                                 pos_mdeg=round(math.degrees(ref[0])*1000),
                                 iq_mA=round(1000*feedforward(p, ref, "full"))))
            logs.append(rows)
        coeffs, condition, rms = identify(logs)
        for got, expected in zip(coeffs, (p.inertia, p.damping, p.gravity)):
            self.assertAlmostEqual(got, expected/p.kt, delta=0.00005)
        self.assertLess(condition, 5)
        self.assertLess(rms, 0.0001)
        with self.assertRaises(ValueError):
            identify(logs[:1])
        logs[0][0]["n"] -= 1
        with self.assertRaises(ValueError):
            identify(logs)


if __name__ == "__main__":
    unittest.main()
