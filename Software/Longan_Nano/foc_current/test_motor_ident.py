"""motor_ident と同じ順序・時刻・単位の合成ログで推定を検査する。"""

import math
import random
import unittest

from motor_ident import HEADER, STEPS, estimate, read_log


def simulated(hz, resistance=0.8, tau=600, dead=8, scale_neg=1.0, noise=0.2):
    rng = random.Random(87)
    dt = 250 if hz == 20000 else 400
    count = 2000 // dt
    t = 5000
    yield "PSC-MCU> motor_ident"
    yield HEADER
    for command in STEPS:
        current = 0.0
        for i in range(3 + count * 2):
            d = command if 3 <= i < 3+count else 0
            target = math.copysign(max(0, abs(d)-dead), d) * (2/3)*9000/5400 / resistance
            if d < 0:
                target *= scale_neg
            current = target + (current-target)*math.exp(-dt/tau)
            ma = [round(x + rng.gauss(0, noise)) for x in (current, -current/2, -current/2)]
            adc = [2048+round(x/5.37) for x in ma]
            yield ",".join(map(str, [t, hz, 9000, 2700+d, 2700, 2700, *adc, *ma, 4095]))
            t += dt
        t += 55000
    yield "PSC-MCU> "


class IdentificationTest(unittest.TestCase):
    def test_known_models_and_pi_units(self):
        for hz in (5000, 10000, 20000):
            for r, tau, dead in [(0.8, 600, 8), (0.5, 380, 16), (1.0, 800, 0)]:
                model = estimate(read_log(simulated(hz, r, tau, dead)), hz)
                self.assertAlmostEqual(model["R_ohm"], r, delta=r*0.08)
                self.assertAlmostEqual(model["tau_us"], tau, delta=tau*0.08)
                self.assertAlmostEqual(model["L_mH"], r*tau/1000, delta=r*tau/10000)
                self.assertAlmostEqual(model["dead_pct"], dead/54, delta=0.035)
                kp, ki = model["pi"]
                self.assertAlmostEqual(kp, math.tau*20*r*tau*0.01/9, delta=10)
                self.assertAlmostEqual(ki, math.tau*20*r*10000/9, delta=12000)

    def test_quantized_adc_at_150_mv_per_amp(self):
        for hz in (5000, 10000, 20000):
            rows = read_log(simulated(hz, 0.5, 600, 8, noise=0.85))
            for row in rows:
                row[9:12] = [round((v-2048)*3300000/(4095*150)) for v in row[6:9]]
            model = estimate(rows, hz)
            self.assertAlmostEqual(model["R_ohm"], 0.5, delta=0.05)
            self.assertAlmostEqual(model["tau_us"], 600, delta=60)
            self.assertAlmostEqual(model["dead_pct"], 8/54, delta=0.035)

    def test_asymmetry_and_noise(self):
        rows = read_log(simulated(10000, scale_neg=0.65, noise=2))
        model = estimate(rows, 10000)
        self.assertGreater(model["asym_mA"], 15)
        self.assertTrue(all(0.5 < n < 4 for n in model["noise_mA"]))

    def test_reject_unresolved_dynamics_weak_signal_and_incomplete_data(self):
        for options in (dict(dead=55), dict(noise=20), dict(tau=10),
                        dict(tau=5000), dict(scale_neg=-1), dict(scale_neg=0.2)):
            rows = read_log(simulated(5000, **options))
            self.assertNotIn("pi", estimate(rows, 5000), options)
        rows = read_log(simulated(20000))
        self.assertEqual(estimate(rows[:-1], 20000), {})
        rows[4][3] = 2700
        self.assertEqual(estimate(rows, 20000), {})

    def test_reject_merged_runs_movement_and_bad_time(self):
        lines = list(simulated(10000))
        for entry in [HEADER, lines[2], lines[-2].replace("4095", "32")]:
            with self.assertRaises(ValueError):
                read_log(lines[:-2] + [entry])


if __name__ == "__main__":
    unittest.main()
