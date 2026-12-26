"""振り子 1 周期の合成 UART ログで比較指標を確認する。"""

import math
import unittest

from swing_log import HEADER, read_log, summarize


def simulated(start=0, delay=12, width=20):
    yield "PSC-MCU> foc_swing_log"
    yield HEADER
    for i in range(100):
        phase = math.tau * (i+start) / 100
        ref = round(200 * math.sin(phase))
        iq = round(100 * math.sin(phase - math.tau * delay / 100))
        values = [(i+1)*width, 2*width, ref+2, ref, 0, iq, abs(ref-iq), 0, 0, 0,
                  int(i < 2), int(i == 2), 225*ref, 90*ref]
        yield ",".join(map(str, values))
    yield "PSC-MCU> "


class SwingLogTest(unittest.TestCase):
    def test_phase_wrap_and_amplitudes(self):
        for start, delay, width in [(0, 12, 20), (85, 12, 20), (46, -5, 40)]:
            result = summarize(read_log(simulated(start, delay, width)))
            self.assertEqual(result["period_ms"], 100*width)
            self.assertEqual(result["samples"], 200*width)
            self.assertEqual(result["ramp_gap_mA"], 2)
            self.assertAlmostEqual(result["iq_lag_ms"], delay*width, delta=0.01)
            self.assertAlmostEqual(result["iq_gain_pct"], 50, delta=0.1)
            self.assertEqual(result["pos_pp_pct"], 40)
            self.assertEqual(result["limit_windows"], 2)
            self.assertEqual(result["scaled_windows"], 1)

    def test_separate_ramp_pi_and_position_lags(self):
        rows = read_log(simulated(start=90))
        for i, row in enumerate(rows):
            x = math.tau * (i+90) / 100
            row.update(target_mA=round(200*math.sin(x + math.tau*0.05)),
                       i_term_q_bp=round(1500*math.sin(x - math.tau*0.25)),
                       pos_mdeg=round(35000*math.sin(x - math.tau*0.11)
                                      + 1000*math.cos(3*x) + 5000),
                       ud_bp=-20, uq_bp=3100)
        result = summarize(rows)
        for key, ms in [("pos_lag_ms", 220), ("ramp_lag_ms", 100),
                        ("target_iq_lag_ms", 340), ("ref_integral_lag_ms", 500)]:
            self.assertAlmostEqual(result[key], ms, delta=0.01)
        self.assertAlmostEqual(result["pos_residual_rms_deg"], math.sqrt(0.5), places=3)
        self.assertEqual(result["ref_integral_opposite"], 48)
        self.assertEqual(result["max_window_bp"], 3120)

    def test_weighted_mae_uses_recorded_errors(self):
        rows = read_log(simulated())
        for row in rows:
            row["mae_q_mA"] = 100
        rows[0].update(n=20, mae_q_mA=200)
        result = summarize(rows)
        self.assertEqual(result["samples"], 3980)
        self.assertAlmostEqual(result["iq_mae_mA"], 400000/3980)

    def test_no_phase_for_constant_feedback(self):
        rows = read_log(simulated())
        for row in rows:
            row["iq_mA"] = -44
        self.assertTrue(math.isnan(summarize(rows)["iq_lag_ms"]))

    def test_full_amplitude_can_exceed_one_side(self):
        rows = read_log(simulated())
        for row in rows:
            row["pos_mdeg"] = row["target_mdeg"] + 8000
        self.assertTrue(math.isnan(summarize(rows)["range_excess_deg"]))
        result = summarize(rows, 45)
        self.assertEqual(result["pos_pp_pct"], 100)
        self.assertEqual(result["pos_min_deg"], -37)
        self.assertEqual(result["pos_max_deg"], 53)
        self.assertEqual(result["range_excess_deg"], 8)
        self.assertEqual(result["pos_mae_deg"], 8)

    def test_continuous_rotation_and_return_are_distinct(self):
        for sign in [-1, 1]:
            rows = read_log(simulated())
            for i, row in enumerate(rows):
                row.update(pos_mdeg=sign*min(i, 90)*4000, target_mA=1, ref_q_mA=1, iq_mA=1)
            rows[0].update(target_mA=-255, ref_q_mA=73, iq_mA=239)
            rows[1].update(target_mA=-348, ref_q_mA=-1, iq_mA=211)
            result = summarize(rows, 45)
            self.assertEqual(result["net_turns"], sign)
            self.assertEqual(result["target_ref_opposite"], 1)
            self.assertEqual(result["ref_iq_opposite"], 1)
            rows[-1]["pos_mdeg"] = 0
            result = summarize(rows, 45)
            self.assertEqual(result["net_turns"], 0)
            self.assertEqual(result["range_excess_deg"], 315)

    def test_reject_incomplete_or_merged_logs(self):
        lines = list(simulated())
        for bad in [lines[:-2], lines*2, lines[:5]+lines[6:],
                    lines[:2]+[lines[2].replace("20,40,", "20,0,")]+lines[3:]]:
            with self.assertRaises(ValueError):
                read_log(bad)


if __name__ == "__main__":
    unittest.main()
