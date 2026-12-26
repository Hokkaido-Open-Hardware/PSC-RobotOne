#!/usr/bin/env python3
"""foc_swing_log の UART ログを 1 ファイル 1 周期として比較する。"""

import argparse
import cmath
import csv
import math
import sys
from pathlib import Path

HEADER = ("end_ms,n,target_mA,ref_q_mA,id_mA,iq_mA,mae_q_mA,ud_bp,uq_bp,"
          "i_term_q_bp,at_limit,pwm_scaled,target_mdeg,pos_mdeg")
WINDOWS = 100


def read_log(lines):
    rows = []
    columns = HEADER.split(",")
    found = False
    for line in lines:
        line = line.strip()
        if line == HEADER:
            if found:
                raise ValueError("1 周期ごとにファイルを分けてください")
            found = True
        elif found and line and line[0].isdigit():
            row = dict(zip(columns, map(int, line.split(",")), strict=True))
            width = rows[0]["end_ms"] if rows else row["end_ms"]
            if width <= 0 or row["end_ms"] != width * (len(rows)+1):
                raise ValueError("区間時刻に欠落または重複があります")
            if row["n"] <= 0:
                raise ValueError("有効サンプルのない区間があります")
            rows.append(row)
    if len(rows) != WINDOWS:
        raise ValueError("foc_swing_log のヘッダーと 100 区間が必要です")
    return rows


def fundamental(values):
    # 区間は等時間。コマンドを送った位相に依存しないよう応答と指令の位相差を使う。
    return sum(x * cmath.exp(-1j*math.tau*k/WINDOWS) for k, x in enumerate(values))


def lag_ms(command, response, period):
    if abs(command) <= 1e-9 or abs(response) <= 1e-9:
        return math.nan
    return cmath.phase(command / response) * period / math.tau


def summarize(rows, amplitude_deg=None):
    period = rows[-1]["end_ms"]
    samples = sum(r["n"] for r in rows)
    target = fundamental([r["target_mA"] for r in rows])
    ref = fundamental([r["ref_q_mA"] for r in rows])
    iq = fundamental([r["iq_mA"] for r in rows])
    integral = fundamental([r["i_term_q_bp"] for r in rows])

    targets = [r["target_mdeg"] for r in rows]
    positions = [r["pos_mdeg"] for r in rows]
    pos = fundamental(positions)
    # DC と基本波を除いた位置波形の RMS。高調波や周期内の振れの変化を含む。
    mean = sum(positions) / WINDOWS
    variance = sum((x-mean)**2 for x in positions) / WINDOWS
    residual = math.sqrt(max(0, variance - 2*(abs(pos)/WINDOWS)**2))
    goal = max(targets) - min(targets)
    low, high = min(positions), max(positions)
    position = high - low
    # 区間平均の目標ピークは指令振幅より小さくなり得る。指定値だけを境界に使う。
    excess = math.nan
    if amplitude_deg is not None:
        excess = max(0, max(-low, high) - 1000*amplitude_deg) / 1000
    return {
        "period_ms": period,
        "samples": samples,
        "ramp_gap_mA": sum(abs(r["target_mA"]-r["ref_q_mA"]) for r in rows) / WINDOWS,
        "iq_mae_mA": sum(r["n"] * r["mae_q_mA"] for r in rows) / samples,
        "iq_lag_ms": lag_ms(ref, iq, period),
        "ref_amp_mA": 2 * abs(ref) / WINDOWS,
        "iq_amp_mA": 2 * abs(iq) / WINDOWS,
        "iq_gain_pct": 100 * abs(iq) / abs(ref) if abs(ref) > 1e-9 else math.nan,
        "target_pp_deg": goal / 1000,
        "pos_pp_deg": position / 1000,
        "pos_pp_pct": 100 * position / goal if goal else math.nan,
        "pos_min_deg": low / 1000,
        "pos_max_deg": high / 1000,
        "range_excess_deg": excess,
        "pos_mae_deg": sum(abs(t-p) for t, p in zip(targets, positions)) / (1000*WINDOWS),
        "net_turns": (positions[-1] - positions[0]) / 360000,
        "target_ref_opposite": sum(r["target_mA"] * r["ref_q_mA"] < 0 for r in rows),
        "ref_iq_opposite": sum(r["ref_q_mA"] * r["iq_mA"] < 0 for r in rows),
        "limit_windows": sum(r["at_limit"] for r in rows),
        "scaled_windows": sum(r["pwm_scaled"] for r in rows),
        "pos_lag_ms": lag_ms(fundamental(targets), pos, period),
        "pos_residual_rms_deg": residual / 1000,
        "ramp_lag_ms": lag_ms(target, ref, period),
        "target_iq_lag_ms": lag_ms(target, iq, period),
        "ref_integral_lag_ms": lag_ms(ref, integral, period),
        "ref_integral_opposite": sum(r["ref_q_mA"] * r["i_term_q_bp"] < 0 for r in rows),
        "max_window_bp": max(abs(r["ud_bp"]) + abs(r["uq_bp"]) for r in rows),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--amplitude-deg", type=int, help="foc_swing で指定した片振幅（度）")
    parser.add_argument("logs", nargs="+", type=Path)
    args = parser.parse_args()
    if args.amplitude_deg is not None and not 1 <= args.amplitude_deg <= 180:
        parser.error("振幅は foc_swing と同じ 1～180 度で指定してください")
    writer = csv.writer(sys.stdout, lineterminator="\n")
    for i, path in enumerate(args.logs):
        try:
            with path.open(encoding="utf-8-sig") as stream:
                result = summarize(read_log(stream), args.amplitude_deg)
        except (OSError, ValueError) as exc:
            parser.exit(1, f"{path}: {exc}\n")
        if i == 0:
            writer.writerow(["log", *result])
        writer.writerow([path, *(round(x, 3) for x in result.values())])


if __name__ == "__main__":
    main()
