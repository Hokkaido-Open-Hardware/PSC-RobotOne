#!/usr/bin/env python3
"""motor_ident の UART ログから、固定軸の実効一相 RL モデルを求める。"""

import argparse
import csv
import math
import statistics
from pathlib import Path

HEADER = ("time_us,pwm_hz,vbus_mV,duty_u,duty_v,duty_w,adc_u,adc_v,adc_w,"
          "iu_mA,iv_mA,iw_mA,angle_raw")
EXTENDED_HEADER = HEADER + ",u_step_mV,sum_mA,warning"
STEPS = (14, -14, 27, -27, 41, -41, 54, -54)
UNKNOWN = "推定不能"


def read_log(lines):
    """プロンプトを含む UART ログも受け付ける。複数回の試験を混ぜない。"""
    rows = []
    found = False
    for line in lines:
        line = line.strip()
        if line.startswith("Ident partial"):
            raise ValueError("異常停止の部分 CSV は PI 推定には使用しません")
        if line in (HEADER, EXTENDED_HEADER):
            if found:
                raise ValueError("試験ごとにファイルを分けてください")
            found = line
        elif found and line and line[0].isdigit():
            fields = next(csv.reader([line]))
            if found == EXTENDED_HEADER:
                if len(fields) != 16 or fields[15] not in ("-", "PhaseSum"):
                    raise ValueError("異常停止または不正な CSV 行")
                if fields[15] == "PhaseSum" and fields[3:6] == ["0", "0", "0"]:
                    continue  # PWM を出す前の警告行
                fields = fields[:13]
            row = list(map(int, fields))
            if len(row) != 13 or row[1] not in (5000, 10000, 20000):
                raise ValueError("CSV 列または周波数が不正")
            if row[0] < 0 or not 1 <= row[2] <= 60000 or (
                rows and (row[0] <= rows[-1][0] or row[2] != rows[0][2])
            ):
                raise ValueError("時刻または電源電圧が不正")
            if not 0 <= row[12] < 4096 or not all(16 < x < 4079 for x in row[6:9]):
                raise ValueError("角度または ADC が範囲外")
            if rows and abs((row[12] - rows[0][12] + 2048) % 4096 - 2048) > 8:
                raise ValueError("試験中に軸が移動")
            rows.append(row)
    if not rows:
        raise ValueError("motor_ident CSV がありません")
    return rows


def alpha(row):
    # DRV8316 Rev. B §8.3.11.2 の三相補正後、Clarke の α 軸に射影。
    u, v, w = row[9:12]
    a = 0.995832*u - 0.028199*v - 0.014988*w
    b = 0.037737*u + 1.007723*v - 0.033757*w
    c = 0.009226*u + 0.029805*v + 1.003268*w
    return (2*a - b - c) / 3


def dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def fit_tau(traces, tau):
    # 切替直後の実際の電圧印加時刻は不明。区間ごとに最初の値を自由変数とし、
    # y_on = I∞ + B exp(-t/τ)、y_off = C exp(-t/τ) を最小二乗で当てはめる。
    steady = []
    error = 0.0
    for on, off in traces:
        for rising, segment in ((True, on), (False, off)):
            t, y = zip(*segment)
            x = [math.exp(-(ti-t[0])/tau) for ti in t]
            xx = dot(x, x)
            xy = dot(x, y)
            level = 0.0
            if rising:
                level = (sum(y) - sum(x)*xy/xx) / (len(y) - sum(x)**2/xx)
                steady.append(level)
            coef = (xy - level*sum(x))/xx
            error += sum((yi - level - coef*xi)**2 for xi, yi in zip(x, y))
    return error, tau, steady


def fit_deadband(steady):
    # 1/4 タイマーカウント刻みで不感帯を探索。正負共通の傾きを推定。
    def candidate(dead):
        d = [max(0, abs(step) - dead) for step in STEPS]
        slope = dot(d, steady)/dot(d, d)
        residual = sum((slope*x-y)**2 for x, y in zip(d, steady))
        return residual, dead, slope
    return min(candidate(k/4) for k in range(41*4+1))


def estimate(rows, hz):
    result = {}
    data = [r for r in rows if r[1] == hz]
    dt = 250 if hz == 20000 else 400
    count = 2000 // dt
    size = 3 + 2*count
    if len(data) != size*len(STEPS):
        return result
    traces, noise, phase_peaks = [], [[], [], []], []
    for index, step in enumerate(STEPS):
        part = data[index*size:(index+1)*size]
        if index and part[0][0] - data[index*size-1][0] < 50000:
            return {}
        for i, row in enumerate(part):
            delta = step if 3 <= i < 3+count else 0
            if row[3:6] != [2700+delta, 2700, 2700]:
                return {}
            if i and abs(row[0] - part[i-1][0] - dt) > dt/4:
                return {}
        pre = part[:3]
        sign = 1 if step > 0 else -1
        peaks = []
        for phase, samples in enumerate(noise):
            values = [r[9+phase] for r in pre]
            base = statistics.mean(values)
            samples.extend(v-base for v in values)
            peaks.append(sign*(statistics.mean(r[9+phase] for r in part[count+1:count+3])-base))
        phase_peaks.append(peaks)
        base = statistics.mean(map(alpha, pre))
        series = [(row[0], sign*(alpha(row)-base)) for row in part[3:]]
        traces.append((series[:count], series[count:]))
    # 各パルスの基線平均を引いたため、分母は (3-1) × 8。
    sigma = [math.sqrt(dot(b, b)/(2*len(STEPS))) for b in noise]
    result["noise_mA"] = sigma
    # 150 mV/A、3.3 V、12 bit の量子化雑音相当を下限とする。
    floor = max(1.55, *sigma)
    peaks = [statistics.mean(y for _, y in on[-2:]) for on, _ in traces]
    result["responses_mA"] = peaks
    if min(peaks[-2:]) < 5*floor:
        return result
    for u, v, w in phase_peaks[-2:]:
        if u <= 0 or v >= 0 or w >= 0 or max(abs(v+u/2), abs(w+u/2)) > max(3*floor, u/4):
            return result
    result["asym_mA"] = peaks[-2] - peaks[-1]
    if abs(result["asym_mA"]) > max(4*floor, 0.4*max(peaks)):
        return result
    # 少なくとも各極性で異なる 2 段に応答し、電圧に対する傾きが見えること。
    if min(peaks[-4:]) < 3*floor or min(peaks[i+2]-peaks[i] for i in (4, 5)) < 2*floor:
        return result
    fits = [fit_tau(traces, 20 * 100**(k/120)) for k in range(121)]
    error, tau_us, steady = min(fits)
    if tau_us <= 20 or tau_us >= 2000 or (
        min(fits[0][0], fits[-1][0]) - error < 9*floor**2
    ):
        return result
    rms = math.sqrt(error / (len(STEPS)*(2*count-3)))
    if rms > max(2*floor, max(peaks)*0.10):
        return result
    residual, dead, slope = fit_deadband(steady)
    if slope <= 0 or dead >= 41 or math.sqrt(residual/6) > max(2*floor, max(steady)*0.10):
        return result
    # V_U-N = (2/3) Vbus Δcompare / 5400。mV/mA = Ω。
    bus = data[0][2]
    resistance = (2/3)*bus / (5400*slope)
    inductance = resistance*tau_us*1e-6
    result.update(R_ohm=resistance, L_mH=inductance*1000, tau_us=tau_us,
                  dead_pct=dead/54, dead_ns=dead*1e9/(5400*hz))
    # 並列 PI、仮の帯域 20 Hz。V/A から firmware の bp/A に換算。
    scale = math.tau * 20 * 10000 / (bus/1000)
    kp, ki = round(scale*inductance), round(scale*resistance)
    if 1 <= kp <= 10000 and 1 <= ki <= 1000000:
        result["pi"] = (kp, ki)
    return result


def report(hz, result):
    def display(name):
        value = result.get(name)
        if value is None:
            return UNKNOWN
        if isinstance(value, list):
            return "[" + ", ".join(f"{x:.2f}" for x in value) + "]"
        return f"{value:.4g}"

    print(f"{hz//1000} kHz")
    for key in ("noise_mA", "responses_mA", "asym_mA", "R_ohm", "L_mH",
                "tau_us", "dead_pct", "dead_ns"):
        print(f"  {key:14} {display(key)}")
    pi = result.get("pi")
    print("  PI 初期候補    " + (f"current_pi {pi[0]} {pi[1]}" if pi else UNKNOWN))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    args = parser.parse_args()
    try:
        with args.log.open(encoding="utf-8-sig") as stream:
            rows = read_log(stream)
    except (OSError, ValueError, csv.Error) as exc:
        parser.exit(1, f"{UNKNOWN} ({exc})\n")
    for hz in (5000, 10000, 20000):
        report(hz, estimate(rows, hz))


if __name__ == "__main__":
    main()
