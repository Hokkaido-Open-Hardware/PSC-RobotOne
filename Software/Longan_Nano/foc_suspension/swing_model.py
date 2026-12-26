#!/usr/bin/env python3
"""振り子と q 軸電流ループの閉ループ計算。既定の負荷は仮想例で実機の同定値ではない。"""

import argparse
import math
from dataclasses import dataclass
from pathlib import Path

DT = 1 / 2000
AMPLITUDE = math.pi / 4
TRAVEL_LIMIT = math.pi / 2
PERIOD = 2
MODES = ("PD", "gravity", "full")


@dataclass(frozen=True)
class Plant:
    inertia: float = 0.0005       # kg m²
    damping: float = 0.00015      # N m s/rad
    gravity: float = 0.045        # m g r [N m]
    kt: float = 0.075             # N m/A, peak Iq
    resistance: float = 10.8      # Ω
    inductance: float = 0.0054    # H
    ke: float = 0.05              # V s/rad, 相電圧ピーク


def trajectory(t, amplitude=AMPLITUDE, period=PERIOD):
    omega = math.tau / period
    theta = amplitude * math.sin(omega*t)
    return theta, amplitude * omega * math.cos(omega*t), -omega**2 * theta


def feedforward(model, ref, mode):
    theta, speed, accel = ref
    if mode == "PD":
        return 0.0
    torque = model.gravity * math.sin(theta)
    if mode == "full":
        torque += model.inertia * accel + model.damping * speed
    return torque / model.kt


def simulate(mode, *, plant=Plant(), kp=12, kd=0.4, ki=20000, periods=10, guard=True):
    """時刻、目標角、実角、目標速度、実速度、外側指令、ランプ後、Iq、積分、駆動状態。SI 単位。"""
    theta = speed = iq = integral = 0.0
    command = ramp = velocity = position = prev = 0
    active = True
    # 12 V、Kp=1000 bp/A。d 軸、PWM リプル、デッドタイムは省略。
    decay = math.exp(-DT * plant.resistance / plant.inductance)
    kp_rad, kd_rad = math.degrees(kp)/1000, math.degrees(kd)/1000
    for tick in range(periods * PERIOD * 2000):
        t = tick * DT
        if tick % 2 == 0:
            goal, rate, accel = trajectory(t)
            raw = round(-theta * 4096 / math.tau) % 4096
            travel = -((raw-prev+2048) % 4096 - 2048)
            prev = raw
            position += travel
            velocity = math.trunc((15*velocity + 1000*travel)/16)
            x = position * math.tau / 4096
            v = velocity * math.tau / 4096
            if guard and active and abs(x) > TRAVEL_LIMIT:
                active = False
                command = ramp = integral = 0
            if active:
                ff = feedforward(plant, (goal, rate, accel), mode)
                error_v = (rate if mode != "PD" else 0) - v
                brake = braking_current(plant, x, v) if mode == "full" else 0.0
                command = round(1000 * (ff + kp_rad*(goal-x) + kd_rad*error_v + brake))
                command = max(-10000, min(10000, command))
            yield t, goal, theta, rate, speed, command/1000, ramp/1000, iq, integral, active

        if active:
            ramp += (command > ramp) - (command < ramp)
            error = (ramp - round(iq*1000))/1000
            delta = ki * error * DT
            candidate = integral + delta
            u = 1000*error + candidate
            if abs(candidate) <= 5000 and (abs(u) <= 5000 or u*delta <= 0):
                integral = candidate
            volts = max(-5000, min(5000, round(u))) * 12/10000
            steady = (volts - plant.ke*speed) / plant.resistance
            iq = steady + (iq-steady)*decay
        else:
            iq = 0.0  # 出力遮断後は惰走
        torque = plant.kt*iq - plant.damping*speed - plant.gravity*math.sin(theta)
        speed += DT * torque / plant.inertia
        theta += DT * speed


def braking_current(plant, x, v, amplitude=AMPLITUDE):
    """推定運動エネルギーを、端点でも有限な制動角幅で割る。"""
    width = (amplitude + max(0, amplitude - abs(x))) / 10
    return -plant.inertia * v * abs(v) / (2 * plant.kt * width)


def metrics(rows):
    angles = [r[2] for r in rows]
    return (math.degrees(min(angles)), math.degrees(max(angles)),
            math.degrees(sum(abs(r[1]-r[2]) for r in rows)/len(rows)),
            next((r[0] for r in rows if not r[-1]), None))


def identify(logs):
    """Iq = a θ'' + b θ' + c sinθ。両端で w=w'=0 として微分を重み側に移す。"""
    import numpy as np

    if len({rows[-1]["end_ms"] for rows in logs}) < 2:
        raise ValueError("慣性と重力を区別するため、周期の異なるログが必要です")
    design, measured = [], []
    for rows in logs:
        dt = rows[0]["end_ms"]/1000
        if any(r["n"] != 2*rows[0]["end_ms"] for r in rows):
            raise ValueError("2 kHz の更新に欠落のないログを使用してください")
        x = np.radians([r["pos_mdeg"]/1000 for r in rows])
        iq = np.array([r["iq_mA"]/1000 for r in rows])
        width = len(rows)//2
        omega = math.tau / (width*dt)
        phase = (np.arange(width)+0.5)*dt*omega
        w = (1-np.cos(phase))**2
        dw = omega*(2*np.sin(phase)-np.sin(2*phase))
        ddw = 2*omega**2*(np.cos(phase)-np.cos(2*phase))
        for start in range(0, len(rows)-width+1, 5):
            window = slice(start, start+width)
            theta = x[window]
            design.append([ddw @ theta, -dw @ theta, w @ np.sin(theta)])
            measured.append(w @ iq[window])
    scale = np.linalg.norm(design, axis=0)
    if min(scale) == 0:
        raise ValueError("励振不足")
    result, _, rank, singular = np.linalg.lstsq(design/scale, measured, rcond=None)
    coef = result/scale
    if rank < 3 or min(coef) < 0:
        raise ValueError("同定不能。励振、符号とモデルの妥当性を確認してください")
    residual = (design @ coef - measured)/w.sum()
    return coef, singular[0]/singular[-1], np.sqrt(np.mean(residual**2))


def plot(results, path, title):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    colors = ["#206697", "#b96114", "#09816b"]
    fig, axes = plt.subplots(3, len(results), figsize=(14, 8), sharex=True, squeeze=False)
    fig.subplots_adjust(left=0.08, right=0.98, top=0.84, bottom=0.10, wspace=0.23, hspace=0.25)
    fig.text(0.04, 0.94, title, fontsize=16, weight="bold", color="#18354c")
    fig.text(0.04, 0.895, "Simulation only   /   12 V   /   ±45°   /   2 s   /   Dashed red = output disabled, then coasting",
             fontsize=11, color="#415d70")
    for j, (label, rows) in enumerate(results.items()):
        t, goal, theta, rate, speed, cmd, ramp, iq, _, _ = zip(*rows)
        stopped = metrics(rows)[-1]
        color = colors[j]
        axes[0,j].set_title(label, color=color, weight="bold")
        for i, (reference, actual, unit) in enumerate([
                (goal, theta, "Position (deg)"), (rate, speed, "Velocity (rad/s)"),
                (cmd, iq, "Iq (A)")]):
            ax = axes[i,j]
            ax.grid(alpha=0.18)
            ax.spines[["top", "right"]].set_visible(False)
            if i == 0:
                reference, actual = [list(map(math.degrees, a)) for a in (reference, actual)]
                ax.axhspan(-45, 45, color="#edf3f6")
            ax.plot(t, reference, "--", color="#506173", lw=1.2, label="Target")
            if i == 2:
                ax.plot(t, ramp, color="#9471bc", lw=1, label="Ramped")
            ax.plot(t, actual, color=color, lw=1.6, label="Simulated")
            if stopped is not None:
                ax.axvline(stopped, color="#c32a3d", ls="--")
            if j == 0:
                ax.set_ylabel(unit)
            if i == 2:
                ax.set_xlabel("Time (s)")
            if j == 0 and i != 1:
                ax.legend(fontsize=8, ncol=3, loc="upper left")
            ax.margins(x=0, y=0.19)
    fig.savefig(path, dpi=130)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fit", type=Path, nargs="+", help="周期の異なる foc_swing_log CSV")
    parser.add_argument("--out", type=Path, default=Path("build/swing-model"))
    args = parser.parse_args()
    if args.fit:
        from swing_log import read_log
        try:
            logs = [read_log(path.read_text(encoding="utf-8-sig").splitlines()) for path in args.fit]
            (j, b, g), cond, rms = identify(logs)
        except (OSError, ValueError) as exc:
            parser.error(str(exc))
        print(f"J/Kt={j:.6f} A s²/rad  B/Kt={b:.6f} A s/rad  mgr/Kt={g:.6f} A")
        print(f"scaled condition={cond:.2f}  weighted residual={rms*1000:.2f} mA")
        return
    args.out.mkdir(parents=True, exist_ok=True)
    labels = ["Existing PD", "Gravity + error PD", "Full FF + error PD + braking"]
    for kd in [0.4, 1.5]:
        results = {name: list(simulate(mode, kd=kd)) for name, mode in zip(labels, MODES)}
        plot(results, args.out/f"compare-{kd}.png", f"Pendulum tracking    •    Kp 12    Kd {kd}    Ki 20000")
        for name, rows in results.items():
            low, high, mae, stop = metrics(rows)
            print(f"Kd={kd} {name:25} min={low:.2f} max={high:.2f} MAE={mae:.2f} deg stop_s={stop}")
    risks = {label: list(simulate("PD", periods=3, ki=ki, guard=guard))
             for label, ki, guard in [("Ki 20000", 20000, False), ("Ki 40000, original", 40000, False),
                                      ("Ki 40000, angle stop", 40000, True)]}
    plot(risks, args.out/"rotation.png", "Rotation risk    •    Existing PD 12 / 0.4    •    software experiment")
    for name, rows in risks.items():
        print(name, metrics(rows))


if __name__ == "__main__":
    main()
