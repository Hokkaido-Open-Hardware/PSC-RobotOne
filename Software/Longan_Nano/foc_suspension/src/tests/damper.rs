//! UART から実機と同じ手順で起動し、模擬 AS5600、ADC、PWM で確認する。
use super::*;
use std::vec::Vec;

fn calibrated() -> (Shell, MockBoard) {
    let mut s = Shell::new();
    let mut b = MockBoard {
        sample: [2048; 3],
        ..MockBoard::default()
    };
    b.sensor.status = 0x33;
    b.run(
        &mut s,
        b"foc_stop\rexperiment on\rpwm_init 7 20\rcurrent_config 150 150 150 300\rfoc_limit 50\r",
    );
    b.zero(&mut s);
    let r = b.run(&mut s, b"foc_dir -1\rfoc_offset 32634\rfoc_pos_zero\r");
    assert!(r.contains("Position zero recorded") && b.phases_low(false));
    b.run(&mut s, b"current_pi 1000 20000\rcurrent_ramp 4000\r");
    (s, b)
}

fn horizontal(sign: i32) -> (Shell, MockBoard) {
    let (mut s, mut b) = calibrated();
    b.sensor.raw = (-1024 * sign).rem_euclid(4096) as u16;
    let r = b.run(&mut s, b"foc_damper 1.0 300\r");
    assert!(
        r.contains("Damper Kd=1.000 Iq_max=300") && b.en && !b.active,
        "{r}"
    );
    b.settle(&mut s);
    let r = b.run(&mut s, b"foc_info\r");
    assert!(
        b.active && r.contains("stage=Pwm") && r.contains("target_mA=0 ref_dq_mA=[0, 0]"),
        "{r}"
    );
    assert!(
        r.contains("kp=1000 ki=20000 limit_bp=5000 pwm_Hz=20000 current_Hz=2000 encoder_Hz=1000")
    );
    (s, b)
}

fn log(s: &mut Shell, b: &mut MockBoard) -> String {
    b.feed(s, b"foc_damper_log\r");
    // 全行の返信は通常のテストの drain 上限より長い。
    for _ in 0..50000 {
        if s.tx.len == 0 && s.report.is_none() {
            break;
        }
        s.poll(b);
    }
    let output = core::mem::take(&mut b.output);
    assert!(
        output.ends_with(PROMPT)
            && output.contains("omega_mdeg_s,target_mA,ref_q_mA,id_mA,iq_mA")
            && s.uart.tx_overflows == 0,
        "{output}"
    );
    output
}

fn rows(log: &str) -> impl Iterator<Item = Vec<&str>> {
    log.lines()
        .skip_while(|l| !l.starts_with("end_us,"))
        .skip(1)
        .take_while(|l| *l != PROMPT)
        .map(|l| {
            let row: Vec<_> = l.split(',').collect();
            assert_eq!(row.len(), 16, "{l}");
            row
        })
}

#[test]
fn calibration_limits_and_ownership() {
    let mut s = Shell::new();
    let mut b = MockBoard::default();
    assert!(
        b.run(&mut s, b"foc_damper 1 300\r")
            .contains("pwm_init first")
    );
    assert!(
        b.run(&mut s, b"foc_damper_trace\r")
            .contains("pos_zero first")
    );
    assert!(b.run(&mut s, b"foc_damper_log\r").contains("error:"));
    let (mut s, mut b) = configured();
    assert!(
        b.run(&mut s, b"foc_damper 1 300\r")
            .contains("foc_offset first")
    );
    assert!(
        b.run(&mut s, b"foc_offset 0\rfoc_damper 1 300\r")
            .contains("pos_zero first")
    );
    b.run(&mut s, b"foc_pos_zero\r");
    for args in [
        "-0.1 300",
        "1.0000 300",
        "1 0",
        "1 -1",
        "1 300 extra",
        "1 10001",
        "1 1000",
        "1",
        "4294967.296 1",
    ] {
        let r = b.run(&mut s, std::format!("foc_damper {args}\r").as_bytes());
        assert!(r.contains("error:") && b.phases_low(false), "{r}");
    }
    for kd in ["0.125", "0.500"] {
        let r = b.run(&mut s, std::format!("foc_damper {kd} 200\r").as_bytes());
        assert!(r.contains(&std::format!("Kd={kd}")));
        b.settle(&mut s);
        for change in [
            "foc_current 200",
            "foc_damper 1 500",
            "foc_swing 20 2",
            "current_pi 1 1",
        ] {
            assert!(
                b.run(&mut s, std::format!("{change}\r").as_bytes())
                    .contains("foc_stop first")
            );
        }
        b.sensor.raw += 16;
        b.current_step(&mut s);
        b.current_step(&mut s);
        let info = b.run(&mut s, b"foc_info\r");
        assert!(
            info.contains(if kd == "0.125" {
                "target_mA=-11 "
            } else {
                "target_mA=-44 "
            }),
            "{info}"
        );
        b.run(&mut s, b"foc_stop\r");
        assert!(b.phases_low(false));
    }
}

#[test]
fn both_horizontal_releases_cross_zero_reverse_and_remain_enabled() {
    for sign in [-1, 1] {
        let (mut s, mut b) = horizontal(sign);
        for _ in 0..20 {
            b.current_step(&mut s);
        }
        // 真下と AS5600 の 0 を同時に横切る。逆側の水平を超えても旧振り子の制限は使わない。
        for i in 1..=130 {
            b.sensor.raw = ((16 * i - 1024) * sign).rem_euclid(4096) as u16;
            b.current_step(&mut s);
            b.current_step(&mut s);
            assert!(b.active);
            if i == 1 || i == 64 || i == 130 {
                let info = b.run(&mut s, b"foc_info\r");
                let target = if i == 1 { 88 } else { 300 };
                assert!(
                    info.contains(&std::format!("target_mA={} ref_dq_mA=[0,", sign * target)),
                    "{info}"
                );
            }
        }
        for i in 1..=32 {
            b.sensor.raw = ((1056 - 16 * i) * sign).rem_euclid(4096) as u16;
            b.current_step(&mut s);
            b.current_step(&mut s);
        }
        let info = b.run(&mut s, b"foc_info\r");
        assert!(
            info.contains(&std::format!("target_mA={} ", -sign * 300)),
            "{info}"
        );
        for _ in 0..500 {
            b.current_step(&mut s);
        }
        let info = b.run(&mut s, b"foc_info\r");
        assert!(
            b.active && info.contains("target_mA=0 ref_dq_mA=[0, 0]"),
            "{info}"
        );
        b.run(&mut s, if sign == 1 { b"foc_stop\r" } else { b"\x03" });
        b.settle(&mut s);
        assert!(b.phases_low(false));
    }
}

#[test]
fn free_trace_uses_only_encoder_and_keeps_continuous_position() {
    let mut s = Shell::new();
    let mut b = MockBoard::default();
    b.sensor.status = 0x33;
    b.run(
        &mut s,
        b"experiment on\rpwm_init 7 20\rfoc_dir -1\rfoc_pos_zero\r",
    );
    b.sensor.raw = 3072;
    assert!(b.run(&mut s, b"foc_damper_trace\r").contains("free motion"));
    assert!(
        b.run(&mut s, b"foc_damper 1 300\r")
            .contains("foc_stop first")
    );
    for i in 1..4000 {
        if (25..225).contains(&i) {
            b.sensor.raw = (b.sensor.raw + 8) % 4096;
        }
        b.advance_us(&mut s, 1000);
        assert!(b.phases_low(false));
    }
    assert_eq!((b.en_rises, b.enables, b.scans), (0, 0, 0));
    let csv = log(&mut s, &mut b);
    let data: Vec<_> = rows(&csv).collect();
    assert_eq!(data.len(), 160);
    assert_eq!(&data[0][..5], &["25000", "25", "0", "90000", "0"]);
    assert!(data.iter().all(|r| r[5..].iter().all(|x| x.is_empty())));
    assert!(data[6][3].parse::<i32>().unwrap() < 0 && data[6][4].parse::<i32>().unwrap() < 0);
    assert_eq!(&data[159][..5], &["4000000", "25", "0", "-50625", "0"]);
}

#[test]
fn recording_with_blocked_uart_does_not_change_pwm_or_sensor_rates() {
    let (mut s, mut b) = horizontal(1);
    let (mut control, mut other) = horizontal(1);
    let counts = (b.scans, b.sensor.reads);
    b.blocked = true;
    b.feed(&mut s, b"foc_damper_trace\r");
    for i in 0..8100 {
        let raw = ((3072 + i / 2) % 4096) as u16;
        b.sensor.raw = raw;
        other.sensor.raw = raw;
        b.current_step(&mut s);
        other.current_step(&mut control);
        assert!(b.active && other.active && b.duty == other.duty);
    }
    assert_eq!((b.scans, b.sensor.reads), (other.scans, other.sensor.reads));
    assert_eq!(
        (b.scans - counts.0, b.sensor.reads - counts.1),
        (8100 * 3, 4050 * 3)
    );
    assert!(b.output.is_empty());
    b.blocked = false;
    assert!(b.run(&mut s, b"foc_damper_log\r").contains("error:"));
    b.run(&mut s, b"foc_stop\r");
    let csv = log(&mut s, &mut b);
    let data: Vec<_> = rows(&csv).collect();
    assert_eq!(data.len(), 160);
    assert_eq!(data[159][0], "4000000");
    assert!(data.iter().all(|r| r[1] == "50" && r[2] == "1"));
    assert!(data.iter().any(|r| r[3].parse::<i32>().unwrap() < -180000));
    assert!(
        data.iter()
            .all(|r| r[4].parse::<i32>().unwrap() < 0 && r[5].parse::<i32>().unwrap() > 0)
    );
    assert!(data.iter().any(|r| r[5] != r[6]));
    assert_eq!(csv, log(&mut s, &mut b));
}

#[test]
fn measured_iq_can_accelerate_despite_opposing_target_and_ramp() {
    for sign in [-1, 1] {
        let (mut s, mut b) = calibrated();
        // 実測 Iq の符号を独立に与えるため、移動後の電気角が 0 となる設定を使用。
        b.run(&mut s, b"foc_offset 0\rfoc_limit 1\r");
        b.sensor.raw = 16;
        b.run(&mut s, b"foc_damper 1.0 300\r");
        b.settle(&mut s);
        b.sensor.raw = 0;
        b.current_step(&mut s);
        b.current_step(&mut s);
        let info = b.run(&mut s, b"foc_info\r");
        assert!(info.contains("target_mA=-88 "), "{info}");
        let old_ref = if info.contains("ref_dq_mA=[0, 0]") {
            0
        } else {
            -2
        };
        b.run(&mut s, b"foc_damper_trace\r");
        assert!(
            b.run(&mut s, b"foc_damper_trace\r")
                .contains("already recording")
        );
        b.sample = [2048, (2048 + 30 * sign) as u16, (2048 - 30 * sign) as u16];
        let ma = current::Sensors::convert(b.sample, [2048; 3], [150; 3]).unwrap();
        let [id, iq] = field::currents(0, current::drv8316_ma(ma));
        assert_eq!(iq.signum(), sign);
        b.current_step(&mut s);
        b.run(&mut s, b"\x03");
        assert!(b.phases_low(false));
        let csv = log(&mut s, &mut b);
        let data: Vec<_> = rows(&csv).collect();
        assert_eq!(data.len(), 1);
        let v: Vec<i64> = data[0].iter().map(|n| n.parse().unwrap()).collect();
        assert_eq!(
            &v[..9],
            &[500, 1, 1, 0, 87890, -88, old_ref - 2, id.into(), iq.into()]
        );
        assert_eq!(v[9].abs() + v[10].abs(), 100);
        assert_eq!(v[11], 1);
        assert_eq!(v[14], i64::from(sign > 0));
        assert_eq!(v[15], i64::from(iq) * 87890);
    }
}

#[test]
fn missed_updates_are_excluded_and_faults_do_not_restart() {
    let (mut s, mut b) = horizontal(-1);
    b.run(&mut s, b"foc_damper_trace\r");
    b.advance_us(&mut s, 1000);
    for _ in 2..50 {
        b.current_step(&mut s);
    }
    assert!(b.active);
    b.sample[0] = 4095;
    b.current_step(&mut s);
    assert!(b.phases_low(false));
    b.sample = [2048; 3];
    b.settle(&mut s);
    let report = b.run(&mut s, b"foc_info\r");
    assert!(
        report.contains("AdcRail") && report.contains("offset_cdeg=None"),
        "{report}"
    );
    let csv = log(&mut s, &mut b);
    assert_eq!(&rows(&csv).next().unwrap()[..3], &["25000", "48", "1"]);
    assert!(
        b.run(&mut s, b"foc_damper 1 300\r")
            .contains("current_zero first")
    );
    assert!(b.phases_low(false));
}

#[test]
fn normal_mode_still_trips_and_experiment_keeps_encoder_protection() {
    let (mut s, mut b) = configured();
    b.run(&mut s, b"foc_offset 0\rfoc_pos_zero\rfoc_damper 1 300\r");
    b.settle(&mut s);
    assert!(b.active);
    b.sample = [3500, 2048, 2048];
    b.current_step(&mut s);
    assert!(b.phases_low(false));
    assert!(b.run(&mut s, b"foc_info\r").contains("Some(Overcurrent)"));
    let (mut s, mut b) = horizontal(1);
    b.sensor.status = 0;
    b.current_step(&mut s);
    b.current_step(&mut s);
    assert!(b.phases_low(false));
    assert!(b.run(&mut s, b"foc_info\r").contains("Some(Magnet)"));
}

#[test]
fn calibrated_electrical_angle_matches_q_voltage_for_both_mechanical_directions() {
    use core::f64::consts::TAU;
    for sign in [-1, 1] {
        let (mut s, mut b) = horizontal(sign);
        for ms in 1..=60 {
            b.sensor.raw = ((8 * ms - 1024) * sign).rem_euclid(4096) as u16;
            b.current_step(&mut s);
            b.current_step(&mut s);
            // I2C 読み取り完了後の電流周期。模擬 ADC はゼロのままなので PI 出力も指令と同符号。
            if ms % 10 == 0 {
                b.current_step(&mut s);
                let theta = -7.0 * f64::from(b.sensor.raw) * TAU / 4096.0 - 326.34_f64.to_radians();
                let mut d = 0.;
                let mut q = 0.;
                for (phase, duty) in b.duty.iter().enumerate() {
                    let a = theta - TAU * phase as f64 / 3.;
                    d += f64::from(*duty) * a.cos();
                    q -= f64::from(*duty) * a.sin();
                }
                assert!(d.abs() < 2. && q * f64::from(sign) > 10., "d={d} q={q}");
            }
        }
    }
}
