//! AS5600 の機械角に対する位置制御。電気角の校正値は変更しない。
use crate::field::{COUNTS, TURN, cdeg, sine};
use crate::foc::Fault;
use crate::{PwmReadback, SECOND};
use core::fmt::{self, Write};

const AMPLITUDE: i32 = 4500; // 0.01 度単位
const CUTOFF: i32 = 4800;
const TOLERANCE: i32 = 100;
const SETTLE_TICKS: u64 = SECOND * 150 / 1000;

const TRACKING_ERROR: i32 = 1200;
const TRACKING_TICKS: u64 = SECOND / 5;

#[derive(Clone, Copy)]
pub struct SwingSettings {
    pub kp_tenths: i32, // 0.1 bp/度
    pub kd_tenths: i32, // 0.1 bp/(度/s)
    pub speed_dps: u32, // 区間平均速度（度/s）
}

impl Default for SwingSettings {
    fn default() -> Self {
        Self {
            kp_tenths: 240,
            kd_tenths: 8,
            speed_dps: 45,
        }
    }
}

impl fmt::Display for SwingSettings {
    fn fmt(&self, out: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            out,
            "kp_bp_per_deg={}.{} kd_bp_per_dps={}.{} swing_speed_deg_s={}",
            self.kp_tenths / 10,
            self.kp_tenths % 10,
            self.kd_tenths / 10,
            self.kd_tenths % 10,
            self.speed_dps
        )
    }
}

// 異常判定時の角度と、直前に書き込みまで完了した制御周期の出力を区別する。
struct Drive {
    time: u64,
    electrical: i32,
    target: i32,
    position: i32,
    request: i32,
    uq_bp: i32,
    compare: [u32; 3],
    timer: PwmReadback,
}

pub struct Swing {
    settings: SwingSettings,
    center_to_end_ticks: u64,
    pub zero_raw: i32,
    pub position: i32,
    pub target: i32,
    pub endpoint: i32,
    pub uq_bp: i32,
    velocity: i32, // 0.01 度/s
    last: u64,
    from: i32,
    started: u64,
    settled: Option<u64>,
    lagging: Option<u64>,
    drive: Option<Drive>,
    min_position: i32,
    max_position: i32,
    clipped_writes: u64,
}

impl Swing {
    pub fn new(raw: i32, now: u64, settings: SwingSettings) -> Self {
        Self {
            settings,
            center_to_end_ticks: SECOND * AMPLITUDE as u64 / (100 * u64::from(settings.speed_dps)),
            zero_raw: raw,
            position: 0,
            target: 0,
            endpoint: AMPLITUDE,
            uq_bp: 0,
            velocity: 0,
            last: now,
            from: 0,
            started: now,
            settled: None,
            lagging: None,
            drive: None,
            min_position: 0,
            max_position: 0,
            clipped_writes: 0,
        }
    }

    fn error(&self) -> i32 {
        self.target - self.position
    }

    fn pd(&self) -> (i32, i32) {
        (
            self.error() * self.settings.kp_tenths / 1000,
            -self.velocity * self.settings.kd_tenths / 1000,
        )
    }

    pub fn update(&mut self, raw: i32, direction: i32, now: u64, limit: i32) -> Result<(), Fault> {
        // 0/4095 の境界を越えても、中心からの符号付き最短距離を使う。
        let counts =
            direction * ((raw - self.zero_raw + COUNTS / 2).rem_euclid(COUNTS) - COUNTS / 2);
        let previous = self.position;
        self.position = (counts * 36000 + counts.signum() * (COUNTS / 2)) / COUNTS;
        self.min_position = self.min_position.min(self.position);
        self.max_position = self.max_position.max(self.position);
        if self.position.abs() >= CUTOFF {
            return Err(Fault::SwingRange);
        }

        // 角速度を時定数 20 ms の一次フィルターに通す。目標変更による微分項の跳ねを避ける。
        let dt = now - self.last;
        self.last = now;
        self.velocity = ((i64::from(self.position - previous) * SECOND as i64
            + i64::from(self.velocity) * (SECOND / 50) as i64)
            / (dt + SECOND / 50) as i64) as i32;

        // 半余弦の区間平均速度を指定する。端から端までの移動時間は初回の 2 倍。
        let duration = if self.from == 0 {
            self.center_to_end_ticks
        } else {
            2 * self.center_to_end_ticks
        };
        let elapsed = now - self.started;
        let phase = (elapsed.min(duration) * (TURN / 2) as u64 / duration) as i32;
        let progress = 1000 - sine(phase + TURN / 4);
        self.target = self.from + (self.endpoint - self.from) * progress / 2000;
        let error = self.error();

        if error.abs() > TRACKING_ERROR {
            if now - *self.lagging.get_or_insert(now) >= TRACKING_TICKS {
                return Err(Fault::SwingTracking);
            }
        } else {
            self.lagging = None;
        }
        if elapsed >= duration {
            if error.abs() <= TOLERANCE {
                if now - *self.settled.get_or_insert(now) >= SETTLE_TICKS {
                    self.from = self.endpoint;
                    self.endpoint = -self.endpoint;
                    self.started = now;
                    self.settled = None;
                }
            } else {
                self.settled = None;
            }
            if elapsed >= duration + 2 * SECOND {
                return Err(Fault::SwingTimeout);
            }
        }

        // PD 指令は既存のバス電圧上限で制限する。
        let (p, d) = self.pd();
        self.uq_bp = (p + d).clamp(-limit * 100, limit * 100);
        // 端点を越えたら、それ以上外向きの電圧を指令しない。
        if self.position.abs() >= AMPLITUDE && self.position.signum() == self.uq_bp.signum() {
            self.uq_bp = 0;
        }
        Ok(())
    }

    pub fn record_drive(
        &mut self,
        time: u64,
        electrical: i32,
        compare: [u32; 3],
        timer: PwmReadback,
        limit: i32,
    ) {
        let (p, d) = self.pd();
        self.clipped_writes += u64::from((p + d).abs() > limit * 100);
        self.drive = Some(Drive {
            time,
            electrical,
            target: self.target,
            position: self.position,
            request: p + d,
            uq_bp: self.uq_bp,
            compare,
            timer,
        });
    }

    pub fn info(&self, out: &mut impl Write, start: u64, limit: i32) -> fmt::Result {
        let (p, d) = self.pd();
        let lag = self.lagging.map_or(0, |since| self.last - since);
        write!(
            out,
            "Swing zero_raw={} position_cdeg={} target_cdeg={} endpoint_cdeg={} error_cdeg={} velocity_cdeg_s={} lag_ms={} trip_cdeg={} trip_ms={}\r\n\
             min_cdeg={} max_cdeg={} clipped_writes={}\r\n\
             PD {} p_bp={} d_bp={} uq_calc_bp={} limit_bp={}\r\n",
            self.zero_raw,
            self.position,
            self.target,
            self.endpoint,
            self.error(),
            self.velocity,
            lag / (SECOND / 1000),
            TRACKING_ERROR,
            TRACKING_TICKS / (SECOND / 1000),
            self.min_position,
            self.max_position,
            self.clipped_writes,
            self.settings,
            p,
            d,
            p + d,
            limit * 100
        )?;
        let Some(drive) = &self.drive else {
            return out.write_str("last_pwm=none\r\n");
        };
        write!(
            out,
            "last_pwm elapsed_us={} target_cdeg={} position_cdeg={} electrical_cdeg={} uq_request_bp={} uq_written_bp={} clipped={} compare_UVW={:?}\r\n",
            (drive.time - start) / (SECOND / 1_000_000),
            drive.target,
            drive.position,
            cdeg(drive.electrical),
            drive.request,
            drive.uq_bp,
            drive.request.abs() > limit * 100,
            drive.compare
        )?;
        drive.timer.info(out, drive.electrical, drive.compare)
    }
}
