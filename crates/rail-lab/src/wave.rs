//! 綠波：固定閉塞下前車誤點時，後車照常開到紅燈前煞停，跟提早把速度降下來、等號誌自己開放，比一比。
//!
//! 車怎麼動用 `motion`、號誌用 `signal` 的固定閉塞、能量的算法跟 `eco` 一樣；這裡只決定後車最多開多快。
//! 一段站間：前車晚走，車站那一段閉塞一直被佔著，它前面的號誌機是紅燈、再前一架是注意。
//! 假設後車出發時就知道號誌什麼時候開（行車建議系統），簡化的地方寫在 MODEL.md「前車誤點時的綠波」。

use crate::eco::net_kwh;
use crate::headway::{MAX_STEPS, SLACK, required_block};
use crate::motion::{Braking, DT, Limits, State, step};
use crate::params::{INPUTS, PRESETS, Params};
use crate::signal::{Authority, Grid, Mode, authority, grid, info_delay};

/// 輸入：列車與號誌 32 格（站距、固定閉塞長度在裡面），再加煞車回收率、前車晚幾秒
pub const WAVE_INPUTS: usize = INPUTS + 2;
/// 前車最多晚幾秒
pub const MAX_LATE: f64 = 900.0;
/// 建議速度最低多少 km/h【假設】；要更慢才閃得過紅燈的話就照常開
pub const SLOWEST: u32 = 30;
/// 省不到這個比例就當成沒差，照常開：站太近、車到不了那個速度時，上限怎麼設都是同一趟，差的只是計算誤差
const WORTH: f64 = 0.01;
const G: f64 = 9.81;

/// 示範情境：EMU900、兩站 6 公里、固定閉塞 2 公里，回收 60%，前車晚 3 分鐘
pub const DEMO: [f64; WAVE_INPUTS] = {
    let mut out = [0.0; WAVE_INPUTS];
    let mut i = 0;
    while i < INPUTS {
        out[i] = PRESETS[1][i];
        i += 1;
    }
    (out[INPUTS], out[INPUTS + 1]) = (0.6, 180.0);
    out
};

/// 後車開完一趟
#[derive(Clone, Debug)]
pub struct Run {
    /// 速度上限 m/s
    pub cap: f64,
    /// 到站秒數（從後車出發起算）
    pub time: f64,
    /// 牽引做的功、煞車吸收的功 J
    pub traction: f64,
    /// 煞車吸收的功（J）
    pub braking: f64,
    /// 扣掉回收之後 kWh
    pub net: f64,
    /// 到站以外停了幾次、停了幾秒
    pub stops: u32,
    /// 到站以外停了幾秒
    pub waited: f64,
    /// 每一步結束時的狀態
    pub trace: Vec<State>,
}

/// 前車誤點的綠波情境
pub struct Case {
    /// 列車與線路參數
    pub p: Params,
    /// 煞停距離表
    pub brk: Braking,
    /// 固定閉塞的號誌分段
    pub grid: Grid,
    /// 再生煞車回收比例（0～1）
    pub regen: f64,
    /// 前車讓出車站那一段的時刻 s；準點時是後車剛好看到注意號誌機之前
    pub clear: f64,
}

impl Case {
    /// 建立情境；前車晚 `late` 秒讓出車站，開不到下一站回 `None`
    pub fn new(mut p: Params, regen: f64, late: f64) -> Option<Self> {
        p.grade = 0.0;
        let brk = Braking::new(&p);
        p.block_fixed = p.block_fixed.max(required_block(&p, &brk));
        let grid = grid(&p, Mode::Fixed);
        let mut case = Self { p, brk, grid, regen, clear: f64::NEG_INFINITY };
        let free = case.drive(case.p.vmax)?;
        let seen = case.distant() - case.p.sight;
        let first = free.trace.iter().position(|s| s.x >= seen).unwrap_or(0) as f64 * DT;
        case.clear = first - info_delay(&case.p, Mode::Fixed) + late;
        Some(case)
    }

    /// 把輸入陣列收進合理範圍後建立情境
    pub fn from_input(input: &[f64; WAVE_INPUTS]) -> Option<Self> {
        let mut train = [0.0; INPUTS];
        train.copy_from_slice(&input[..INPUTS]);
        let pick = |v: f64, hi: f64| if v.is_nan() { 0.0 } else { v.clamp(0.0, hi) };
        Self::new(Params::from_input(&train), pick(input[INPUTS], 1.0), pick(input[INPUTS + 1], MAX_LATE))
    }

    /// 停車號誌機的位置：車站那一段閉塞的入口
    pub fn home(&self) -> f64 {
        self.grid.at(self.grid.per_leg - 1)
    }
    /// 再前面那一架（前車還在時顯示注意）；站間只切一段時就是出發號誌機
    pub fn distant(&self) -> f64 {
        self.grid.at(self.grid.per_leg.saturating_sub(2))
    }
    /// 後車最早什麼時候看得到號誌開了
    pub fn opens(&self) -> f64 {
        self.clear + info_delay(&self.p, Mode::Fixed)
    }

    /// 後車最多開 `cap`（m/s）開到下一站
    pub fn drive(&self, cap: f64) -> Option<Run> {
        let p = &self.p;
        let station = p.spacing;
        let platform = station - p.length;
        let mut s = State::default();
        let mut held = Authority { end: 0.0, cap: p.vmax };
        let mut run = Run { cap, time: 0.0, traction: 0.0, braking: 0.0, net: 0.0, stops: 0, waited: 0.0, trace: vec![s] };
        let mut released = false;
        for i in 0..MAX_STEPS {
            let t = i as f64 * DT;
            // 前車還在時車尾停在月台後端；走了以後就當成在很遠的地方，號誌照樣要看得到才更新
            let tail = if t - info_delay(p, Mode::Fixed) >= self.clear { 1e9 } else { platform };
            held = authority(p, Mode::Fixed, &self.grid, s.x, Some(tail), held, station);
            let limit = if held.end >= station - SLACK { f64::INFINITY } else { held.end };
            // 建議速度只管到看見綠燈、許可開到下一站為止，之後照常開
            released |= held.end >= station - SLACK;
            let limit_speed = if released { held.cap } else { held.cap.min(cap) };
            let was = s;
            s = step(p, &self.brk, was, &Limits { cap: limit_speed, stop: station, authority: limit, reaction: 0.0 });
            run.trace.push(s);
            let dx = s.x - was.x;
            let work = p.mass * (s.v * s.v - was.v * was.v) * 0.5 + (p.resistance((s.v + was.v) * 0.5) + p.mass * G * p.grade) * dx;
            if work > 0.0 {
                run.traction += work
            } else {
                run.braking -= work
            }
            if s.v == 0.0 && station - s.x < 20.0 {
                run.time = t + DT;
                run.net = net_kwh(run.traction, run.braking, self.regen);
                return Some(run);
            }
            if s.v == 0.0 && s.x > 0.0 {
                run.waited += DT;
                if was.v > 0.0 {
                    run.stops += 1;
                }
            }
        }
        None
    }

    /// 照常開（全速，遇到號誌才煞）與提早放慢。
    ///
    /// 提早放慢是一個速度上限（整數 km/h），看到號誌許可開到下一站之後就不再限。先二分找「不必停車」最快能開多少，
    /// 再二分找「不比照常開晚到」最慢能開多少；試過的裡面，不晚到、不多停、最省能量的那一個。沒有比照常開省的就是照常開。
    pub fn compare(&self) -> Option<(Run, Run)> {
        let usual = self.drive(self.p.vmax)?;
        let mut best = usual.clone();
        let top = (self.p.vmax * 3.6 + 1e-6).floor() as u32;
        let mut attempt = |kmh: u32| -> (bool, bool) {
            let Some(run) = self.drive(f64::from(kmh) / 3.6) else { return (false, false) };
            let (smooth, on_time) = (run.stops == 0, run.time <= usual.time);
            let worth = run.stops < usual.stops || (run.stops == usual.stops && run.net < usual.net * (1.0 - WORTH));
            if on_time && worth && (run.stops, run.net) < (best.stops, best.net) {
                best = run;
            }
            (smooth, on_time)
        };
        // 不必停車的最快速度
        let (mut lo, mut hi) = (SLOWEST, top);
        while lo < hi {
            let mid = (lo + hi).div_ceil(2);
            if attempt(mid).0 { lo = mid } else { hi = mid - 1 }
        }
        // 再往下找到還趕得上的最慢速度
        let (mut slow, mut fast) = (SLOWEST, lo);
        while slow < fast {
            let mid = (slow + fast) / 2;
            if attempt(mid).1 { fast = mid } else { slow = mid + 1 }
        }
        for kmh in slow.saturating_sub(2).max(SLOWEST)..=(slow + 2).min(top) {
            attempt(kmh);
        }
        Some((usual, best))
    }
}
