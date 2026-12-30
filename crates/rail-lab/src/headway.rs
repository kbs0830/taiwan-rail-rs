//! 最小班距：後車完全不被前車影響時，兩班車最少要隔幾秒。
//!
//! 做法是「閉塞時間」：先讓一列車自己跑完全程，再看後車在每個時刻需要前面空到哪裡、前車的車尾什麼時候離開那裡。
//! 兩個時刻的差，全程取最大值就是最小班距。

use crate::motion::{Braking, DT, Limits, State, reaction_distance, step};
use crate::params::Params;
use crate::signal::{Grid, Mode, aspect_cap, grid, info_delay, reaction};

/// 一列車自己跑（前面沒有車）的紀錄，每 DT 一筆；時間 0 是從第一站開走
pub struct Run {
    /// 每一步結束時的狀態
    pub states: Vec<State>,
    /// 每一站的到站、離站時刻；第一站是 0
    pub arrive: Vec<f64>,
    /// 每一站的離站時刻（秒）
    pub depart: Vec<f64>,
}

/// 最後一站之後再跑多遠才離開模型：要讓車尾清空最後一站
pub fn end_of_line(p: &Params) -> f64 {
    (p.stations - 1) as f64 * p.spacing + p.length + p.margin.max(p.gap) + 50.0
}

/// 單次模擬最多走幾步
pub const MAX_STEPS: usize = 200_000;

/// 前面沒有車時，一班車照停站跑完全程
pub fn free_run(p: &Params, brk: &Braking) -> Run {
    let end = end_of_line(p);
    let mut s = State::default();
    let (mut states, mut arrive, mut depart) = (vec![s], vec![0.0], vec![0.0]);
    let mut next = 1;
    let mut leave = 0.0;
    for i in 1..MAX_STEPS {
        let t = i as f64 * DT;
        let stop = if next < p.stations { next as f64 * p.spacing } else { f64::INFINITY };
        if t > leave {
            s = step(p, brk, s, &Limits { cap: p.vmax, stop, authority: f64::INFINITY, reaction: 0.0 });
        } else {
            s.a = 0.0;
        }
        states.push(s);
        if next < p.stations && s.v == 0.0 && t > leave && stop - s.x < 20.0 {
            arrive.push(t);
            leave = t + p.dwell;
            depart.push(leave);
            next += 1;
        }
        if s.x >= end {
            break;
        }
    }
    Run { states, arrive, depart }
}

impl Run {
    /// 車頭第一次到 x 的時刻
    pub fn time_at(&self, x: f64) -> f64 {
        let i = self.states.partition_point(|s| s.x < x);
        if i == 0 {
            return 0.0;
        }
        let Some(b) = self.states.get(i) else { return self.states.len() as f64 * DT };
        let a = self.states[i - 1];
        (i as f64 - 1.0 + (x - a.x) / (b.x - a.x).max(1e-9)) * DT
    }
}

/// 最小班距與卡住的位置
#[derive(Clone, Copy, Debug)]
pub struct Headway {
    /// 最小班距（秒）
    pub seconds: f64,
    /// 卡住班距的位置（m）
    pub at: f64,
}

/// 有停站的最小班距：全程的閉塞時間取最大
pub fn with_stops(p: &Params, brk: &Braking, run: &Run, mode: Mode) -> Headway {
    let g = grid(p, mode);
    let delay = info_delay(p, mode);
    let last = (p.stations - 1) as f64 * p.spacing;
    let mut worst = Headway { seconds: 0.0, at: 0.0 };
    for (k, s) in run.states.iter().enumerate() {
        if s.x > last {
            break;
        }
        let t = k as f64 * DT;
        // 下一站本來就要停，煞停點不會超過那裡
        let next_stop = run.arrive.iter().position(|at| *at > t).map_or(f64::INFINITY, |n| n as f64 * p.spacing);
        let reach = (s.x + brk.distance(p, s.v, s.a)).min(next_stop);
        // 這一刻需要前車清空到哪裡、最晚什麼時候要知道
        let need = match mode {
            Mode::Fixed => signal_need(p, &g, run, s, t, reach, next_stop),
            Mode::Quasi | Mode::Moving => {
                let end = (reach + reaction_distance(p, p.t_onboard, s.v, s.a)).min(next_stop) + p.margin;
                Some((if mode == Mode::Quasi { g.at(g.ahead(end - SLACK)) } else { end }, t))
            }
        };
        if let Some((clear, by)) = need {
            let h = run.time_at(clear + p.length) + delay - by;
            if h > worst.seconds {
                worst = Headway { seconds: h, at: s.x };
            }
        }
    }
    worst
}

/// 停車點誤差的容許值（公尺）：剛好停在分界前面時，不要因為幾公分就多要一段
pub const SLACK: f64 = 0.5;

/// 固定閉塞：照現在的速度與位置，前面至少要空幾段才不用減速。看得到號誌的時候才會更新，過了號誌機就只能用當時看到的
fn signal_need(p: &Params, g: &Grid, run: &Run, s: &State, t: f64, reach: f64, next_stop: f64) -> Option<(f64, f64)> {
    let ahead = g.ahead(s.x);
    let i = if g.at(ahead) - s.x <= p.sight || ahead == 0 { ahead } else { ahead - 1 };
    let enough = |f: usize| {
        let end = g.at(i + f);
        reach <= end - p.gap + SLACK && (end >= next_stop + p.gap - SLACK || s.v <= aspect_cap(p, f))
    };
    let blocks = (0..p.aspects).find(|f| enough(*f)).unwrap_or(p.aspects - 1);
    if blocks == 0 { None } else { Some((g.at(i + blocks), t.min(run.time_at(g.at(i))))) }
}

/// 不停站、全程用速度 v 跑的最小班距：可以手算的公式（MODEL.md「最小班距」）
pub fn at_speed(p: &Params, brk: &Braking, g: &Grid, mode: Mode, v: f64) -> f64 {
    separation(p, brk, g, mode, v) / v + info_delay(p, mode)
}

/// 同一件事換成距離：前車車頭到後車車頭最少幾公尺（還沒算資訊傳遞的時間）
pub fn separation(p: &Params, brk: &Braking, g: &Grid, mode: Mode, v: f64) -> f64 {
    let stop = brk.distance(p, v, 0.0) + reaction(p, mode) * v + p.margin;
    p.length
        + match mode {
            Mode::Fixed => p.sight + (p.aspects - 1) as f64 * g.len,
            Mode::Quasi => stop + g.len,
            Mode::Moving => stop,
        }
}

/// 固定閉塞最短要多長（臺鐵資料季刊 340 期的算法：常用煞車的停車距離＋確認號誌 50 m＋安全餘裕），再加司機確認號誌走掉的距離。
/// 四顯示用兩段來煞車，所以每段可以短一半
pub fn required_block(p: &Params, brk: &Braking) -> f64 {
    (brk.distance(p, p.vmax, 0.0) + p.t_driver * p.vmax + p.gap + p.margin) / (p.aspects - 2) as f64
}
