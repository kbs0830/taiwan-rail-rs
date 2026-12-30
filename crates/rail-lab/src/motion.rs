//! 一列車怎麼動：煞停距離、每一步選多大的加速度。
//!
//! 規則只有一條：每一步都挑「之後還停得下來」的最大加速度。停不停得下來用有加速度變化率限制的煞停距離判斷，
//! 所以不會超速、不會衝過頭，加速度也不會跳。

use crate::params::Params;

/// 每一步幾秒
pub const DT: f64 = 0.25;
const TABLE_STEP: f64 = 0.1;
/// 實際煞車最多可以比規劃的常用煞車大多少
const TRIM: f64 = 1.05;

/// 一列車的運動狀態
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct State {
    /// 位置（m）
    pub x: f64,
    /// 速度（m/s）
    pub v: f64,
    /// 加速度（m/s²）
    pub a: f64,
}

/// 煞停距離：∫ v / b(v) dv 先算成表，減速度隨速度變的車（700T）也能用
pub struct Braking {
    table: Vec<f64>,
    jerk: f64,
    b_low: f64,
}

impl Braking {
    /// 照列車參數建煞停距離表
    pub fn new(p: &Params) -> Self {
        let n = (p.vmax * 1.05 / TABLE_STEP) as usize + 4;
        let mut table = Vec::with_capacity(n);
        let mut sum = 0.0;
        table.push(0.0);
        for i in 1..n {
            let (v0, v1) = ((i - 1) as f64 * TABLE_STEP, i as f64 * TABLE_STEP);
            sum += (v0 / p.brake(v0) + v1 / p.brake(v1)) * 0.5 * TABLE_STEP;
            table.push(sum);
        }
        Self { table, jerk: p.jerk, b_low: p.brake(0.0) }
    }

    /// 一直用常用煞車、不管加速度變化率的煞停距離
    fn steady(&self, v: f64) -> f64 {
        let k = (v / TABLE_STEP).max(0.0);
        let i = (k as usize).min(self.table.len() - 2);
        self.table[i] + (self.table[i + 1] - self.table[i]) * (k - i as f64)
    }

    /// 從速度 v、加速度 a 開始煞車到停住要走多遠（加速度變化率不超過 jerk，停住時加速度剛好回到 0）
    pub fn distance(&self, p: &Params, v: f64, a: f64) -> f64 {
        if v <= 0.0 {
            return 0.0;
        }
        let j = self.jerk;
        let b = p.brake(v);
        // 煞車還沒拉滿就要開始鬆：先加深到 peak，再鬆回 0
        let peak2 = j * v + a * a * 0.5;
        let full_low = self.b_low.min(b);
        if peak2 <= full_low * full_low {
            let peak = peak2.sqrt().max(-a);
            let t = (a + peak) / j;
            return (v * t + a * t * t * 0.5 - j * t * t * t / 6.0).max(0.0) + peak * peak * peak / (6.0 * j * j);
        }
        let t = ((a + b) / j).max(0.0);
        let after = v + a * t - j * t * t * 0.5;
        let entry = v * t + a * t * t * 0.5 - j * t * t * t / 6.0;
        // 最後鬆煞車比一路煞到底多走 b³/(24j²)
        entry + self.steady(after) + full_low * full_low * full_low / (24.0 * j * j)
    }
}

impl Braking {
    /// 從速度 v、加速度 a 減到 `to`（到的時候加速度剛好回到 0）要走多遠；已經比較慢就是 0
    pub fn distance_to(&self, p: &Params, v: f64, a: f64, to: f64) -> f64 {
        let j = self.jerk;
        // 正在加速：把加速度收回 0 之前速度還會再高一點
        if v + a.max(0.0).powi(2) / (2.0 * j) <= to {
            return 0.0;
        }
        let b = p.brake(v);
        let low = b.min(p.brake(to));
        let ramp = |t: f64| v * t + a * t * t * 0.5 - j * t * t * t / 6.0;
        let peak2 = j * (v - to) + a * a * 0.5;
        if peak2 <= low * low {
            let peak = peak2.max(0.0).sqrt().max(-a);
            return ramp((a + peak) / j).max(0.0) + to * peak / j + peak.powi(3) / (6.0 * j * j);
        }
        let t = ((a + b) / j).max(0.0);
        let after = v + a * t - j * t * t * 0.5;
        // 鬆煞車那一段：從 to + low²/2j 減到 to
        let release = to + low * low / (2.0 * j);
        ramp(t) + (self.steady(after) - self.steady(release)).max(0.0) + to * low / j + low.powi(3) / (6.0 * j * j)
    }
}

/// 這一步不能超過的東西
#[derive(Clone, Copy, Debug)]
pub struct Limits {
    /// 速限（最高速度，或注意號誌的限速）
    pub cap: f64,
    /// 要停的車站
    pub stop: f64,
    /// 號誌允許開到哪裡；還沒開始煞車時，反應時間（秒）走掉的距離要先扣掉
    pub authority: f64,
    /// 反應時間（秒）
    pub reaction: f64,
}

/// 反應時間走掉的距離：煞車拉得越滿，還沒反應的部分越少，全煞時是 0
pub fn reaction_distance(p: &Params, seconds: f64, v: f64, a: f64) -> f64 {
    let v = v.max(0.0);
    seconds * v * (1.0 + a / p.brake(v)).clamp(0.0, 1.0)
}

/// 往前走一步
pub fn step(p: &Params, brk: &Braking, s: State, lim: &Limits) -> State {
    step_with(p, brk, s, lim, |_| true)
}

/// 往前走一步，另外再加一個條件：下一步的狀態要通過 `also`（例如前方道岔的限速）
pub fn step_with(p: &Params, brk: &Braking, s: State, lim: &Limits, also: impl Fn(&State) -> bool) -> State {
    // 停著、前面又放不到 20 公尺：不要一點一點往前蹭
    if s.v == 0.0 && (s.a < 0.0 || lim.authority.min(lim.stop) - s.x < 20.0) {
        return State { a: 0.0, ..s };
    }
    let j = p.jerk;
    let next = |a1: f64| {
        let v = s.v + (s.a + a1) * 0.5 * DT;
        let x = s.x + s.v * DT + (2.0 * s.a + a1) / 6.0 * DT * DT;
        State { x, v, a: a1 }
    };
    let fits = |a1: f64| {
        let n = next(a1);
        let settle = n.v + a1 * a1.abs() / (2.0 * j);
        // 現在的速度，和「把加速度收回 0 之後」的速度，都不能超過
        if settle > lim.cap || n.v > lim.cap.max(s.v) {
            return false;
        }
        let reach = n.x + brk.distance(p, n.v, a1);
        also(&n) && reach <= lim.stop && reach + reaction_distance(p, lim.reaction, n.v, a1) <= lim.authority
    };
    let hi = (s.a + j * DT).min(p.accel(s.v).max(s.a - j * DT));
    // 照常用煞車的曲線煞；多留 5% 只用來修正每一步的誤差，不然一點點誤差就會衝過停車點。快停住時要留得及鬆煞車，速度不能變負的
    let disc = j * j * DT * DT + 4.0 * (2.0 * j * s.v + j * DT * s.a);
    let release = if disc > 0.0 { (j * DT - disc.sqrt()) * 0.5 } else { 0.0 };
    let lo = (s.a - j * DT).max(-p.brake(s.v) * TRIM).max(release.min(0.0)).min(hi);
    let a1 = if fits(hi) {
        hi
    } else if !fits(lo) {
        lo
    } else {
        let (mut ok, mut bad) = (lo, hi);
        for _ in 0..16 {
            let mid = (ok + bad) * 0.5;
            if fits(mid) { ok = mid } else { bad = mid }
        }
        ok
    };
    let n = next(a1);
    // 速度回到 0：剩下的一點加速度（不到一步的變化量）留到下一步歸零，加速度才不會一次跳兩步
    if n.v <= j * DT * DT * 0.5 && a1 <= 0.0 && a1 >= -j * DT * 1.001 {
        return State { x: n.x.max(s.x), v: 0.0, a: a1 };
    }
    State { v: n.v.max(0.0), ..n }
}
