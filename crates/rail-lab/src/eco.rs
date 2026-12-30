//! 節能駕駛：兩站之間、行車時間固定，怎麼開最省電。
//!
//! 最佳控制的結論（MODEL.md「節能駕駛」）：最省電的開法只由全力加速、定速、惰行、全力煞車組成。
//! 這裡搜尋切換點：對每一個定速 V，惰行的起點由行車時間決定，剩下 V 一個未知數。
//! 「加速－定速－煞車」是其中惰行長度為 0 的特例，所以搜尋的結果不會比它耗電。
//!
//! 車當成一個點，不算加速度變化率與轉動慣量；能量是輪緣上的，不含馬達、變流器與車上用電。

use crate::params::{INPUTS, PRESETS, Params};

const G: f64 = 9.81;
/// 站間切成幾格
pub const CELLS: usize = 400;
/// 坡度最多分幾段（等長）
pub const GRADES: usize = 8;
/// 輸入：列車 32 格，再加站間距離 m、多給幾成時間、再生煞車回收率、坡度段數、各段坡度 ‰
pub const ECO_INPUTS: usize = INPUTS + 4 + GRADES;
const J_PER_KWH: f64 = 3.6e6;

/// 示範情境：EMU900 開 6 公里平路，多給 10% 時間，煞車回收 60%【假設】
pub const DEMO: [f64; ECO_INPUTS] = {
    let mut out = [0.0; ECO_INPUTS];
    let mut i = 0;
    while i < INPUTS {
        out[i] = PRESETS[1][i];
        i += 1;
    }
    (out[INPUTS], out[INPUTS + 1], out[INPUTS + 2], out[INPUTS + 3]) = (6000.0, 0.1, 0.6, 1.0);
    out
};

/// 一段站間的節能駕駛問題
pub struct Leg {
    p: Params,
    length: f64,
    regen: f64,
    /// 每一格的坡度（上坡是正的）
    grade: [f64; CELLS],
    /// 每一格終點最快只能多快（v²/2），再快就停不進站
    stop: [f64; CELLS + 1],
}

/// 一種開法：定速多少、下坡放到多快才煞車、從哪裡開始惰行（m/s、m/s、m）
#[derive(Clone, Copy, Debug)]
pub struct Drive {
    /// 定速（m/s）
    pub cruise: f64,
    /// 下坡放到多快才煞車（m/s）
    pub hold: f64,
    /// 從哪個位置開始惰行（m）
    pub coast: f64,
}

/// 扣掉回收之後用了多少電（kWh）；綠波（wave.rs）用同一個算法
pub fn net_kwh(traction: f64, braking: f64, regen: f64) -> f64 {
    (traction - regen * braking) / J_PER_KWH
}

/// 開完一趟的時間 s、牽引做的功 J、煞車吸收的功 J
#[derive(Clone, Copy, Debug, Default)]
pub struct Trip {
    /// 行車時間（秒）
    pub time: f64,
    /// 牽引做的功（J）
    pub traction: f64,
    /// 煞車吸收的功（J）
    pub braking: f64,
}

/// 某個時間限制下找到的最省開法
#[derive(Clone, Copy, Debug)]
pub struct Best {
    /// 開法
    pub drive: Drive,
    /// 開完一趟的結果
    pub trip: Trip,
}

fn clamp(v: f64, lo: f64, hi: f64) -> f64 {
    if v.is_nan() { lo } else { v.clamp(lo, hi) }
}

/// 走到一半的狀態
#[derive(Clone, Copy)]
struct At {
    cell: usize,
    k: f64,
    trip: Trip,
}

impl Leg {
    /// 回傳站間與多給的時間比例
    pub fn from_input(input: &[f64; ECO_INPUTS]) -> (Self, f64) {
        let mut train = [0.0; INPUTS];
        train.copy_from_slice(&input[..INPUTS]);
        let x = &input[INPUTS..];
        let n = clamp(x[3], 1.0, GRADES as f64) as usize;
        (Self::new(Params::from_input(&train), clamp(x[0], 400.0, 100_000.0), clamp(x[2], 0.0, 1.0), &x[4..4 + n]), clamp(x[1], 0.0, 1.0))
    }

    /// `grades` 是等長的幾段坡度（‰）
    pub fn new(mut p: Params, length: f64, regen: f64, grades: &[f64]) -> Self {
        p.grade = 0.0;
        let mut leg = Self { p, length, regen, grade: [0.0; CELLS], stop: [0.0; CELLS + 1] };
        for (i, g) in leg.grade.iter_mut().enumerate() {
            *g = grades.get(i * grades.len() / CELLS).map_or(0.0, |g| clamp(*g, -35.0, 35.0) / 1000.0);
        }
        for i in (0..CELLS).rev() {
            // 煞車力會跟著坡度調，減速度固定是常用煞車那麼大；用中點速度算一格
            let k = leg.stop[i + 1];
            let mid = k + p.brake((2.0 * k).sqrt()) * leg.dx() * 0.5;
            leg.stop[i] = k + p.brake((2.0 * mid).sqrt()) * leg.dx();
        }
        leg
    }

    /// 每一格的長度（m）
    pub fn dx(&self) -> f64 {
        self.length / CELLS as f64
    }
    /// 列車最高速度（m/s）
    pub fn vmax(&self) -> f64 {
        self.p.vmax
    }
    /// 扣掉回收之後用了多少電（kWh）
    pub fn energy(&self, t: &Trip) -> f64 {
        net_kwh(t.traction, t.braking, self.regen)
    }

    /// 不出力時的減速度（阻力＋坡度）
    fn drag(&self, i: usize, k: f64) -> f64 {
        self.p.resistance((2.0 * k.max(0.0)).sqrt()) / self.p.mass + G * self.grade[i]
    }
    /// 一格走完的 v²/2；`full` 是牽引用幾成
    fn advance(&self, i: usize, k: f64, full: f64) -> f64 {
        let net = |k: f64| {
            let v = (2.0 * k.max(0.0)).sqrt();
            let pull = if full > 0.0 { full * (self.p.accel(v) + self.p.resistance(v) / self.p.mass) } else { 0.0 };
            pull - self.drag(i, k)
        };
        k + net(k + net(k) * self.dx() * 0.5) * self.dx()
    }

    /// 走一格；上坡爬不動就回傳 None
    fn cell(&self, at: &mut At, d: &Drive) -> Option<()> {
        let (i, k) = (at.cell, at.k);
        let (cruise, hold) = (d.cruise * d.cruise * 0.5, d.hold * d.hold * 0.5);
        // 這一格有多少比例還沒開始惰行：切換點落在格子中間時結果才會連續
        let powered = (d.coast / self.dx() - i as f64).clamp(0.0, 1.0);
        let free = if powered < 1.0 || k > cruise { self.advance(i, k, 0.0) } else { 0.0 };
        let driven = if powered > 0.0 {
            if k > cruise {
                // 下坡放得比定速快：先不出力，慢慢降回定速
                if free < cruise { self.advance(i, k, 1.0).min(cruise) } else { free }
            } else {
                // 出力到定速為止；下坡本來就會變快的話不煞車
                let full = self.advance(i, k, 1.0);
                if full <= cruise { full } else { cruise.max(self.advance(i, k, 0.0)) }
            }
        } else {
            free
        };
        let mixed = if powered < 1.0 { driven * powered + free * (1.0 - powered) } else { driven };
        let next = mixed.min(hold.max(cruise)).min(self.stop[i + 1]);
        if next <= 0.0 && i + 1 < CELLS {
            return None;
        }
        let next = next.max(0.0);
        // 這一格的功：動能變化＋阻力＋坡度，正的是牽引、負的是煞車
        let work = (next - k + self.drag(i, (k + next) * 0.5) * self.dx()) * self.p.mass;
        if work > 0.0 {
            at.trip.traction += work
        } else {
            at.trip.braking -= work
        }
        at.trip.time += 2.0 * self.dx() / ((2.0 * k).sqrt() + (2.0 * next).sqrt());
        (at.cell, at.k) = (i + 1, next);
        Some(())
    }

    fn finish(&self, mut at: At, d: &Drive) -> Option<Trip> {
        while at.cell < CELLS {
            self.cell(&mut at, d)?;
        }
        Some(at.trip)
    }

    const START: At = At { cell: 0, k: 0.0, trip: Trip { time: 0.0, traction: 0.0, braking: 0.0 } };

    /// 照指定開法跑一趟；開不到終點回 `None`
    pub fn run(&self, d: &Drive) -> Option<Trip> {
        self.finish(Self::START, d)
    }

    /// 每一格邊界的速度（m/s），共 CELLS + 1 個
    pub fn speeds(&self, d: &Drive) -> Vec<f64> {
        let mut at = Self::START;
        let mut out = vec![0.0];
        while at.cell < CELLS && self.cell(&mut at, d).is_some() {
            out.push((2.0 * at.k).sqrt());
        }
        out
    }

    /// 全速趕點
    pub fn fastest(&self) -> Option<Best> {
        let drive = Drive { cruise: self.p.vmax, hold: self.p.vmax, coast: self.length };
        Some(Best { drive, trip: self.run(&drive)? })
    }

    /// 比較的基準：加速、定速、煞車，不惰行；定速多少由行車時間決定
    pub fn baseline(&self, time: f64) -> Option<Best> {
        let of = |v: f64| Drive { cruise: v, hold: v, coast: self.length };
        let late = |v: f64| self.run(&of(v)).map_or(f64::INFINITY, |t| t.time) - time;
        let v = root(late, 1.0, self.p.vmax)?;
        Some(Best { drive: of(v), trip: self.run(&of(v))? })
    }

    /// 固定這個定速，把惰行的起點調到剛好用完時間；定速太低、怎麼開都來不及就是 None
    fn coast_for(&self, cruise: f64, hold: f64, time: f64) -> Option<Best> {
        let mut d = Drive { cruise, hold, coast: self.length };
        // 惰行之前那一段對同一個定速都一樣，先算好每一格的狀態
        let mut path = Vec::with_capacity(CELLS + 1);
        let mut at = Self::START;
        path.push(at);
        while at.cell < CELLS {
            self.cell(&mut at, &d)?;
            path.push(at);
        }
        if at.trip.time > time + 1e-6 {
            return None;
        }
        let from = |coast: f64| {
            let cell = ((coast / self.dx()) as usize).min(CELLS);
            self.finish(path[cell], &Drive { coast, ..d })
        };
        let early = |coast: f64| time - from(coast).map_or(f64::INFINITY, |t| t.time);
        // 先找是哪一格，再在格子裡找
        let (mut lo, mut hi) = (0, CELLS);
        while hi - lo > 1 {
            let mid = (lo + hi) / 2;
            if early(mid as f64 * self.dx()) >= 0.0 { hi = mid } else { lo = mid }
        }
        d.coast = root(|c| -early(c), lo as f64 * self.dx(), hi as f64 * self.dx())?;
        Some(Best { drive: d, trip: from(d.coast)? })
    }

    /// 定速 v 時，下坡放到多快才值得煞車：φ(U) = φ(v) / η，φ(v) = v²·(B + 2Cv)
    fn hold_for(&self, v: f64) -> f64 {
        let phi = |v: f64| v * v * (self.p.davis[1] + 2.0 * self.p.davis[2] * v);
        let want = phi(v) / self.regen.max(1e-9);
        if phi(self.p.vmax) <= want {
            return self.p.vmax;
        }
        let (mut lo, mut hi) = (v, self.p.vmax);
        for _ in 0..30 {
            let mid = (lo + hi) * 0.5;
            if phi(mid) < want { lo = mid } else { hi = mid }
        }
        hi
    }

    /// 行車時間 `time` 之內最省電的開法
    pub fn solve(&self, time: f64) -> Option<Best> {
        let base = self.baseline(time)?;
        let mut best = base;
        let steep = (0..CELLS).any(|i| self.drag(i, base.drive.cruise * base.drive.cruise * 0.5) < 0.0);
        for release in [false, true] {
            if release && !steep {
                break;
            }
            let hold = |v: f64| if release { self.hold_for(v) } else { v };
            // 下坡放快會省時間，定速可以比基準低
            let low = if release { base.drive.cruise * 0.7 } else { base.drive.cruise };
            let mut value = |v: f64| {
                let Some(b) = self.coast_for(v, hold(v), time) else { return f64::INFINITY };
                let e = self.energy(&b.trip);
                if e < self.energy(&best.trip) {
                    best = b;
                }
                e
            };
            const GRID: usize = 12;
            let step = (self.p.vmax - low) / GRID as f64;
            if step < 1e-6 {
                continue;
            }
            let mut top = (0, f64::INFINITY);
            for n in 0..=GRID {
                let e = value(low + n as f64 * step);
                if e < top.1 {
                    top = (n, e);
                }
            }
            // 黃金分割
            let (mut a, mut b) = (low + (top.0 as f64 - 1.0).max(0.0) * step, (low + (top.0 as f64 + 1.0) * step).min(self.p.vmax));
            const R: f64 = 0.618_033_988_749_895;
            let (mut c, mut d) = (b - R * (b - a), a + R * (b - a));
            let (mut fc, mut fd) = (value(c), value(d));
            for _ in 0..14 {
                if fc <= fd {
                    (b, d, fd) = (d, c, fc);
                    c = b - R * (b - a);
                    fc = value(c);
                } else {
                    (a, c, fc) = (c, d, fd);
                    d = a + R * (b - a);
                    fd = value(d);
                }
            }
        }
        Some(best)
    }

    /// 開始煞車的位置與那時的速度（m、m/s）；不用煞車就是終點。落在格子中間時，用惰行線跟煞車線的交點
    pub fn brake_point(&self, d: &Drive) -> (f64, f64) {
        let v = self.speeds(d);
        let k = |i: usize| v[i] * v[i] * 0.5;
        let Some(at) = (0..v.len()).rev().take_while(|i| k(*i) >= self.stop[*i] - 1e-6).last() else { return (self.length, 0.0) };
        if at == 0 || at + 1 >= v.len() {
            return (at as f64 * self.dx(), v[at]);
        }
        let slope = (self.stop[at - 1] - self.stop[at]) / self.dx();
        let drop = if d.coast < at as f64 * self.dx() { self.drag(at - 1, k(at - 1)) } else { 0.0 };
        let into = ((self.stop[at - 1] - k(at - 1)) / (slope - drop).max(1e-9)).clamp(0.0, self.dx());
        ((at - 1) as f64 * self.dx() + into, (2.0 * (k(at - 1) - drop * into)).max(0.0).sqrt())
    }
}

/// f 由大到小穿過 0 的地方，回傳 f ≤ 0 的那一邊；hi 那一端就 > 0 表示沒有解
fn root(f: impl Fn(f64) -> f64, mut lo: f64, mut hi: f64) -> Option<f64> {
    let (mut fl, mut fh) = (f(lo), f(hi));
    // 剛好全速才趕得上：時間差在百萬分之一秒內算趕得上
    if fh > 0.0 {
        return (fh < 1e-6).then_some(hi);
    }
    if fl <= 0.0 {
        return Some(lo);
    }
    for n in 0..60 {
        // 割線法收得快；每三次對分一次，避免卡在同一邊
        let mid = if n % 3 == 2 || !fl.is_finite() { (lo + hi) * 0.5 } else { (lo + (hi - lo) * fl / (fl - fh)).clamp(lo, hi) };
        let v = f(mid);
        if v > 0.0 {
            (lo, fl) = (mid, v)
        } else {
            (hi, fh) = (mid, v)
        }
        if fh > -1e-7 || hi - lo < 1e-9 {
            break;
        }
    }
    Some(hi)
}
