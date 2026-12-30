//! 快慢車混跑：慢車在中間站進側線，讓後面的快車從正線通過。
//!
//! 車怎麼動、怎麼跟車沿用 `motion.rs` 與準移動閉塞；這裡多了道岔與進路：
//! 每個中間站前後各一組道岔，一次只鎖給一班車，車尾離開、解鎖、（要換方向就）轉轍之後才輪到下一班。
//! 進路沒鎖好，許可就只到道岔前面，所以「超車」一定是真的有軌道可以走。

use crate::headway::SLACK;
use crate::motion::{Braking, DT, Limits, State, reaction_distance, step_with};
use crate::params::{INPUTS, MAX_TRAINS, PRESETS, Params};
use crate::signal::{Grid, Mode, grid};

/// 輸入：慢車 32 格、快車 32 格（路線與號誌一律用慢車那份），再加這些
pub const EXTRA: usize = 16;
/// `mixed_scenario` 的輸入個數
pub const MIXED_INPUTS: usize = INPUTS * 2 + EXTRA;
/// 這一格是 1：不逐對挑最好的，改成每一站都給軌跡（網頁拖拉用）
pub const EVERY: usize = INPUTS * 2 + 12;
/// 車進彎股時比限速再慢這麼多（m/s）、提早幾公尺減到，留給每一步的誤差
const DIVERGE_TRIM: f64 = 0.05;
const DIVERGE_EARLY: f64 = 2.0;
const MAX_STEPS: usize = 120_000;

/// 慢車的車種編號
pub const SLOW: usize = 0;
/// 快車的車種編號
pub const FAST: usize = 1;

/// 把兩段常數接起來
const fn joined<const A: usize, const B: usize, const N: usize>(a: [f64; A], b: [f64; B], mut out: [f64; N], at: usize) -> [f64; N] {
    let mut i = 0;
    while i < A {
        out[at + i] = a[i];
        i += 1;
    }
    i = 0;
    while i < B {
        out[at + A + i] = b[i];
        i += 1;
    }
    out
}

/// 示範用的快車：【假設】，不是任何一型車的實際值（MODEL.md「快慢車待避」）
const EXPRESS: [f64; INPUTS] = [
    400.0, 240.0, 130.0, 0.6, 5000.0, 3.0, 0.1, 0.0125, 0.67, 0.67, 130.0, 0.8, 0.0, 5.0, 6000.0, 60.0, 10.0, 300.0, 7.0, 180.0, 1.0, 100.0, 1.0, 4.0, 1.0,
    200.0, 50.0, 2000.0, 3.0, 60.0, 500.0, 140.0,
];

/// 示範情境：慢車是 EMU900、6 站，慢快相間 6 班、每 4 分鐘一班，快車只停終點，第 1 班慢車晚 1 分鐘出發
pub const DEMO: [f64; MIXED_INPUTS] = {
    let mut slow = PRESETS[1];
    slow[13] = 6.0;
    let extra = [240.0, 6.0, 42.0, 0.0, 0.0, 60.0, 45.0, 80.0, 5.0, 8.0, 500.0, 500.0, 0.0, 0.0, 0.0, 0.0];
    joined(EXPRESS, extra, joined(slow, [], [0.0; MIXED_INPUTS], 0), INPUTS)
};

/// 快慢車混跑的線路
pub struct Line {
    /// 慢車、快車
    pub kind: [Params; 2],
    /// 慢車、快車各自的煞停距離表
    pub brk: [Braking; 2],
    /// 停靠站：第 k 個 bit 是第 k 站（終點一定停）
    pub stops: [u32; 2],
    /// 號誌分段
    pub grid: Grid,
    /// 車站數
    pub stations: usize,
    /// 站距（m）
    pub spacing: f64,
    /// 彎股限速 m/s、道岔區段多長、車尾離開後多久解鎖、轉轍要多久
    pub diverge: f64,
    /// 道岔區段的長度（m）
    pub zone: f64,
    /// 車尾離開後多久解鎖（秒）
    pub release: f64,
    /// 轉轍器扳動時間（秒）
    pub throw: f64,
    /// 延誤的權重：一班慢車、一班快車幾位乘客
    pub weight: [f64; 2],
    /// 停車點到進站道岔終點、到出站道岔起點
    back: f64,
    front: f64,
}

/// 一個快慢車待避情境
pub struct Case {
    /// 線路
    pub line: Line,
    /// 照發車順序，每班是慢車還是快車
    pub kinds: Vec<usize>,
    /// 班距（秒）
    pub headway: f64,
    /// 第幾班車誤點
    pub late: usize,
    /// 誤點幾秒
    pub late_by: f64,
}

/// 道岔區段 [from, to]，車頭方向由小到大
#[derive(Clone, Copy, Debug)]
pub struct Zone {
    /// 區段起點（m）
    pub from: f64,
    /// 區段終點（m）
    pub to: f64,
}

fn clamp(v: f64, lo: f64, hi: f64) -> f64 {
    if v.is_nan() { lo } else { v.clamp(lo, hi) }
}

impl Case {
    /// 把輸入陣列收進合理範圍後建立情境
    pub fn from_input(input: &[f64; MIXED_INPUTS]) -> Self {
        let part = |from: usize| {
            let mut a = [0.0; INPUTS];
            a.copy_from_slice(&input[from..from + INPUTS]);
            // 開太慢、站距太長會模擬很久：混跑的範圍收窄一點
            a[2] = clamp(a[2], 40.0, 350.0);
            a[14] = clamp(a[14], 2000.0, 40_000.0);
            Params::from_input(&a)
        };
        let x = &input[INPUTS * 2..];
        let (mut slow, mut fast) = (part(0), part(INPUTS));
        let n = clamp(x[1], 2.0, MAX_TRAINS as f64) as usize;
        let bits = clamp(x[2], 0.0, 1023.0) as u32;
        let zone = clamp(x[7], 20.0, 400.0);
        let longest = slow.length.max(fast.length);
        let back = longest + slow.margin + 20.0;
        let front = slow.margin + 10.0;
        // 前一站的出站道岔到下一站的進站道岔之間，至少要放得下一列車
        slow.spacing = slow.spacing.max(back + front + 2.0 * zone + longest + 3.0 * slow.margin);
        (fast.stations, fast.spacing, fast.margin, fast.block_quasi) = (slow.stations, slow.spacing, slow.margin, slow.block_quasi);
        (fast.t_update, fast.t_onboard, fast.grade) = (slow.t_update, slow.t_onboard, slow.grade);
        let last = 1u32 << (slow.stations - 1);
        let line = Line {
            brk: [Braking::new(&slow), Braking::new(&fast)],
            stops: [u32::MAX, clamp(x[3], 0.0, 255.0) as u32 | last],
            grid: grid(&slow, Mode::Quasi),
            stations: slow.stations,
            spacing: slow.spacing,
            diverge: clamp(x[6], 15.0, 200.0) / 3.6,
            zone,
            release: clamp(x[8], 0.0, 120.0),
            throw: clamp(x[9], 0.0, 120.0),
            weight: [clamp(x[10], 0.0, 5000.0), clamp(x[11], 0.0, 5000.0)],
            back,
            front,
            kind: [slow, fast],
        };
        Self {
            line,
            kinds: (0..n).map(|i| if bits >> i & 1 == 1 { FAST } else { SLOW }).collect(),
            headway: clamp(x[0], 60.0, 3600.0),
            late: clamp(x[4], 0.0, (n - 1) as f64) as usize,
            late_by: clamp(x[5], 0.0, 3600.0),
        }
    }

    /// 可以待避的車：後面緊跟著一班快車的慢車
    pub fn pairs(&self) -> Vec<usize> {
        (1..self.kinds.len()).filter(|i| self.kinds[i - 1] == SLOW && self.kinds[*i] == FAST).map(|i| i - 1).collect()
    }
}

impl Line {
    /// 第 `k` 站的位置（m）
    pub fn at(&self, k: usize) -> f64 {
        k as f64 * self.spacing
    }
    /// 第 `k` 站進站端的道岔區段
    pub fn entry(&self, k: usize) -> Zone {
        let to = self.at(k) - self.back;
        Zone { from: to - self.zone, to }
    }
    /// 第 `k` 站出站端的道岔區段
    pub fn exit(&self, k: usize) -> Zone {
        let from = self.at(k) + self.front;
        Zone { from, to: from + self.zone }
    }
    fn margin(&self) -> f64 {
        self.kind[SLOW].margin
    }
    fn stops_at(&self, kind: usize, k: usize) -> bool {
        self.stops[kind] >> k & 1 == 1
    }
    /// 從第 `from` 站起第一個要停的站；沒有就是站數
    fn next_stop(&self, kind: usize, from: usize) -> usize {
        (from..self.stations).find(|k| self.stops_at(kind, *k)).unwrap_or(self.stations)
    }
    /// 一班車往前走一步：下一個停車點、許可終點、最高速度、側線的限速都不能超過
    fn drive(&self, kind: usize, side: usize, s: State, stop: f64, authority: f64) -> State {
        let (p, brk) = (&self.kind[kind], &self.brk[kind]);
        let slow_to = self.diverge.min(p.vmax) - DIVERGE_TRIM;
        let cap = if self.on_side(kind, side, s.x + DIVERGE_EARLY) { slow_to } else { p.vmax };
        let before = if side > 0 { self.entry(side).from - DIVERGE_EARLY } else { f64::NEG_INFINITY };
        let also = |n: &State| s.x >= before || n.x + brk.distance_to(p, n.v, n.a, slow_to) <= before;
        // 已經在定速（差不到 1 mm/s）而且下一步還不用煞車：直接照原速走，不用試各種加速度
        if (0.0..1e-3).contains(&(cap - s.v)) && s.a.abs() < 1e-2 {
            let n = State { x: s.x + s.v * DT, v: s.v, a: 0.0 };
            let reach = n.x + brk.distance(p, n.v, 0.0);
            if also(&n) && reach <= stop && reach + reaction_distance(p, p.t_onboard, n.v, 0.0) <= authority {
                return n;
            }
        }
        step_with(p, brk, s, &Limits { cap, stop, authority, reaction: p.t_onboard }, also)
    }
    fn end(&self) -> f64 {
        self.at(self.stations - 1) + self.kind[SLOW].length.max(self.kind[FAST].length) + self.margin() + 50.0
    }
    /// 車頭在 x、走側線進第 k 站的車，現在是不是受彎股限速（車頭進道岔到車尾離開出站道岔）
    pub fn on_side(&self, kind: usize, k: usize, x: f64) -> bool {
        k > 0 && x > self.entry(k).from && x - self.kind[kind].length < self.exit(k).to
    }
}

/// 每班車在哪一站待避（0 是不待避）
pub type Plan = Vec<usize>;

struct Switch {
    k: usize,
    zone: Zone,
    entry: bool,
    /// 照順序輪到誰
    queue: Vec<usize>,
    turn: usize,
    ready: f64,
}

/// 混跑模擬裡的一班車
#[derive(Clone)]
pub struct Train {
    /// 車種：`SLOW` 或 `FAST`
    pub kind: usize,
    /// 在哪一站走側線
    pub side: usize,
    /// 目前的運動狀態
    pub state: State,
    /// 是否已經進入線上
    pub present: bool,
    /// 是否已經開出模型
    pub gone: bool,
    /// 下一個停的站
    pub next: usize,
    leave: f64,
    /// 這一步的許可終點
    pub limit: f64,
    /// 每一站的到、離站時刻；不停的站是 NaN
    pub arrive: Vec<f64>,
    /// 每一站的離站時刻（秒）；不停的站是 NaN
    pub depart: Vec<f64>,
}

impl Train {
    /// 車尾位置（m）
    pub fn tail(&self, l: &Line) -> f64 {
        if self.gone {
            f64::INFINITY
        } else if self.present {
            self.state.x - l.kind[self.kind].length
        } else {
            f64::NEG_INFINITY
        }
    }
}

/// 出第 k 站之後的先後順序：待避的那一對對調
fn order_after(kinds: &[usize], plan: &Plan, k: usize) -> Vec<usize> {
    let mut order: Vec<usize> = (0..kinds.len()).collect();
    for (i, side) in plan.iter().enumerate() {
        if (1..=k).contains(side) {
            order.swap(i, i + 1);
        }
    }
    order
}

fn switches(l: &Line, kinds: &[usize], plan: &Plan) -> Vec<Switch> {
    (1..l.stations - 1)
        .flat_map(|k| {
            [(true, l.entry(k), k - 1), (false, l.exit(k), k)].map(|(entry, zone, o)| Switch {
                k,
                zone,
                entry,
                queue: order_after(kinds, plan, o),
                turn: 0,
                ready: 0.0,
            })
        })
        .collect()
}

/// 最早什麼時候可以從起點開、從待避站開（不待避的車第二個沒有用）
pub type Start = (f64, f64);

/// 模擬一次。`starts` 照發車順序。每一步之後呼叫 `watch`；有車沒跑完就回傳 None
pub fn simulate(l: &Line, kinds: &[usize], plan: &Plan, starts: &[Start], mut watch: impl FnMut(f64, &[Train])) -> Option<Vec<Train>> {
    simulate_while(l, kinds, plan, starts, |t, trains| {
        watch(t, trains);
        true
    })
}

/// 同上，`watch` 回傳 false 就不用再算下去（回傳 None）
fn simulate_while(l: &Line, kinds: &[usize], plan: &Plan, starts: &[Start], mut watch: impl FnMut(f64, &[Train]) -> bool) -> Option<Vec<Train>> {
    let n = kinds.len();
    // 待避的一定是緊跟著一班快車的慢車，而且要在中間站
    let valid = |i: usize| plan[i] == 0 || (plan[i] < l.stations - 1 && kinds[i] == SLOW && kinds.get(i + 1) == Some(&FAST));
    if plan.len() != n || starts.len() != n || !(0..n).all(valid) {
        return None;
    }
    let update = l.kind[SLOW].t_update;
    let lag = (update / DT).ceil() as usize;
    let delay = lag as f64 * DT;
    let end = l.end();
    let mut trains: Vec<Train> = kinds
        .iter()
        .zip(plan)
        .map(|(&kind, &side)| Train {
            kind,
            side,
            state: State::default(),
            present: false,
            gone: false,
            next: l.next_stop(kind, 1),
            leave: 0.0,
            limit: 0.0,
            arrive: vec![f64::NAN; l.stations],
            depart: vec![f64::NAN; l.stations],
        })
        .collect();
    let mut tails = vec![f64::NEG_INFINITY; (lag + 1) * n];
    let mut zones = switches(l, kinds, plan);
    // 側線什麼時候可以再放下一班進來
    let mut siding = vec![0.0f64; l.stations];
    for i in 0..MAX_STEPS {
        let t = i as f64 * DT;
        let slot = i % (lag + 1);
        for (k, tr) in trains.iter().enumerate() {
            tails[slot * n + k] = tr.tail(l);
        }
        let seen = &tails[(slot + 1) % (lag + 1) * n..][..n];
        for z in &mut zones {
            let Some(&user) = z.queue.get(z.turn) else { continue };
            if trains[user].tail(l) < z.zone.to {
                continue;
            }
            // 車尾清空：解鎖，下一班要走另一邊的話再加轉轍
            let side = trains[user].side == z.k;
            z.turn += 1;
            let turn = z.queue.get(z.turn).is_some_and(|u| (trains[*u].side == z.k) != side);
            z.ready = t + l.release + if turn { l.throw } else { 0.0 } + delay;
            if side {
                siding[z.k] = if z.entry { f64::INFINITY } else { t + l.release + delay };
            }
        }
        for k in 0..n {
            if trains[k].gone {
                continue;
            }
            if !trains[k].present {
                let blocked = k > 0 && (!trains[k - 1].present || seen[k - 1] < l.margin());
                if t < starts[k].0 || blocked {
                    continue;
                }
                trains[k].present = true;
                trains[k].arrive[0] = starts[k].0;
            }
            let me = &trains[k];
            let (kind, side, x) = (me.kind, me.side, me.state.x);
            let p = &l.kind[kind];
            let stop = if me.next < l.stations { l.at(me.next) } else { f64::INFINITY };
            let mut limit = f64::INFINITY;
            if me.next < l.stations {
                // 前車：同一條軌道上、車尾在我前面的那一些
                for (j, other) in trains.iter().enumerate() {
                    let tail = seen[j];
                    if j == k || !tail.is_finite() || tail < x {
                        continue;
                    }
                    let beside = |s: usize| s > 0 && tail >= l.entry(s).to && tail < l.exit(s).to;
                    // 我或它在這一站走側線：兩條軌道分開了，由道岔與側線的鎖把關，不看正線的閉塞
                    if beside(side) || beside(other.side) {
                        continue;
                    }
                    limit = limit.min(l.grid.cleared(tail).map_or(x, |b| l.grid.at(b) - l.margin()));
                }
                for z in &zones {
                    let locked = z.queue.get(z.turn) == Some(&k) && t >= z.ready && !(z.entry && side == z.k && t < siding[z.k]);
                    if !locked && !z.queue[..z.turn].contains(&k) {
                        limit = limit.min(z.zone.from - l.margin());
                    }
                }
            }
            let tr = &mut trains[k];
            tr.limit = limit;
            if t < tr.leave {
                tr.state.a = 0.0;
            } else {
                let was = tr.state;
                tr.state = l.drive(kind, side, was, stop, if limit >= stop - SLACK { f64::INFINITY } else { limit });
                if was.v == 0.0 && tr.state.v > 0.0 {
                    let at = (0..tr.next).rev().find(|s| tr.arrive[*s].is_finite()).unwrap_or(0);
                    if tr.depart[at].is_nan() {
                        tr.depart[at] = t;
                    }
                }
                if tr.state.v == 0.0 && stop - tr.state.x < 20.0 && tr.next < l.stations {
                    tr.arrive[tr.next] = t + DT;
                    tr.leave = t + DT + p.dwell;
                    if side > 0 && tr.next == side {
                        tr.leave = tr.leave.max(starts[k].1);
                    }
                    tr.next = l.next_stop(kind, tr.next + 1);
                }
            }
            tr.gone = tr.state.x >= end;
        }
        if !watch(t, &trains) {
            return None;
        }
        if trains.iter().all(|tr| tr.gone) {
            return Some(trains);
        }
    }
    None
}

/// 一班車自己跑：第 0 筆是時刻 0
pub struct Solo {
    /// 車種：`SLOW` 或 `FAST`
    pub kind: usize,
    /// 在哪一站走側線
    pub side: usize,
    /// 每一步的運動狀態
    pub states: Vec<State>,
    /// 每一站的到站時刻（秒）
    pub arrive: Vec<f64>,
    /// 每一站的離站時刻（秒）
    pub depart: Vec<f64>,
}

/// 前面沒有別的車、進路永遠是通的；待避的車停最短時間就開
pub fn solo(l: &Line, kind: usize, side: usize) -> Option<Solo> {
    let (mut s, mut next, mut leave) = (State::default(), l.next_stop(kind, 1), 0.0);
    let mut out = Solo { kind, side, states: vec![s], arrive: vec![f64::NAN; l.stations], depart: vec![f64::NAN; l.stations] };
    (out.arrive[0], out.depart[0]) = (0.0, 0.0);
    for i in 0..MAX_STEPS {
        let t = i as f64 * DT;
        let stop = if next < l.stations { l.at(next) } else { f64::INFINITY };
        if t < leave {
            s.a = 0.0;
        } else {
            s = l.drive(kind, side, s, stop, f64::INFINITY);
            if s.v == 0.0 && stop - s.x < 20.0 && next < l.stations {
                leave = t + DT + l.kind[kind].dwell;
                (out.arrive[next], out.depart[next]) = (t + DT, leave);
                next = l.next_stop(kind, next + 1);
            }
        }
        out.states.push(s);
        if s.x >= l.end() {
            return Some(out);
        }
    }
    None
}

/// 兩種延誤：到終點晚幾秒的總和；每班乘客數 × 各停靠站平均晚幾秒的總和
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cost {
    /// 到終點晚幾秒的總和
    pub trains: f64,
    /// 乘客數乘上平均晚幾秒的總和
    pub riders: f64,
}

/// 每班車比「前面都沒有車、準時開」晚多少。`free` 是慢車、快車自己走正線的紀錄
pub fn cost(c: &Case, free: &[Solo; 2], done: &[Train]) -> Cost {
    let mut out = Cost { trains: 0.0, riders: 0.0 };
    for (i, tr) in done.iter().enumerate() {
        let late = |k: usize| Some(tr.arrive[k] - (i as f64 * c.headway + free[tr.kind].arrive[k])).filter(|v| v.is_finite());
        // 還沒到的站先不算：跑到一半時就是最後結果的下限
        let served = (1..c.line.stations).filter(|k| c.line.stops_at(tr.kind, *k)).count() as f64;
        out.trains += late(c.line.stations - 1).unwrap_or(0.0);
        out.riders += c.line.weight[tr.kind] * (1..c.line.stations).filter_map(late).sum::<f64>() / served;
    }
    out
}

/// 照班表開；待避的車等快車過去、進路排好就開
pub fn starts(c: &Case) -> Vec<Start> {
    (0..c.kinds.len()).map(|i| (i as f64 * c.headway + if i == c.late { c.late_by } else { 0.0 }, 0.0)).collect()
}

/// 全部的車都在同一站待避（0 是都不待避）
pub fn uniform(c: &Case, station: usize) -> Plan {
    let pairs = c.pairs();
    (0..c.kinds.len()).map(|i| if pairs.contains(&i) { station } else { 0 }).collect()
}

/// 待避站的搜尋結果
pub struct Search {
    /// 第 0 個是不待避，之後是每一個中間站；跑不完的是 None
    pub uniform: Vec<Option<Cost>>,
    /// 找到的最好方案
    pub best: Plan,
    /// 最好方案的延誤；跑不完是 `None`
    pub cost: Option<Cost>,
}

/// 先比「大家都在同一站待避」，再從最好的兩個出發，一對一對換站，換到不會更好為止。
/// 只有一兩對時全部的組合都試；三對以上逐對換站是啟發式，不保證是全部組合裡最好的（測試拿窮舉比過差多少）
pub fn search(c: &Case, free: &[Solo; 2]) -> Search {
    let starts = starts(c);
    let run = |plan: &Plan| simulate(&c.line, &c.kinds, plan, &starts, |_, _| ()).map(|t| cost(c, free, &t));
    let score = |v: &Option<Cost>| v.map_or(f64::INFINITY, |v| v.riders);
    let stations = c.line.stations - 1;
    let all: Vec<Option<Cost>> = (0..stations).map(|k| run(&uniform(c, k))).collect();
    let mut order: Vec<usize> = (0..stations).collect();
    order.sort_by(|a, b| score(&all[*a]).total_cmp(&score(&all[*b])));
    let (mut best, mut value) = (uniform(c, order[0]), all[order[0]]);
    // 已經比最好的多，就不用跑完（多留一點：到站時刻只準到一步，延誤可能是負零點幾秒）
    let spare = c.line.weight[SLOW].max(c.line.weight[FAST]) * c.kinds.len() as f64;
    let beats = |plan: &Plan, than: &Option<Cost>| {
        let (mut step, top) = (0usize, score(than));
        let done = simulate_while(&c.line, &c.kinds, plan, &starts, |_, trains| {
            step += 1;
            !step.is_multiple_of(200) || cost(c, free, trains).riders <= top + spare
        });
        done.map(|t| cost(c, free, &t)).filter(|v| v.riders < top - 1e-6)
    };
    let pairs = c.pairs();
    if let [a, b] = pairs[..] {
        for (i, j) in (0..stations * stations).map(|n| (n / stations, n % stations)).filter(|(i, j)| i != j) {
            let mut plan = uniform(c, 0);
            (plan[a], plan[b]) = (i, j);
            if let Some(v) = beats(&plan, &value) {
                (best, value) = (plan, Some(v));
            }
        }
    } else if pairs.len() > 2 {
        for &from in order.iter().take(2) {
            let (mut here, mut now) = (uniform(c, from), all[from]);
            let mut better = true;
            while better {
                better = false;
                for &i in &pairs {
                    for k in 0..stations {
                        if k == here[i] {
                            continue;
                        }
                        let mut plan = here.clone();
                        plan[i] = k;
                        if let Some(v) = beats(&plan, &now) {
                            (here, now, better) = (plan, Some(v), true);
                        }
                    }
                }
            }
            if score(&now) < score(&value) {
                (best, value) = (here, now);
            }
        }
    }
    Search { uniform: all, best, cost: value }
}

// ── 時刻表壓縮：順序、待避站、行車時間都不變，把每班車往前推到剛好不影響

/// 一段路要在 [from, to] 之間歸這班車（時刻以這班車開車為 0）
type Span = (f64, f64);
const NONE: Span = (f64::INFINITY, f64::NEG_INFINITY);

/// 一班車佔用的東西。待避的車切成兩段（進側線、出側線），中間等多久可以變
struct Part {
    side: usize,
    blocks: Vec<Span>,
    /// 車尾過每一站進站道岔的時刻、那組道岔在第幾段閉塞
    past: Vec<f64>,
    split: Vec<usize>,
    entry: Vec<Span>,
    exit: Vec<Span>,
    /// 側線：進來的那一段只有開始，出去的那一段只有結束
    siding: Span,
}

impl Solo {
    fn passes(&self, x: f64) -> f64 {
        let i = self.states.partition_point(|s| s.x < x);
        if i == 0 {
            return 0.0;
        }
        let Some(b) = self.states.get(i) else { return self.states.len() as f64 * DT };
        let a = self.states[i - 1];
        (i as f64 - 1.0 + (x - a.x) / (b.x - a.x).max(1e-9)) * DT
    }

    fn parts(&self, l: &Line) -> Vec<Part> {
        let p = &l.kind[self.kind];
        let last = l.at(l.stations - 1);
        let update = (p.t_update / DT).ceil() * DT;
        let blocks = l.grid.ahead(last + l.margin() - SLACK) + 1;
        // 每一刻需要前面空到哪裡；往前看一步，因為車動之前就要先有許可
        let mut need: Vec<f64> = Vec::with_capacity(self.states.len());
        let mut top = 0.0f64;
        for (i, s) in self.states.iter().enumerate() {
            let t = i as f64 * DT;
            let next = (1..l.stations).find(|k| self.arrive[*k] > t).map_or(last, |k| l.at(k));
            let mut end = (s.x + l.brk[self.kind].distance(p, s.v, s.a) + reaction_distance(p, p.t_onboard, s.v, s.a)).min(next);
            // 停著準備開：許可要放得到 20 公尺以外才會動
            if (0..l.stations - 1).any(|k| self.depart[k] <= t + DT && self.depart[k] + DT > t) {
                end = end.max(s.x + 20.0);
            }
            top = top.max(end);
            need.push(top);
        }
        let since = |x: f64| (need.partition_point(|n| *n <= x) as f64 - 1.0) * DT;
        let tail = |x: f64| self.passes(x + p.length);
        let spans = |entry: bool| -> Vec<Span> {
            (0..l.stations)
                .map(|k| {
                    if k == 0 || k + 1 == l.stations {
                        return NONE;
                    }
                    let z = if entry { l.entry(k) } else { l.exit(k) };
                    (since(z.from - l.margin()) - update, tail(z.to) + l.release)
                })
                .collect()
        };
        let block = |b: usize| -> Span {
            let from = if b == 0 { f64::NEG_INFINITY } else { l.grid.at(b - 1) };
            let start = if b == 0 { -update } else { since(from - l.margin() + SLACK) - update };
            (start, tail(l.grid.at(b)))
        };
        let past = (0..l.stations).map(|k| if k == 0 { 0.0 } else { tail(l.entry(k).to) }).collect::<Vec<_>>();
        let split = (0..l.stations).map(|k| if k == 0 { 0 } else { l.grid.ahead(l.entry(k).to) }).collect::<Vec<_>>();
        let mut whole = Part {
            past: past.clone(),
            split: split.clone(),
            side: 0,
            blocks: (0..blocks).map(block).collect(),
            entry: spans(true),
            exit: spans(false),
            siding: NONE,
        };
        if self.side == 0 {
            return vec![whole];
        }
        let k = self.side;
        whole.side = k;
        let mut second = Part { past, split, side: k, blocks: vec![NONE; blocks], entry: vec![NONE; l.stations], exit: vec![NONE; l.stations], siding: NONE };
        let clear = tail(l.entry(k).to);
        for b in 0..blocks {
            let (from, to) = (if b == 0 { f64::NEG_INFINITY } else { l.grid.at(b - 1) }, l.grid.at(b));
            if from < l.entry(k).to {
                // 車尾離開進站道岔之後就不在正線上
                whole.blocks[b].1 = whole.blocks[b].1.min(clear);
            } else {
                let keep = whole.blocks[b];
                whole.blocks[b] = NONE;
                if to > l.at(k) + l.margin() + SLACK {
                    second.blocks[b] = keep;
                }
            }
        }
        for j in k..l.stations {
            if j > k {
                second.entry[j] = std::mem::replace(&mut whole.entry[j], NONE);
            }
            second.exit[j] = std::mem::replace(&mut whole.exit[j], NONE);
        }
        whole.siding = (whole.entry[k].0, f64::INFINITY);
        second.siding = (f64::INFINITY, second.exit[k].1);
        vec![whole, second]
    }
}

/// 後面那一段最少要比前面那一段晚幾秒
fn apart(l: &Line, a: &Part, b: &Part) -> f64 {
    let gap = |x: Span, y: Span| if x.1 == f64::NEG_INFINITY || y.0 == f64::INFINITY { f64::NEG_INFINITY } else { x.1 - y.0 };
    // 走不同軌道進同一站：前車車尾過了進站道岔，後車就能進那一段閉塞
    let apart_at = |n: usize| (a.side != b.side).then(|| [a.side, b.side].into_iter().find(|k| *k > 0 && a.split[*k] == n)).flatten();
    let mut worst = f64::NEG_INFINITY;
    for (n, (x, y)) in a.blocks.iter().zip(&b.blocks).enumerate() {
        let end = apart_at(n).map_or(x.1, |k| x.1.min(a.past[k]));
        worst = worst.max(gap((x.0, end), *y));
    }
    for k in 1..l.stations - 1 {
        let turn = if (a.side == k) == (b.side == k) { 0.0 } else { l.throw };
        worst = worst.max(gap(a.entry[k], b.entry[k]) + turn).max(gap(a.exit[k], b.exit[k]) + turn);
    }
    if a.side == b.side && a.side > 0 && a.siding.1.is_finite() && b.siding.0.is_finite() {
        worst = worst.max(gap(a.siding, b.siding));
    }
    worst
}

/// 算過的車種與待避站：佔用的東西、自己跑時從待避站開的時刻
#[derive(Default)]
pub struct Paths(Vec<(usize, usize, Vec<Part>, f64)>);

impl Paths {
    fn find(&self, kind: usize, side: usize) -> Option<(&[Part], f64)> {
        self.0.iter().find(|(a, b, ..)| (*a, *b) == (kind, side)).map(|v| (&v.2[..], v.3))
    }
}

/// 壓縮後每班車從起點、從待避站開車的時刻
pub fn compress(l: &Line, paths: &mut Paths, kinds: &[usize], plan: &Plan) -> Option<Vec<Start>> {
    for (&kind, &side) in kinds.iter().zip(plan) {
        if paths.find(kind, side).is_none() {
            let run = solo(l, kind, side)?;
            paths.0.push((kind, side, run.parts(l), run.depart[side]));
        }
    }
    let mut placed: Vec<(&Part, f64)> = Vec::new();
    let mut out = vec![(0.0, 0.0); kinds.len()];
    let earliest = |placed: &[(&Part, f64)], part: &Part, from: f64| placed.iter().map(|(q, at)| at + apart(l, q, part)).fold(from, f64::max);
    let mut waiting: Option<(&Part, f64, f64)> = None;
    for i in 0..kinds.len() {
        let (mine, leave) = paths.find(kinds[i], plan[i])?;
        // 快車不能比慢車早開；第一段放好之後，待避的第二段要等快車放好才能放
        let from = if i > 0 { out[i - 1].0 } else { 0.0 };
        out[i].0 = earliest(&placed, &mine[0], from);
        placed.push((&mine[0], out[i].0));
        if let Some((part, from, leave)) = waiting.take() {
            let at = earliest(&placed, part, from);
            out[i - 1].1 = at + leave;
            placed.push((part, at));
        }
        waiting = mine.get(1).map(|p| (p, out[i].0, leave));
    }
    Some(out)
}

/// 容量佔用的計算結果
#[derive(Clone, Copy, Debug)]
pub struct Occupancy {
    /// 這一組車壓縮後佔用幾秒（到下一組的第一班可以開為止）、佔用率
    pub seconds: f64,
    /// 佔用率
    pub rate: f64,
    /// 只跑慢車時的最小間隔、多跑一班快車等於少跑幾班慢車（沒有快車時是 0）
    pub slow_only: f64,
    /// 多跑一班快車等於少跑幾班慢車
    pub slow_lost: f64,
}

/// 容量利用率：把整組車重複一次，看下一組的第一班最早什麼時候能開，再除以時刻表裡這一組占的時間
pub fn occupancy(c: &Case, paths: &mut Paths, plan: &Plan) -> Option<Occupancy> {
    let twice = |v: &[usize]| [v, v].concat();
    let n = c.kinds.len();
    let seconds = compress(&c.line, paths, &twice(&c.kinds), &twice(plan))?[n].0;
    let slow_only = compress(&c.line, paths, &[SLOW, SLOW], &vec![0, 0])?[1].0;
    let fast = c.kinds.iter().filter(|k| **k == FAST).count();
    let slow_lost = if fast == 0 { 0.0 } else { (seconds / slow_only - (n - fast) as f64) / fast as f64 };
    Some(Occupancy { seconds, rate: seconds / (n as f64 * c.headway), slow_only, slow_lost })
}
