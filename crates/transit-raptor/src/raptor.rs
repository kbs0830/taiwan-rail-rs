//! RAPTOR（Delling、Pajor、Werneck，2012）：一輪多搭一班車，一次算出起點到每一站的最早抵達。
//!
//! 準則是「抵達時間 × 搭幾次車」。只有這兩個準則時，每一輪留一個最早抵達就是完整的 Pareto 集合，
//! 不需要 McRAPTOR 的標籤袋；之後要加第三個準則（票價、步行距離）才需要。
//!
//! 規則：
//! - 標籤是「人在這一站」的時刻。下車或走到之後，要再過這一站的 `change` 才能搭車；起點一開始就在月台上，不用。
//! - 走路可以接走路：建表時先把步行邊補成任兩站的最短路（傳遞閉包），一輪只要走一次。
//! - 跨日：班表照 `days` 平移重複（-1、0、1 天），凌晨還在跑的是前一天的班次。

use crate::net::{DAY, Graph, Stop, Walk};
use std::collections::HashMap;

/// 代表「到不了」的時刻
pub const NEVER: i32 = i32::MAX;
const NONE: u32 = u32::MAX;

#[derive(Clone, Copy)]
pub(crate) struct Time {
    pub(crate) arr: i32,
    pub(crate) dep: i32,
}

/// 停靠站完全一樣、而且後車不會超過前車的一組班次。會超車的拆到另一組
pub(crate) struct Route {
    pub(crate) system: u8,
    /// 停靠順序（連同運具）的編號：同一順序因為超車拆成的幾組共用一個
    pub(crate) line: u32,
    pub(crate) stops: Vec<u32>,
    /// 班次 × 停靠站，班次照時間排
    times: Vec<Time>,
    /// 每一班是 `Graph::trips` 的第幾筆、平移了幾天
    pub(crate) trips: Vec<(u32, i32)>,
}

impl Route {
    pub(crate) fn time(&self, trip: usize, pos: usize) -> Time {
        self.times[trip * self.stops.len() + pos]
    }
    /// 在第 `pos` 站，`ready` 之後最早開的那一班（只看 `below` 之前的）
    pub(crate) fn first(&self, pos: usize, ready: i32, below: usize) -> usize {
        let (mut lo, mut hi) = (0, below);
        while lo < hi {
            let mid = (lo + hi) / 2;
            if self.time(mid, pos).dep < ready { lo = mid + 1 } else { hi = mid }
        }
        lo
    }
}

/// 停靠站的順序（連同運具）→ 走這個順序的（班次, 平移幾天）
type Groups = HashMap<(u8, Vec<u32>), Vec<(u32, i32)>>;

/// 由 `Graph` 建好的查詢索引
pub struct Timetable {
    pub(crate) change: Vec<i32>,
    pub(crate) routes: Vec<Route>,
    /// 每站：經過它的（路線, 第幾站）。環狀線同一站會出現兩次，只留最前面的
    pub(crate) at: Vec<Vec<(u32, u32)>>,
    /// 每一筆班次的停靠順序編號（`Route::line`）
    line_of_trip: Vec<u32>,
    /// 每站直接相連的步行邊（沒有補閉包；多準則查詢要分段算成本）
    pub(crate) direct: Vec<Vec<(u32, i32)>>,
    /// 每站走得到的（站, 秒），已經補成閉包
    walks: Vec<Vec<(u32, i32)>>,
}

/// 任兩站的最短步行。步行邊很稀疏，逐站做一次 Dijkstra
fn closure(n: usize, walks: &[Walk]) -> Vec<Vec<(u32, i32)>> {
    let mut direct = vec![Vec::new(); n];
    for w in walks {
        direct[w.from as usize].push((w.to, w.seconds));
    }
    (0..n)
        .map(|from| {
            let mut best: HashMap<u32, i32> = HashMap::new();
            let mut heap = std::collections::BinaryHeap::from([(std::cmp::Reverse(0), from as u32)]);
            while let Some((std::cmp::Reverse(d), s)) = heap.pop() {
                if best.contains_key(&s) {
                    continue;
                }
                best.insert(s, d);
                heap.extend(direct[s as usize].iter().map(|&(t, w)| (std::cmp::Reverse(d + w), t)));
            }
            let mut out: Vec<_> = best.into_iter().filter(|&(t, _)| t as usize != from).collect();
            out.sort_unstable();
            out
        })
        .collect()
}

impl Timetable {
    /// `days`：班表要重複在哪幾天（0＝當天）。整班都在當天 0 點之前結束的不收
    #[must_use]
    pub fn new(g: &Graph, days: &[i32]) -> Self {
        let n = g.stations.len();
        let mut groups = Groups::new();
        for (i, t) in g.trips.iter().enumerate() {
            let key = (t.system, t.stops.iter().map(|s| s.station).collect());
            let list = groups.entry(key).or_default();
            list.extend(days.iter().filter(|&&d| t.stops.last().is_some_and(|s| s.arr + d * DAY >= 0)).map(|&d| (i as u32, d)));
        }
        let mut groups: Vec<_> = groups.into_iter().collect();
        groups.sort_unstable();
        // 每筆班次的路線編號就是它那組停靠順序排序後的位置（整班被 `days` 濾掉的也查得到）
        let line_of_trip = g
            .trips
            .iter()
            .map(|t| {
                let key = (t.system, t.stops.iter().map(|s| s.station).collect::<Vec<_>>());
                groups.binary_search_by(|x| x.0.cmp(&key)).map_or(0, |i| i as u32)
            })
            .collect();
        let mut routes: Vec<Route> = Vec::new();
        for (line, ((system, stops), mut trips)) in groups.into_iter().enumerate() {
            let line = line as u32;
            let shift = |&(i, d): &(u32, i32)| g.trips[i as usize].stops.iter().map(move |s| Time { arr: s.arr + d * DAY, dep: s.dep + d * DAY });
            trips.sort_by_key(|t| (shift(t).map(|x| x.dep).next(), shift(t).map(|x| x.arr).next_back(), *t));
            let first = routes.len();
            for t in trips {
                let times: Vec<Time> = shift(&t).collect();
                // 每一站都不早於前一班，才能放進同一組
                let fits = |r: &Route| r.times[r.times.len() - times.len()..].iter().zip(&times).all(|(a, b)| a.arr <= b.arr && a.dep <= b.dep);
                if let Some(r) = routes[first..].iter_mut().find(|r| fits(r)) {
                    r.times.extend(times);
                    r.trips.push(t);
                } else {
                    routes.push(Route { system, line, stops: stops.clone(), times, trips: vec![t] });
                }
            }
        }
        let mut at = vec![Vec::new(); n];
        for (r, route) in routes.iter().enumerate() {
            // 終點站上不了車
            for (p, &s) in route.stops[..route.stops.len().saturating_sub(1)].iter().enumerate() {
                let list: &mut Vec<(u32, u32)> = &mut at[s as usize];
                if list.last().is_none_or(|l| l.0 != r as u32) {
                    list.push((r as u32, p as u32));
                }
            }
        }
        let mut direct = vec![Vec::new(); n];
        for w in &g.walks {
            direct[w.from as usize].push((w.to, w.seconds));
        }
        let change = g.stations.iter().map(|s| s.change).collect();
        Self { change, routes, at, line_of_trip, direct, walks: closure(n, &g.walks) }
    }

    /// 車站數
    #[must_use]
    pub fn stations(&self) -> usize {
        self.change.len()
    }
    /// 路線數（停靠順序相同且不互相超車的班次算一條）
    #[must_use]
    pub fn routes(&self) -> usize {
        self.routes.len()
    }
    /// `Graph::trips` 第 `trip` 筆所屬路線的編號（停靠順序與運具都相同的班次同一個編號），給
    /// [`QueryOptions::blocked_routes`](crate::mcraptor::QueryOptions::blocked_routes) 用。沒有這一班就是 `None`
    #[must_use]
    pub fn route_of(&self, trip: u32) -> Option<u32> {
        self.line_of_trip.get(trip as usize).copied()
    }
    /// 閉包之後有幾條步行邊
    #[must_use]
    pub fn walk_edges(&self) -> usize {
        self.walks.iter().map(Vec::len).sum()
    }
}

#[derive(Clone, Copy, Debug)]
enum Via {
    Start,
    Walk { from: u32 },
    Ride { route: u32, trip: u32, on: u32, off: u32 },
}

/// 行程的一段
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Leg {
    /// 步行
    Walk {
        /// 起點車站
        from: u32,
        /// 終點車站
        to: u32,
        /// 出發時刻（秒）
        start: i32,
        /// 抵達時刻（秒）
        end: i32,
    },
    /// `trip` 是 `Graph::trips` 的第幾筆、`day` 平移幾天；`on`、`off` 是那一班的第幾個停靠站
    Ride {
        /// 班次在 `Graph::trips` 的索引
        trip: u32,
        /// 班表平移了幾天
        day: i32,
        /// 上車是該班次的第幾個停靠
        on: u32,
        /// 下車是該班次的第幾個停靠
        off: u32,
        /// 上車的停靠（時刻已平移）
        start: Stop,
        /// 下車的停靠（時刻已平移）
        end: Stop,
    },
}

/// 一次查詢的結果，也是可以重複使用的工作空間
#[derive(Default)]
pub struct Search {
    n: usize,
    rounds: usize,
    /// 第 k 輪（搭 k 次車）的最早抵達；沒有比少搭幾次更早就是 `NEVER`
    arrive: Vec<i32>,
    via: Vec<Via>,
    best: Vec<i32>,
    queue: Vec<u32>,
    marked: Vec<u32>,
    is_marked: Vec<bool>,
    touched: Vec<u32>,
    /// `marked` 的另一塊緩衝，兩塊輪流用，不必每一輪重新配置
    spare: Vec<u32>,
    /// `walk` 的起點暫存
    starts: Vec<(u32, i32)>,
}

impl Search {
    /// 從 `origin` 在 `depart` 出發，搭 `mask` 裡的運具，算到每一站
    pub fn run(&mut self, t: &Timetable, origin: u32, depart: i32, mask: u32) {
        let n = t.stations();
        self.n = n;
        self.rounds = 1;
        for (v, fill) in [(&mut self.arrive, NEVER), (&mut self.best, NEVER)] {
            v.clear();
            v.resize(n, fill);
        }
        self.via.clear();
        self.via.resize(n, Via::Start);
        self.queue.clear();
        self.queue.resize(t.routes.len(), NONE);
        self.is_marked.clear();
        self.is_marked.resize(n, false);
        self.marked.clear();
        self.spare.clear();
        self.improve(0, origin, depart, Via::Start);
        self.walk(t, 0);

        while !self.marked.is_empty() {
            let k = self.rounds;
            self.rounds += 1;
            self.arrive.resize(n * self.rounds, NEVER);
            self.via.resize(n * self.rounds, Via::Start);
            self.touched.clear();
            std::mem::swap(&mut self.marked, &mut self.spare);
            for &s in &self.spare {
                self.is_marked[s as usize] = false;
                for &(r, p) in &t.at[s as usize] {
                    let first = &mut self.queue[r as usize];
                    if *first == NONE {
                        self.touched.push(r);
                    }
                    *first = p.min(*first);
                }
            }
            self.spare.clear();
            let mut touched = std::mem::take(&mut self.touched);
            for &r in &touched {
                let from = std::mem::replace(&mut self.queue[r as usize], NONE) as usize;
                let route = &t.routes[r as usize];
                if mask >> route.system & 1 == 1 {
                    self.ride(t, r, from, k, (k == 1).then_some(origin));
                }
            }
            touched.clear();
            self.touched = touched;
            self.walk(t, k);
        }
        // 最後一輪一定是空的
        self.rounds -= 1;
    }

    fn improve(&mut self, k: usize, s: u32, at: i32, via: Via) {
        let i = s as usize;
        self.best[i] = at;
        self.arrive[k * self.n + i] = at;
        self.via[k * self.n + i] = via;
        if !self.is_marked[i] {
            self.is_marked[i] = true;
            self.marked.push(s);
        }
    }

    fn ride(&mut self, t: &Timetable, r: u32, from: usize, k: usize, origin: Option<u32>) {
        let route = &t.routes[r as usize];
        let mut on: Option<(usize, usize)> = None;
        for (p, &s) in route.stops.iter().enumerate().skip(from) {
            let i = s as usize;
            // 這一輪開始前就到這一站的時刻；這一輪才改進的不能拿來搭車（那是下一輪的事）
            let before = (self.arrive[(k - 1) * self.n + i], self.best[i]);
            if let Some((trip, at)) = on {
                let arr = route.time(trip, p).arr;
                if arr < before.1 {
                    self.improve(k, s, arr, Via::Ride { route: r, trip: trip as u32, on: at as u32, off: p as u32 });
                }
            }
            // 只有上一輪改進過的站值得上車：更早之前就到的，之前幾輪已經搭過了
            if before.0 != NEVER {
                let ready = before.0 + if origin == Some(s) { 0 } else { t.change[i] };
                let below = on.map_or(route.trips.len(), |(trip, _)| trip);
                let trip = route.first(p, ready, below);
                if trip < below {
                    on = Some((trip, p));
                }
            }
        }
    }

    /// 從這一輪搭車（或起點）改進的站走出去
    fn walk(&mut self, t: &Timetable, k: usize) {
        let mut starts = std::mem::take(&mut self.starts);
        starts.clear();
        starts.extend(self.marked.iter().map(|&s| (s, self.arrive[k * self.n + s as usize])));
        for &(s, at) in &starts {
            for &(to, seconds) in &t.walks[s as usize] {
                if at + seconds < self.best[to as usize] {
                    self.improve(k, to, at + seconds, Via::Walk { from: s });
                }
            }
        }
        self.starts = starts;
    }

    /// 最多搭幾次車
    #[must_use]
    pub fn rides(&self) -> usize {
        self.rounds - 1
    }
    /// 不管搭幾次車的最早抵達
    #[must_use]
    pub fn best(&self) -> &[i32] {
        &self.best
    }
    /// 剛好第 `k` 輪改進的抵達時刻；沒有就是 `NEVER`
    #[must_use]
    pub fn at(&self, k: usize, station: u32) -> i32 {
        self.arrive[k * self.n + station as usize]
    }
    /// 到某一站的 Pareto 集合：（搭幾次車, 抵達時刻），次數由少到多、時刻越來越早
    pub fn pareto(&self, station: u32) -> impl Iterator<Item = (usize, i32)> + '_ {
        (0..self.rounds).map(move |k| (k, self.at(k, station))).filter(|x| x.1 != NEVER)
    }

    /// 搭 `k` 次車到 `station` 的走法。那一輪沒有改進就是空的
    #[must_use]
    pub fn journey(&self, t: &Timetable, g: &Graph, station: u32, k: usize) -> Vec<Leg> {
        let mut out = Vec::new();
        if k >= self.rounds || self.at(k, station) == NEVER {
            return out;
        }
        let (mut s, mut k) = (station, k);
        loop {
            let end = self.at(k, s);
            match self.via[k * self.n + s as usize] {
                Via::Start => break,
                Via::Walk { from } => {
                    out.push(Leg::Walk { from, to: s, start: self.at(k, from), end });
                    s = from;
                }
                Via::Ride { route, trip, on, off } => {
                    let r = &t.routes[route as usize];
                    let (index, day) = r.trips[trip as usize];
                    let stop = |p: u32| {
                        let x = g.trips[index as usize].stops[p as usize];
                        Stop { station: x.station, arr: x.arr + day * DAY, dep: x.dep + day * DAY }
                    };
                    out.push(Leg::Ride { trip: index, day, on, off, start: stop(on), end: stop(off) });
                    s = r.stops[on as usize];
                    k -= 1;
                }
            }
        }
        out.reverse();
        out
    }
}
