//! 多準則 RAPTOR（McRAPTOR，Delling、Pajor、Werneck）：抵達時間 × 成本 × 搭幾次車的 Pareto 前緣，外加封閉區間與路線。
//!
//! 成本由呼叫端用 [`CostModel`] 給：每一段（一次上車到下車、一條步行邊）一個 `u32`，整趟就是各段相加。
//! **只能處理可相加的成本。** 「分段買比較貴、整趟合買一張比較便宜」這種票價要看前面搭了什麼，不是各段相加，
//! 這個函式庫不處理；硬把它拆成各段的價格，找出來的不保證是最便宜的走法。
//!
//! 相加超過 `u32::MAX` 時停在 `u32::MAX`（飽和），所以 `u32::MAX` 的意思是「至少這麼多」。
//! 飽和相加不會讓大小順序反過來，剪枝仍然正確。
//!
//! 時間、轉乘、步行、跨日的規則跟 [`raptor`](crate::raptor) 一樣；只有一點不同：步行邊不用閉包（最快的走法不一定最省），
//! 而是一段一段接著走，所以走法裡可能出現連續兩段步行。
//!
//! ```
//! use transit_raptor::DAYS;
//! use transit_raptor::mcraptor::{McSearch, NoCost, QueryOptions};
//! use transit_raptor::net::{Graph, Place, Station, Stop, Trip};
//! use transit_raptor::raptor::Timetable;
//!
//! let station = Station { system: 0, code: String::new(), zh: String::new(), lon: 121.0, lat: 24.0, place: Place::Exact, change: 60 };
//! let stops = vec![Stop { station: 0, arr: 3600, dep: 3600 }, Stop { station: 1, arr: 4200, dep: 4200 }];
//! let graph = Graph { stations: vec![station.clone(), station], trips: vec![Trip { system: 0, no: "1".into(), stops }], walks: vec![] };
//! let table = Timetable::new(&graph, &DAYS);
//! let mut search = McSearch::default();
//! search.run(&table, 0, 3000, u32::MAX, &QueryOptions::default(), &NoCost);
//! assert_eq!(search.front(1)[0].arrive, 4200);
//! ```

use crate::net::{DAY, Graph, Stop};
use crate::raptor::{Leg, Timetable};
use std::cmp::Reverse;
use std::collections::BinaryHeap;

const NONE: u32 = u32::MAX;

/// 成本模型。同一個輸入要永遠回同一個值
pub trait CostModel {
    /// 搭 `Graph::trips[trip]`，從它的第 `on` 個停靠坐到第 `off` 個（`on < off`）的成本。
    /// 可以是任何數字，不必隨距離遞增；不隨日期改變
    fn ride(&self, trip: u32, on: u32, off: u32) -> u32;
    /// 走一條步行邊的成本
    fn walk(&self, from: u32, to: u32, seconds: i32) -> u32 {
        let _ = (from, to, seconds);
        0
    }
}

/// 不算成本：結果退化成「抵達時間 × 搭幾次車」
#[derive(Clone, Copy, Debug, Default)]
pub struct NoCost;

impl CostModel for NoCost {
    fn ride(&self, _: u32, _: u32, _: u32) -> u32 {
        0
    }
}

/// 一次查詢的限制。預設是全部不限
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct QueryOptions {
    /// 中斷的區間：（車站, 下一個停靠的車站），有方向，雙向都斷要列兩筆（或用 [`block_between`](Self::block_between)）。
    ///
    /// 意思是**車過不去**，不是「那裡不能上下車」：班次開到中斷處之前為止，那一班之後的停靠全部取消，
    /// 所以不能坐過那一段，也不能在另一頭搭同一班。
    /// 比對的是班次裡**相鄰兩個停靠**；函式庫不知道軌道怎麼鋪，不停中間站的快車要把它自己的那一對也列進來。
    /// 步行邊不受影響。整個查詢期間（含跨日的班次）都封閉
    pub blocked_edges: Vec<(u32, u32)>,
    /// 停駛的路線，編號用 [`Timetable::route_of`] 查
    pub blocked_routes: Vec<u32>,
    /// 最多轉乘幾次（搭車次數 − 1；走路不算）。`Some(0)` 是只搭一班
    pub max_transfers: Option<u32>,
    /// 總成本上限（含）
    pub max_cost: Option<u32>,
}

impl QueryOptions {
    /// 兩站之間雙向中斷
    pub fn block_between(&mut self, a: u32, b: u32) {
        self.blocked_edges.extend([(a, b), (b, a)]);
    }
}

#[derive(Clone, Copy, Debug)]
enum Via {
    Start,
    Walk { from: u32 },
    Ride { from: u32, route: u32, trip: u32, on: u32, off: u32 },
}

#[derive(Clone, Copy, Debug)]
struct Label {
    station: u32,
    time: i32,
    cost: u32,
    rides: u32,
    via: Via,
    /// 被同一輪的另一個標籤支配掉了。仍然留著，走法的回溯不會斷
    dead: bool,
}

/// 到某一站的一個非支配解。三個值裡沒有另一個解每一項都不比它差
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Solution {
    /// 搭幾次車
    pub rides: u32,
    /// 抵達時刻（秒）
    pub arrive: i32,
    /// 總成本
    pub cost: u32,
    label: u32,
}

/// 一次多準則查詢的結果，也是可以重複使用的工作空間
#[derive(Default)]
pub struct McSearch {
    labels: Vec<Label>,
    /// 每站目前不互相支配的標籤
    bags: Vec<Vec<u32>>,
    /// 這一輪新增的標籤
    fresh: Vec<u32>,
    /// 這次查詢每條路線開得到第幾站
    open: Vec<usize>,
    max_cost: u32,
}

impl McSearch {
    /// 從 `origin` 在 `depart` 出發，搭 `mask` 裡的運具，在 `options` 的限制下算到每一站
    ///
    /// # Panics
    /// `origin` 不是 `t` 裡的車站
    pub fn run<C: CostModel + ?Sized>(&mut self, t: &Timetable, origin: u32, depart: i32, mask: u32, options: &QueryOptions, cost: &C) {
        assert!((origin as usize) < t.stations(), "origin out of range");
        self.labels.clear();
        self.fresh.clear();
        self.bags.iter_mut().for_each(Vec::clear);
        self.bags.resize(t.stations(), Vec::new());
        self.max_cost = options.max_cost.unwrap_or(u32::MAX);
        self.open.clear();
        self.open.extend(t.routes.iter().map(|r| {
            if mask >> r.system & 1 == 0 || options.blocked_routes.contains(&r.line) {
                return 0;
            }
            let shut = r.stops.windows(2).position(|w| options.blocked_edges.contains(&(w[0], w[1])));
            shut.unwrap_or(r.stops.len().saturating_sub(1))
        }));
        let max_rides = options.max_transfers.map_or(u32::MAX, |n| n.saturating_add(1));

        self.insert(Label { station: origin, time: depart, cost: 0, rides: 0, via: Via::Start, dead: false });
        self.walk(t, cost);
        let mut rides = 0;
        let mut previous = Vec::new();
        let mut best = Vec::new();
        while !self.fresh.is_empty() && rides < max_rides {
            rides += 1;
            std::mem::swap(&mut previous, &mut self.fresh);
            self.fresh.clear();
            for &from in &previous {
                if !self.labels[from as usize].dead {
                    self.ride(t, from, rides, cost, &mut best);
                }
            }
            self.walk(t, cost);
        }
    }

    /// 放得進那一站的袋子就回傳標籤編號。前幾輪的標籤只會擋掉新的、不會被新的擋掉（搭的次數比較少）
    fn insert(&mut self, new: Label) -> Option<u32> {
        if new.cost > self.max_cost {
            return None;
        }
        let labels = &mut self.labels;
        let bag = &mut self.bags[new.station as usize];
        if bag.iter().any(|&i| labels[i as usize].time <= new.time && labels[i as usize].cost <= new.cost) {
            return None;
        }
        bag.retain(|&i| {
            let old = &mut labels[i as usize];
            old.dead = old.rides == new.rides && old.time >= new.time && old.cost >= new.cost;
            !old.dead
        });
        let id = labels.len() as u32;
        assert!(id != NONE, "too many labels");
        labels.push(new);
        bag.push(id);
        self.fresh.push(id);
        Some(id)
    }

    /// 拿標籤 `from` 去搭經過那一站的每一班車
    fn ride<C: CostModel + ?Sized>(&mut self, t: &Timetable, from: u32, rides: u32, cost: &C, best: &mut Vec<u64>) {
        let label = self.labels[from as usize];
        let station = label.station as usize;
        // 起點一開始就在月台上
        let ready = label.time.saturating_add(if matches!(label.via, Via::Start) { 0 } else { t.change[station] });
        for &(r, first_pos) in &t.at[station] {
            let route = &t.routes[r as usize];
            let end = self.open[r as usize];
            // 環狀線同一站停兩次以上，每一次都可能上車（成本不同、中斷位置不同）
            for on in first_pos as usize..end {
                if route.stops[on] != label.station {
                    continue;
                }
                // 成本每班可以不一樣，晚一班可能比較便宜，所以趕得上的每一班都要看；
                // `best[i]` 是更早的班次坐到同一站的最低成本，沒有比它便宜的晚班一定被支配
                best.clear();
                best.resize(end - on, u64::MAX);
                for trip in route.first(on, ready, route.trips.len())..route.trips.len() {
                    let index = route.trips[trip].0;
                    for off in on + 1..=end {
                        let total = label.cost.saturating_add(cost.ride(index, on as u32, off as u32));
                        if u64::from(total) >= best[off - on - 1] {
                            continue;
                        }
                        best[off - on - 1] = u64::from(total);
                        let via = Via::Ride { from, route: r, trip: trip as u32, on: on as u32, off: off as u32 };
                        self.insert(Label { station: route.stops[off], time: route.time(trip, off).arr, cost: total, rides, via, dead: false });
                    }
                }
            }
        }
    }

    /// 從這一輪的新標籤一段一段走出去（照時間、成本由小到大）
    fn walk<C: CostModel + ?Sized>(&mut self, t: &Timetable, cost: &C) {
        let key = |l: &Label, id: u32| Reverse((l.time, l.cost, id));
        let mut heap: BinaryHeap<_> = self.fresh.iter().map(|&i| key(&self.labels[i as usize], i)).collect();
        while let Some(Reverse((_, _, id))) = heap.pop() {
            let label = self.labels[id as usize];
            if label.dead {
                continue;
            }
            for &(to, seconds) in &t.direct[label.station as usize] {
                let next = Label {
                    station: to,
                    time: label.time.saturating_add(seconds),
                    cost: label.cost.saturating_add(cost.walk(label.station, to, seconds)),
                    rides: label.rides,
                    via: Via::Walk { from: id },
                    dead: false,
                };
                if let Some(new) = self.insert(next) {
                    heap.push(key(&next, new));
                }
            }
        }
    }

    /// 到 `station` 的 Pareto 前緣，照（搭幾次, 抵達, 成本）排序。到不了或沒有這一站就是空的
    #[must_use]
    pub fn front(&self, station: u32) -> Vec<Solution> {
        let bag = self.bags.get(station as usize).map_or(&[][..], Vec::as_slice);
        let mut out: Vec<Solution> = bag
            .iter()
            .map(|&i| {
                let l = self.labels[i as usize];
                Solution { rides: l.rides, arrive: l.time, cost: l.cost, label: i }
            })
            .collect();
        out.sort_unstable_by_key(|s| (s.rides, s.arrive, s.cost));
        out
    }

    /// `solution` 的走法。`t`、`g` 要跟 `run` 用的是同一份，`solution` 要來自上一次 `run`
    #[must_use]
    pub fn journey(&self, t: &Timetable, g: &Graph, solution: &Solution) -> Vec<Leg> {
        let mut out = Vec::new();
        let mut next = solution.label;
        while let Some(label) = self.labels.get(next as usize) {
            match label.via {
                Via::Start => break,
                Via::Walk { from } => {
                    let before = self.labels[from as usize];
                    out.push(Leg::Walk { from: before.station, to: label.station, start: before.time, end: label.time });
                    next = from;
                }
                Via::Ride { from, route, trip, on, off } => {
                    let (index, day) = t.routes[route as usize].trips[trip as usize];
                    let stop = |p: u32| {
                        let x = g.trips[index as usize].stops[p as usize];
                        Stop { station: x.station, arr: x.arr + day * DAY, dep: x.dep + day * DAY }
                    };
                    out.push(Leg::Ride { trip: index, day, on, off, start: stop(on), end: stop(off) });
                    next = from;
                }
            }
        }
        out.reverse();
        out
    }
}
