//! 對答案用的時間展開 Dijkstra。跟 `raptor` 不共用任何程式：不分組、不補閉包、不排班次，只照規則把每個動作展開。
//!
//! 節點有兩種：「人在某站、某時刻」與「在某班車上的第幾個停靠站」。上車的代價是 1，其他動作 0，
//! 照代價由小到大展開（0-1 BFS），第一次到達就是最少搭幾次。同一站同一代價再取最早的時刻。

use crate::net::{DAY, Graph};
use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashSet, VecDeque};

#[derive(Clone, Copy, PartialEq, Eq, Hash)]
enum Node {
    At { station: u32, time: i32, origin: bool },
    On { trip: u32, day: i32, stop: u32 },
}

/// 每站的 Pareto 集合：（搭幾次車, 抵達時刻）。晚於 `horizon` 的不展開（走路可以一直來回，要有盡頭）
#[must_use]
pub fn pareto(g: &Graph, days: &[i32], origin: u32, depart: i32, mask: u32, horizon: i32) -> Vec<Vec<(usize, i32)>> {
    let mut walks = vec![Vec::new(); g.stations.len()];
    for w in &g.walks {
        walks[w.from as usize].push(w);
    }
    // 每站所有的停靠：（班次, 平移, 第幾站, 開車時刻）
    let mut calls = vec![Vec::new(); g.stations.len()];
    for (i, t) in g.trips.iter().enumerate().filter(|(_, t)| mask >> t.system & 1 == 1) {
        for (p, s) in t.stops.iter().enumerate().take(t.stops.len() - 1) {
            calls[s.station as usize].extend(days.iter().map(|&d| (i as u32, d, p as u32, s.dep + d * DAY)));
        }
    }
    // [代價][站] 的最早時刻
    let mut earliest: Vec<Vec<i32>> = Vec::new();
    let mut seen = HashSet::new();
    let mut queue = VecDeque::from([(Node::At { station: origin, time: depart, origin: true }, 0usize)]);
    while let Some((node, cost)) = queue.pop_front() {
        if !seen.insert(node) {
            continue;
        }
        match node {
            Node::At { station, time, origin } => {
                let s = station as usize;
                while earliest.len() <= cost {
                    earliest.push(vec![i32::MAX; g.stations.len()]);
                }
                earliest[cost][s] = earliest[cost][s].min(time);
                for w in &walks[s] {
                    if time + w.seconds <= horizon {
                        queue.push_front((Node::At { station: w.to, time: time + w.seconds, origin: false }, cost));
                    }
                }
                let ready = time + if origin { 0 } else { g.stations[s].change };
                for &(trip, day, stop, dep) in &calls[s] {
                    let on = Node::On { trip, day, stop };
                    if dep >= ready && dep <= horizon && !seen.contains(&on) {
                        queue.push_back((on, cost + 1));
                    }
                }
            }
            Node::On { trip, day, stop } => {
                let next = &g.trips[trip as usize].stops[stop as usize + 1];
                let time = next.arr + day * DAY;
                if time <= horizon {
                    queue.push_front((Node::At { station: next.station, time, origin: false }, cost));
                    if stop as usize + 2 < g.trips[trip as usize].stops.len() {
                        queue.push_front((Node::On { trip, day, stop: stop + 1 }, cost));
                    }
                }
            }
        }
    }
    let mut out = vec![Vec::new(); g.stations.len()];
    let mut best = vec![i32::MAX; g.stations.len()];
    for (cost, row) in earliest.iter().enumerate() {
        for (s, &time) in row.iter().enumerate() {
            if time < best[s] {
                best[s] = time;
                out[s].push((cost, time));
            }
        }
    }
    out
}

/// 多準則對照的一個解：（搭幾次, 抵達時刻, 成本）
pub type Point = (u32, i32, u32);

/// 多準則對照的限制。停駛的路線在這裡直接給「哪幾筆班次不開」
pub struct Limits<'a> {
    pub blocked_edges: &'a [(u32, u32)],
    pub cancelled: &'a [bool],
    pub max_rides: u32,
    pub max_cost: u32,
}

/// `mcraptor` 的對照：標籤照（時間, 成本, 搭幾次）由小到大定案的 Dijkstra。不分組路線、不分輪，
/// 上車後一站一站往後坐。`ride(班次, 上車停靠, 下車停靠)`、`walk(起, 訖, 秒)` 是每一段的成本
#[must_use]
pub fn multi(
    g: &Graph,
    days: &[i32],
    (origin, depart, mask): (u32, i32, u32),
    limits: &Limits<'_>,
    ride: &dyn Fn(u32, u32, u32) -> u32,
    walk: &dyn Fn(u32, u32, i32) -> u32,
) -> Vec<Vec<Point>> {
    // 每站所有的上車點：（班次, 平移, 第幾站）
    let mut calls = vec![Vec::new(); g.stations.len()];
    for (i, t) in g.trips.iter().enumerate() {
        if mask >> t.system & 1 == 0 || limits.cancelled[i] {
            continue;
        }
        for (p, s) in t.stops.iter().enumerate() {
            calls[s.station as usize].extend(days.iter().map(|&d| (i, d, p)));
        }
    }
    // （時間, 成本, 搭幾次, 不是起點, 站）
    let mut heap = BinaryHeap::from([Reverse((depart, 0u32, 0u32, false, origin))]);
    let mut settled: Vec<Vec<Point>> = vec![Vec::new(); g.stations.len()];
    while let Some(Reverse((time, cost, rides, moved, station))) = heap.pop() {
        let s = station as usize;
        if cost > limits.max_cost || settled[s].iter().any(|&(r, a, c)| r <= rides && a <= time && c <= cost) {
            continue;
        }
        settled[s].push((rides, time, cost));
        for w in g.walks.iter().filter(|w| w.from == station) {
            heap.push(Reverse((time + w.seconds, cost.saturating_add(walk(w.from, w.to, w.seconds)), rides, true, w.to)));
        }
        if rides >= limits.max_rides {
            continue;
        }
        let ready = time + if moved { g.stations[s].change } else { 0 };
        for &(trip, d, on) in &calls[s] {
            let stops = &g.trips[trip].stops;
            if stops[on].dep + d * DAY < ready {
                continue;
            }
            // 第一個中斷的區間之後，這一班整個取消
            let shut = (0..stops.len() - 1).find(|&p| limits.blocked_edges.contains(&(stops[p].station, stops[p + 1].station)));
            let last = shut.unwrap_or(stops.len() - 1);
            for (off, stop) in stops.iter().enumerate().take(last + 1).skip(on + 1) {
                let total = cost.saturating_add(ride(trip as u32, on as u32, off as u32));
                heap.push(Reverse((stop.arr + d * DAY, total, rides + 1, true, stop.station)));
            }
        }
    }
    for list in &mut settled {
        list.sort_unstable();
    }
    settled
}
