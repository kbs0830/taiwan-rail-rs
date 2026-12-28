//! 對答案用的時間展開 Dijkstra。跟 `raptor` 不共用任何程式：不分組、不補閉包、不排班次，只照規則把每個動作展開。
//!
//! 節點有兩種：「人在某站、某時刻」與「在某班車上的第幾個停靠站」。上車的代價是 1，其他動作 0，
//! 照代價由小到大展開（0-1 BFS），第一次到達就是最少搭幾次。同一站同一代價再取最早的時刻。

use crate::net::{DAY, Graph};
use std::collections::{HashSet, VecDeque};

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
