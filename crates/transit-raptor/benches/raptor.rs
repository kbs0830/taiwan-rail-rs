//! 基準：`cargo bench -p transit-raptor --bench raptor`。合成路網：8 條線 × 30 站（240 站），相鄰兩線的同序站每 10 站步行相通。

use criterion::{Criterion, criterion_group, criterion_main};
use std::hint::black_box;
use transit_raptor::mcraptor::{CostModel, McSearch, QueryOptions};
use transit_raptor::net::{Graph, Place, Station, Stop, Trip, Walk};
use transit_raptor::raptor::{Search, Timetable};
use transit_raptor::{DAYS, wire};

const LINES: u32 = 8;
const PER_LINE: u32 = 30;

fn graph() -> Graph {
    let stations = (0..LINES * PER_LINE)
        .map(|i| Station { system: 0, code: i.to_string(), zh: String::new(), lon: 121.0, lat: 24.0, place: Place::Exact, change: 120 })
        .collect();
    let mut walks = Vec::new();
    for line in 0..LINES - 1 {
        for k in (0..PER_LINE).step_by(10) {
            let (from, to) = (line * PER_LINE + k, (line + 1) * PER_LINE + (k + 5) % PER_LINE);
            walks.extend([Walk { from, to, seconds: 180 }, Walk { from: to, to: from, seconds: 180 }]);
        }
    }
    let mut trips = Vec::new();
    for line in 0..LINES {
        for n in 0..120 {
            let (back, mut now) = (n % 2 == 1, 18_000 + n / 2 * 1080 + line as i32 * 60);
            let stops = (0..PER_LINE)
                .map(|k| {
                    let station = line * PER_LINE + if back { PER_LINE - 1 - k } else { k };
                    let stop = Stop { station, arr: now, dep: now + 30 };
                    now += 150;
                    stop
                })
                .collect();
            trips.push(Trip { system: 0, no: format!("{line}-{n}"), stops });
        }
    }
    Graph { stations, trips, walks }
}

/// 坐越遠越貴；班次分三種價位，晚一班可能比較便宜
struct Fares;

impl CostModel for Fares {
    fn ride(&self, trip: u32, on: u32, off: u32) -> u32 {
        50 + (off - on) * (10 + trip % 3 * 5)
    }
}

fn benches(c: &mut Criterion) {
    let graph = graph();
    let data = wire::encode(&graph).expect("合成班表可以編碼");
    let table = Timetable::new(&graph, &DAYS);
    let mut search = Search::default();
    c.bench_function("raptor/wire_decode", |b| b.iter(|| wire::decode(black_box(&data))));
    c.bench_function("raptor/timetable_new", |b| b.iter(|| Timetable::new(black_box(&graph), &DAYS)));
    c.bench_function("raptor/query", |b| {
        b.iter(|| {
            search.run(&table, black_box(0), 28_800, u32::MAX);
            search.best()[PER_LINE as usize * LINES as usize - 1]
        })
    });
    let (mut multi, options) = (McSearch::default(), QueryOptions::default());
    c.bench_function("raptor/mc_query", |b| {
        b.iter(|| {
            multi.run(&table, black_box(0), 28_800, u32::MAX, &options, &Fares);
            multi.front(PER_LINE * LINES - 1).len()
        })
    });
    let points: usize = (0..PER_LINE * LINES).map(|s| multi.front(s).len()).sum();
    println!("raptor/mc_query: {points} Pareto solutions over {} stations", PER_LINE * LINES);
}

criterion_group! {
    name = group;
    config = Criterion::default().sample_size(50);
    targets = benches
}
criterion_main!(group);
