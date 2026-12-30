//! 虛構的小路網：最快、最省、以及某一段中斷時怎麼繞。`cargo run -p transit-raptor --example mcraptor_pareto`

use transit_raptor::DAYS;
use transit_raptor::mcraptor::{CostModel, McSearch, QueryOptions, Solution};
use transit_raptor::net::{Graph, Place, Station, Stop, Trip};
use transit_raptor::raptor::{Leg, Timetable};

const NAMES: [&str; 4] = ["港口", "河岸", "丘上", "山城"];
/// 每一種車：（名稱, 停靠站與發車後幾分鐘, 每經過一個停靠的價格）
type Kind = (&'static str, &'static [(u32, i32)], u32);
const KINDS: [Kind; 3] = [
    ("快車", &[(0, 0), (3, 40)], 300),
    ("普通車", &[(0, 0), (1, 25), (2, 50), (3, 75)], 40),
    // 不經過河岸－丘上，改繞另一條支線
    ("支線車", &[(1, 0), (3, 80)], 90),
];

/// 價格照車種與坐幾站；函式庫只把每一段加起來
struct Fares(Vec<u32>);

impl CostModel for Fares {
    fn ride(&self, trip: u32, on: u32, off: u32) -> u32 {
        self.0[trip as usize] * (off - on)
    }
}

fn clock(seconds: i32) -> String {
    format!("{:02}:{:02}", seconds / 3600, seconds / 60 % 60)
}

fn main() {
    let station = |zh: &str| Station { system: 0, code: String::new(), zh: zh.into(), lon: 0.0, lat: 0.0, place: Place::Exact, change: 120 };
    let mut trips = Vec::new();
    let mut fares = Vec::new();
    for (name, stops, price) in KINDS {
        // 08:00 起每 30 分鐘一班
        for n in 0..6 {
            let start = 8 * 3600 + n * 1800;
            let stops = stops.iter().map(|&(station, m)| Stop { station, arr: start + m * 60, dep: start + m * 60 }).collect();
            trips.push(Trip { system: 0, no: format!("{name} {}", n + 1), stops });
            fares.push(price);
        }
    }
    let graph = Graph { stations: NAMES.iter().map(|n| station(n)).collect(), trips, walks: vec![] };
    let (table, fares) = (Timetable::new(&graph, &DAYS), Fares(fares));

    let mut search = McSearch::default();
    let mut closed = QueryOptions::default();
    closed.block_between(1, 2);
    closed.blocked_routes.extend(table.route_of(0)); // 快車停駛
    for (title, options) in [("照常", QueryOptions::default()), ("快車停駛、河岸－丘上中斷", closed)] {
        search.run(&table, 0, 8 * 3600, u32::MAX, &options, &fares);
        // 只看今天到得了的
        let front: Vec<Solution> = search.front(3).into_iter().filter(|s| s.arrive < 86_400).collect();
        println!("== {title}：港口 08:00 → 山城，{} 個非支配解", front.len());
        for (label, pick) in [("最快", front.iter().min_by_key(|s| (s.arrive, s.cost))), ("最省", front.iter().min_by_key(|s| (s.cost, s.arrive)))] {
            let Some(best) = pick else { continue };
            println!("{label}：{} 到，{} 元，搭 {} 次", clock(best.arrive), best.cost, best.rides);
            for leg in search.journey(&table, &graph, best) {
                match leg {
                    Leg::Walk { from, to, start, end } => println!("  走路 {} {} → {} {}", NAMES[from as usize], clock(start), NAMES[to as usize], clock(end)),
                    Leg::Ride { trip, start, end, .. } => println!(
                        "  {} {} {} → {} {}",
                        graph.trips[trip as usize].no,
                        NAMES[start.station as usize],
                        clock(start.dep),
                        NAMES[end.station as usize],
                        clock(end.arr)
                    ),
                }
            }
        }
    }
}
