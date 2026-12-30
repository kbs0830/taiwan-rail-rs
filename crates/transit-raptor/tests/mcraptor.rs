//! 隨機小路網上 `mcraptor` 對多準則 Dijkstra（`oracle::multi`），逐站比整個 Pareto 前緣；每個解的走法再照原始班表走一遍。

use transit_raptor::mcraptor::{CostModel, McSearch, NoCost, QueryOptions, Solution};
use transit_raptor::net::{DAY, Graph, Place, Station, Stop, Trip, Walk};
use transit_raptor::oracle::{self, Limits, Point};
use transit_raptor::raptor::{Leg, Search, Timetable};
use transit_raptor::{DAYS, wire};

const NETWORKS: u64 = 600;
const QUERIES: usize = 8;

struct Rng(u64);
impl Rng {
    fn new(seed: u64) -> Self {
        Self(seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1)
    }
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0.wrapping_mul(0x2545_f491_4f6c_dd1d) >> 16
    }
    fn to(&mut self, n: u32) -> u32 {
        (self.next() % u64::from(n)) as u32
    }
    fn chance(&mut self, percent: u32) -> bool {
        self.to(100) < percent
    }
}

fn station(change: i32) -> Station {
    Station { system: 0, code: String::new(), zh: String::new(), lon: 121.0, lat: 24.0, place: Place::Exact, change }
}

/// 幾條往返路線加一條環狀線，時間都是 5 分鐘的倍數；轉乘時間、行車時間常常是 0
fn network(seed: u64) -> Graph {
    let r = &mut Rng::new(seed);
    let n = 5 + r.to(7);
    let stations = (0..n).map(|_| station(if r.chance(35) { 0 } else { r.to(4) as i32 * 300 })).collect();
    let mut walks = Vec::new();
    for _ in 0..1 + r.to(4) {
        let (a, b, seconds) = (r.to(n), r.to(n), r.to(4) as i32 * 300);
        if a != b {
            walks.extend([Walk { from: a, to: b, seconds }, Walk { from: b, to: a, seconds }]);
        }
    }
    let mut trips = Vec::new();
    let mut line = |r: &mut Rng, stops: &[u32]| {
        for k in 0..2 + r.to(5) {
            let mut t = if r.chance(25) { 75_600 + r.to(36) as i32 * 300 } else { r.to(24 * 12) as i32 * 300 };
            let list = stops
                .iter()
                .map(|&station| {
                    let arr = t;
                    t += r.to(2) as i32 * 300;
                    let stop = Stop { station, arr, dep: t };
                    t += r.to(6) as i32 * 300;
                    stop
                })
                .collect();
            trips.push(Trip { system: (stops[0] % 2) as u8, no: k.to_string(), stops: list });
        }
    };
    for _ in 0..2 + r.to(3) {
        let mut stops: Vec<u32> = (0..n).collect();
        for j in (1..n).rev() {
            stops.swap(j as usize, r.to(j + 1) as usize);
        }
        stops.truncate(2 + r.to(4) as usize);
        line(r, &stops);
        // 跳站的快車：跟上面那條共用起訖與部分車站
        if stops.len() > 2 {
            let express: Vec<u32> = stops.iter().step_by(2).copied().collect();
            line(r, &express);
        }
        stops.reverse();
        line(r, &stops);
    }
    let len = 3 + r.to(2);
    let ring: Vec<u32> = (0..len * 2 + 1).map(|k| k % len).collect();
    line(r, &ring);
    Graph { stations, trips, walks }
}

/// 每一段的價格是（班次, 上車, 下車）的雜湊：不必隨距離遞增，晚的班次常常比較便宜。三成是免費
struct Fares(u64);

impl CostModel for Fares {
    fn ride(&self, trip: u32, on: u32, off: u32) -> u32 {
        let mut r = Rng::new(self.0 ^ (u64::from(trip) << 24) ^ (u64::from(on) << 12) ^ u64::from(off));
        r.next();
        if r.chance(30) { 0 } else { (1 + r.to(6)) * 10 }
    }
    fn walk(&self, from: u32, to: u32, _: i32) -> u32 {
        (from + to) % 3 * 5
    }
}

#[derive(Default, Debug)]
struct Seen {
    trade_off: usize,
    zero_cost: usize,
    zero_change: usize,
    two_walks: usize,
    waited: usize,
    express: usize,
    midnight: usize,
    cut_off: usize,
    blocked_routes: usize,
    cost_capped: usize,
    ride_capped: usize,
    points: usize,
}

struct Case<'a> {
    g: &'a Graph,
    table: &'a Timetable,
    fares: &'a Fares,
    origin: u32,
    depart: i32,
    options: &'a QueryOptions,
}

/// 照原始班表走一遍：每一段都存在、接得上、沒有經過中斷處，時間、次數、成本加起來就是標籤
fn follow(c: &Case<'_>, to: u32, s: &Solution, legs: &[Leg], seen: &mut Seen) {
    let (mut at, mut now, mut rides, mut cost, mut walked) = (c.origin, c.depart, 0, 0u32, false);
    let mut moved = false;
    for leg in legs {
        match *leg {
            Leg::Walk { from, to, start, end } => {
                assert_eq!((from, start), (at, now));
                assert!(c.g.walks.iter().any(|w| w.from == from && w.to == to && w.seconds == end - start));
                seen.two_walks += usize::from(walked);
                cost = cost.saturating_add(c.fares.walk(from, to, end - start));
                (at, now, walked) = (to, end, true);
            }
            Leg::Ride { trip, day, on, off, start, end } => {
                let t = &c.g.trips[trip as usize];
                assert!(on < off && !c.options.blocked_routes.contains(&c.table.route_of(trip).unwrap()));
                // 從起站一路到下車站都不能有中斷
                assert!(t.stops[..=off as usize].windows(2).all(|w| !c.options.blocked_edges.contains(&(w[0].station, w[1].station))));
                let real = |p: u32| (t.stops[p as usize].station, t.stops[p as usize].arr + day * DAY, t.stops[p as usize].dep + day * DAY);
                assert_eq!((start.station, start.arr, start.dep), real(on));
                assert_eq!((end.station, end.arr, end.dep), real(off));
                let change = if moved { c.g.stations[at as usize].change } else { 0 };
                assert!(start.station == at && start.dep >= now + change);
                seen.zero_change += usize::from(moved && change == 0 && start.dep == now);
                let earlier = |x: &Trip| {
                    let dep = x.stops.get(on as usize).map_or(0, |s| s.dep);
                    x.stops.len() == t.stops.len()
                        && x.stops.iter().zip(&t.stops).all(|(a, b)| a.station == b.station)
                        && (dep + day * DAY) < start.dep
                        && dep + day * DAY >= now + change
                };
                seen.waited += usize::from(c.g.trips.iter().any(earlier));
                seen.express +=
                    usize::from(t.stops.len() > 1 && c.g.trips.iter().any(|x| x.stops.len() > t.stops.len() && x.stops[0].station == t.stops[0].station));
                seen.midnight += usize::from(day != 0);
                cost = cost.saturating_add(c.fares.ride(trip, on, off));
                (at, now, rides, walked) = (end.station, end.arr, rides + 1, false);
            }
        }
        moved = true;
    }
    assert_eq!((at, now, rides, cost), (to, s.arrive, s.rides, s.cost));
}

fn points(search: &McSearch, station: u32) -> Vec<Point> {
    search.front(station).iter().map(|s| (s.rides, s.arrive, s.cost)).collect()
}

#[test]
fn random_networks_match_the_dijkstra_oracle() {
    let mut seen = Seen::default();
    let mut search = McSearch::default();
    for seed in 1..=NETWORKS {
        let g = network(seed);
        let table = Timetable::new(&g, &DAYS);
        let fares = Fares(seed);
        let r = &mut Rng::new(seed + 1_000_000);
        for q in 0..QUERIES {
            let n = g.stations.len() as u32;
            let origin = r.to(n);
            let depart = if q % 3 == 0 { r.to(180) as i32 * 60 } else { r.to(1440) as i32 * 60 };
            let mask = if q == 7 { 1 + r.to(3) } else { 3 };
            let mut options = QueryOptions::default();
            if q % 2 == 1 {
                // 挑班表裡真的有的相鄰停靠來斷
                for _ in 0..1 + r.to(3) {
                    let stops = &g.trips[r.to(g.trips.len() as u32) as usize].stops;
                    let p = r.to(stops.len() as u32 - 1) as usize;
                    options.block_between(stops[p].station, stops[p + 1].station);
                }
            }
            if q % 4 >= 2 {
                options.blocked_routes.push(table.route_of(r.to(g.trips.len() as u32)).unwrap());
            }
            if q >= 4 {
                options.max_transfers = r.chance(60).then(|| r.to(3));
                options.max_cost = r.chance(60).then(|| r.to(12) * 10);
            }
            // 對照自己認路線：運具與停靠順序一樣就是同一條
            let same = |a: &Trip, b: &Trip| a.system == b.system && a.stops.iter().map(|s| s.station).eq(b.stops.iter().map(|s| s.station));
            let closed: Vec<&Trip> =
                options.blocked_routes.iter().map(|&line| &g.trips[(0..).find(|&i| table.route_of(i) == Some(line)).unwrap() as usize]).collect();
            let cancelled: Vec<bool> = g.trips.iter().map(|t| closed.iter().any(|c| same(c, t))).collect();
            let limits = Limits {
                blocked_edges: &options.blocked_edges,
                cancelled: &cancelled,
                max_rides: options.max_transfers.map_or(u32::MAX, |x| x + 1),
                max_cost: options.max_cost.unwrap_or(u32::MAX),
            };
            let ride = |t, a, b| fares.ride(t, a, b);
            let walk = |a, b, s| fares.walk(a, b, s);
            let want = oracle::multi(&g, &DAYS, (origin, depart, mask), &limits, &ride, &walk);

            search.run(&table, origin, depart, mask, &options, &fares);
            let case = Case { g: &g, table: &table, fares: &fares, origin, depart, options: &options };
            for s in 0..n {
                assert_eq!(points(&search, s), want[s as usize], "seed {seed} query {q} station {s} {options:?}");
                let front = search.front(s);
                for solution in &front {
                    follow(&case, s, solution, &search.journey(&table, &g, solution), &mut seen);
                    seen.zero_cost += usize::from(solution.cost == 0 && solution.rides > 0);
                }
                seen.points += front.len();
                // 抵達比較晚、搭得不比較少，卻因為比較便宜而留下來
                seen.trade_off += usize::from(front.iter().any(|a| front.iter().any(|b| a.cost < b.cost && a.arrive > b.arrive && a.rides >= b.rides)));
            }
            if options != QueryOptions::default() {
                let mut free = McSearch::default();
                free.run(&table, origin, depart, mask, &QueryOptions::default(), &fares);
                for s in 0..n {
                    let (open, shut) = (free.front(s), search.front(s));
                    seen.cut_off += usize::from(!options.blocked_edges.is_empty() && !open.is_empty() && shut.is_empty());
                    seen.blocked_routes += usize::from(!options.blocked_routes.is_empty() && points(&free, s) != points(&search, s));
                    seen.cost_capped += usize::from(options.max_cost.is_some_and(|m| open.iter().any(|x| x.cost > m)));
                    seen.ride_capped += usize::from(options.max_transfers.is_some_and(|m| open.iter().any(|x| x.rides > m + 1)));
                }
            }
        }
    }
    println!("{NETWORKS} 組 × {QUERIES} 次查詢：{seen:?}");
    for (name, count) in [
        ("慢但便宜", seen.trade_off),
        ("免費的車段", seen.zero_cost),
        ("零時間換乘", seen.zero_change),
        ("步行接步行", seen.two_walks),
        ("放掉早班搭晚班", seen.waited),
        ("搭快車", seen.express),
        ("跨日", seen.midnight),
        ("封閉後到不了", seen.cut_off),
        ("停駛路線改變答案", seen.blocked_routes),
        ("超過成本上限", seen.cost_capped),
        ("超過轉乘上限", seen.ride_capped),
    ] {
        assert!(count >= 50, "{name} 只出現 {count} 次，測資沒測到");
    }
}

/// 不算成本時，前緣就是原本單準則的 Pareto 集合
#[test]
fn without_costs_it_agrees_with_plain_raptor() {
    let (mut plain, mut multi) = (Search::default(), McSearch::default());
    for seed in 1..=NETWORKS {
        let g = wire::decode(&wire::encode(&network(seed)).unwrap()).unwrap();
        let table = Timetable::new(&g, &DAYS);
        let r = &mut Rng::new(seed + 2_000_000);
        for _ in 0..QUERIES {
            let (origin, depart) = (r.to(g.stations.len() as u32), r.to(1440) as i32 * 60);
            plain.run(&table, origin, depart, u32::MAX);
            multi.run(&table, origin, depart, u32::MAX, &QueryOptions::default(), &NoCost);
            for s in 0..g.stations.len() as u32 {
                let want: Vec<(u32, i32, u32)> = plain.pareto(s).map(|(k, at)| (k as u32, at, 0)).collect();
                assert_eq!(points(&multi, s), want, "seed {seed} station {s}");
            }
        }
    }
}

fn graph(n: usize, trips: &[&[(u32, i32)]]) -> Graph {
    let trip =
        |stops: &&[(u32, i32)]| Trip { system: 0, no: String::new(), stops: stops.iter().map(|&(station, t)| Stop { station, arr: t, dep: t }).collect() };
    Graph { stations: (0..n).map(|_| station(0)).collect(), trips: trips.iter().map(trip).collect(), walks: vec![] }
}

struct Flat(u32);
impl CostModel for Flat {
    fn ride(&self, _: u32, _: u32, _: u32) -> u32 {
        self.0
    }
}

/// 中斷是「車過不去」：不能坐過去，也不能在另一頭搭同一班
#[test]
fn a_blocked_edge_stops_the_train_there() {
    let g = graph(4, &[&[(0, 100), (1, 200), (2, 300), (3, 400)]]);
    let table = Timetable::new(&g, &[0]);
    let mut options = QueryOptions::default();
    options.block_between(1, 2);
    let mut search = McSearch::default();
    search.run(&table, 0, 0, 1, &options, &NoCost);
    assert_eq!(points(&search, 1), [(1, 200, 0)]);
    assert!(search.front(2).is_empty() && search.front(3).is_empty());
    // 人已經在中斷處的另一頭，這一班還是沒有開過來
    search.run(&table, 2, 0, 1, &options, &NoCost);
    assert!(search.front(3).is_empty());
    // 只斷反方向不影響這一班
    search.run(&table, 0, 0, 1, &QueryOptions { blocked_edges: vec![(2, 1)], ..Default::default() }, &NoCost);
    assert_eq!(points(&search, 3), [(1, 400, 0)]);
}

#[test]
fn costs_saturate_instead_of_wrapping() {
    let g = graph(3, &[&[(0, 100), (1, 200)], &[(1, 300), (2, 400)]]);
    let table = Timetable::new(&g, &[0]);
    let mut search = McSearch::default();
    search.run(&table, 0, 0, 1, &QueryOptions::default(), &Flat(u32::MAX - 1));
    assert_eq!(points(&search, 2), [(2, 400, u32::MAX)]);
    search.run(&table, 0, 0, 1, &QueryOptions { max_cost: Some(u32::MAX - 1), ..Default::default() }, &Flat(u32::MAX - 1));
    assert_eq!(points(&search, 1), [(1, 200, u32::MAX - 1)]);
    assert!(search.front(2).is_empty());
}
