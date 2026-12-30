//! 100 組隨機合成網路，RAPTOR 對時間展開 Dijkstra，逐站比 Pareto 集合。

use transit_raptor::net::{DAY, Graph, Place, Station, Stop, Trip, Walk};
use transit_raptor::raptor::{Leg, NEVER, Search, Timetable};
use transit_raptor::{DAYS, oracle, wire};

const NETWORKS: u64 = 100;
const QUERIES: usize = 12;
const SYSTEMS: u32 = 3;
const HORIZON: i32 = DAY + DAY / 2;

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
    /// 0～n-1
    fn to(&mut self, n: i32) -> i32 {
        (self.next() % n as u64) as i32
    }
    fn chance(&mut self, percent: i32) -> bool {
        self.to(100) < percent
    }
}

/// 時間都是 5 分鐘的倍數（步行與轉乘是 1 分鐘的倍數），所以同時到站、剛好趕上很常發生
fn network(seed: u64) -> Graph {
    let mut r = Rng::new(seed);
    let n = 8 + r.to(10);
    let station = |r: &mut Rng, i: i32| Station {
        system: (i % 3) as u8,
        code: i.to_string(),
        zh: String::new(),
        lon: 121.0,
        lat: 24.0,
        place: Place::Exact,
        change: r.to(6) * 60,
    };
    let stations: Vec<Station> = (0..n).map(|i| station(&mut r, i)).collect();
    // 步行：一條鏈 a-b-c 保證有「走路接走路」，再加幾條隨機的
    let mut walks = Vec::new();
    let mut both = |a: i32, b: i32, seconds: i32| {
        if a != b {
            walks.extend([Walk { from: a as u32, to: b as u32, seconds }, Walk { from: b as u32, to: a as u32, seconds }]);
        }
    };
    let a = r.to(n);
    for k in 0..2 {
        both((a + k) % n, (a + k + 1) % n, (2 + r.to(6)) * 60);
    }
    for _ in 0..r.to(4) {
        both(r.to(n), r.to(n), (2 + r.to(12)) * 60);
    }
    let mut trips = Vec::new();
    let mut line = |r: &mut Rng, stops: &[i32], system: u8| {
        for k in 0..2 + r.to(8) {
            // 三成在 21 點之後發車，會跨日
            let mut t = if r.chance(30) { 75_600 + r.to(36) * 300 } else { r.to(24 * 12) * 300 };
            let mut list = Vec::new();
            for &s in stops {
                let arr = t;
                t += r.to(3) * 300;
                list.push(Stop { station: s as u32, arr, dep: t });
                // 每班車的行車時間不同：有快有慢，會超車；也有 0 分鐘的
                t += r.to(8) * 300;
            }
            trips.push(Trip { system, no: format!("{system}-{k}"), stops: list });
        }
    };
    for i in 0..3 + r.to(4) {
        let mut stops: Vec<i32> = (0..n).collect();
        for j in (1..n).rev() {
            stops.swap(j as usize, r.to(j + 1) as usize);
        }
        stops.truncate(3 + r.to(4) as usize);
        line(&mut r, &stops, (i % 3) as u8);
        stops.reverse();
        line(&mut r, &stops, (i % 3) as u8);
    }
    // 環狀線：同一班車繞兩圈
    let (from, len) = (r.to(n), 3 + r.to(3));
    let ring: Vec<i32> = (0..len * 2 + 1).map(|k| (from + (k % len) * 2) % n).collect();
    line(&mut r, &ring, 2);
    Graph { stations, trips, walks }
}

/// 每一段都真的存在、接得上，最後的時刻就是標籤
fn follow(g: &Graph, (origin, depart, mask): (u32, i32, u32), legs: &[Leg], goal: (u32, i32), seen: &mut Seen) {
    let (mut at, mut now, mut start) = (origin, depart, true);
    for leg in legs {
        match *leg {
            Leg::Walk { from, to, start: s, end } => {
                assert_eq!((from, s), (at, now));
                let direct = g.walks.iter().any(|w| w.from == from && w.to == to && w.seconds == end - s);
                seen.walk_walk += usize::from(!direct);
                (at, now) = (to, end);
            }
            Leg::Ride { trip, day, on, off, start: a, end: b } => {
                let t = &g.trips[trip as usize];
                assert!(on < off && mask >> t.system & 1 == 1);
                let real = |p: u32| (t.stops[p as usize].station, t.stops[p as usize].arr + day * DAY, t.stops[p as usize].dep + day * DAY);
                assert_eq!((a.station, a.arr, a.dep), real(on));
                assert_eq!((b.station, b.arr, b.dep), real(off));
                let change = if start { 0 } else { g.stations[at as usize].change };
                assert!(a.station == at && a.dep >= now + change);
                seen.tight += usize::from(!start && change > 0 && a.dep == now + change);
                seen.midnight += usize::from(day != 0 || (a.dep < DAY && b.arr >= DAY));
                seen.ring += usize::from(t.stops[on as usize + 1..off as usize].iter().any(|s| s.station == t.stops[0].station));
                (at, now) = (b.station, b.arr);
            }
        }
        start = false;
    }
    assert_eq!((at, now), goal);
}

/// 每一種麻煩的情況，真的出現在答案裡幾次
#[derive(Default, Debug)]
struct Seen {
    pareto: usize,
    walk_walk: usize,
    midnight: usize,
    tight: usize,
    ring: usize,
    ties: usize,
    unreachable: usize,
    choice: usize,
}

#[test]
fn hundred_networks_match_the_oracle() {
    let mut seen = Seen::default();
    let mut search = Search::default();
    for seed in 1..=NETWORKS {
        let g = network(seed);
        // 經過一次編碼再讀回來也要一樣
        let packed = wire::decode(&wire::encode(&g).unwrap()).unwrap();
        let table = Timetable::new(&g, &DAYS);
        let again = Timetable::new(&packed, &DAYS);
        let mut r = Rng::new(seed + 1_000_000);
        for q in 0..QUERIES {
            let origin = r.to(g.stations.len() as i32) as u32;
            // 有一部分在半夜，會用到前一天的班次
            let depart = if q % 3 == 0 { r.to(180) * 60 } else { r.to(1440) * 60 };
            let mask = if q % 4 == 0 { 1 + r.to((1 << SYSTEMS) - 1) as u32 } else { (1 << SYSTEMS) - 1 };
            let want = oracle::pareto(&g, &DAYS, origin, depart, mask, HORIZON);
            search.run(&again, origin, depart, mask);
            let coded: Vec<Vec<_>> = (0..g.stations.len() as u32).map(|s| search.pareto(s).filter(|x| x.1 <= HORIZON).collect()).collect();
            assert_eq!(coded, want, "編碼後 seed {seed} query {q}");
            search.run(&table, origin, depart, mask);
            for s in 0..g.stations.len() as u32 {
                let got: Vec<(usize, i32)> = search.pareto(s).filter(|x| x.1 <= HORIZON).collect();
                assert_eq!(got, want[s as usize], "seed {seed} query {q} station {s}");
                // 「搭 k 次以內」的最早抵達也逐輪一致
                for k in 0..=search.rides() {
                    let within = |list: &[(usize, i32)]| list.iter().filter(|x| x.0 <= k).map(|x| x.1).min();
                    assert_eq!(within(&got), within(&want[s as usize]));
                }
                for &(k, at) in &got {
                    follow(&g, (origin, depart, mask), &search.journey(&table, &g, s, k), (s, at), &mut seen);
                }
                seen.pareto += got.len();
                seen.choice += usize::from(got.len() > 1);
                seen.unreachable += usize::from(got.is_empty());
                let same = |t: &&Trip| t.stops.iter().any(|x| x.station == s && got.iter().any(|g| (0..DAY).contains(&g.1) && x.arr == g.1));
                seen.ties += usize::from(g.trips.iter().filter(same).count() > 1);
            }
        }
    }
    println!("{NETWORKS} 組 × {QUERIES} 次查詢：{seen:?}");
    for (name, count) in [
        ("步行接步行", seen.walk_walk),
        ("跨日", seen.midnight),
        ("剛好趕上最小轉乘時間", seen.tight),
        ("環狀線繞過起點", seen.ring),
        ("同時到站", seen.ties),
        ("多於一個 Pareto 解", seen.choice),
        ("到不了", seen.unreachable),
    ] {
        assert!(count >= 20, "{name} 只出現 {count} 次，測資沒測到");
    }
}

#[test]
fn broken_files_are_refused() {
    let bytes = wire::encode(&network(1)).unwrap();
    for cut in 0..bytes.len() {
        assert!(wire::decode(&bytes[..cut]).is_none());
    }
    let mut r = Rng::new(9);
    for _ in 0..2000 {
        let mut b = bytes.clone();
        let i = 4 + r.to(b.len() as i32 - 4) as usize;
        b[i] = r.next() as u8;
        // 不能當掉；讀得過的，查詢也不能當掉
        if let Some(g) = wire::decode(&b) {
            Search::default().run(&Timetable::new(&g, &[0]), 0, 0, u32::MAX);
        }
    }
}

#[test]
fn before_midnight_uses_todays_trains() {
    let station = |i: u32| Station { system: 0, code: i.to_string(), zh: String::new(), lon: 121.0, lat: 24.0, place: Place::Exact, change: 0 };
    let stop = |station, t| Stop { station, arr: t, dep: t };
    let g = Graph {
        stations: (0..2).map(station).collect(),
        trips: vec![Trip { system: 0, no: "1".into(), stops: vec![stop(0, DAY - 600), stop(1, DAY + 1200)] }],
        walks: vec![],
    };
    let t = Timetable::new(&g, &DAYS);
    let mut s = Search::default();
    s.run(&t, 0, DAY - 600, 1);
    assert_eq!(s.best()[1], DAY + 1200);
    // 錯過了就等隔天同一班
    s.run(&t, 0, DAY - 599, 1);
    assert_eq!(s.best()[1], 2 * DAY + 1200);
    s.run(&t, 0, 0, 2);
    assert_eq!(s.best()[1], NEVER);
}

/// 單準則查詢的結果（Pareto 集合與每一段走法）鎖住：加多準則之前算出來的指紋，之後改共用的索引不能讓它變
#[test]
fn single_criterion_results_are_frozen() {
    let mut hash = 0xcbf2_9ce4_8422_2325_u64;
    let mut search = Search::default();
    for seed in 1..=NETWORKS {
        let g = network(seed);
        let table = Timetable::new(&g, &DAYS);
        let mut r = Rng::new(seed + 2_000_000);
        for _ in 0..QUERIES {
            search.run(&table, r.to(g.stations.len() as i32) as u32, r.to(1440) * 60, u32::MAX);
            for s in 0..g.stations.len() as u32 {
                for (k, at) in search.pareto(s) {
                    let line = format!("{s} {k} {at} {:?}", search.journey(&table, &g, s, k));
                    hash = line.bytes().fold(hash, |h, b| (h ^ u64::from(b)).wrapping_mul(0x100_0000_01b3));
                }
            }
        }
    }
    assert_eq!(hash, 0x5918_04d6_7934_0d38);
}
