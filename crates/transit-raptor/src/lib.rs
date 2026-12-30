//! 公共運輸時刻表路由（issue 191）。資料、假設與限制寫在 MODEL.md。
//!
//! 給瀏覽器的介面：`input(長度)` 要一塊空間、把 `wire` 格式寫進去、`load()`；之後每次 `query(起點, 出發秒, 運具遮罩)`，
//! 從 `output()` 讀 i32（回傳值是輪數 R）：R × 站數格，第 k 列是「搭 k 次車、而且比少搭幾次更早」的抵達秒數，沒有就是 `i32::MAX`。
//! 要走法就再叫 `journey(站, k)`，每段 6 格：班次（走路是 -1）、上車站、下車站、開車秒、到站秒、第幾天。
//! 核心沒有 unsafe；匯出函式的 `unsafe(no_mangle)` 只是 Rust 2024 的屬性寫法，沒有操作指標。
//!
//! # 範例
//!
//! ```
//! use transit_raptor::DAYS;
//! use transit_raptor::net::{Graph, Place, Station, Stop, Trip};
//! use transit_raptor::raptor::{Search, Timetable};
//!
//! // 合成班表：兩站、一班車
//! let station = Station { system: 0, code: String::new(), zh: String::new(), lon: 121.0, lat: 24.0, place: Place::Exact, change: 60 };
//! let stops = vec![Stop { station: 0, arr: 3600, dep: 3600 }, Stop { station: 1, arr: 4200, dep: 4200 }];
//! let graph = Graph { stations: vec![station.clone(), station], trips: vec![Trip { system: 0, no: "1".into(), stops }], walks: vec![] };
//! let table = Timetable::new(&graph, &DAYS);
//! let mut search = Search::default();
//! search.run(&table, 0, 3000, u32::MAX);
//! assert_eq!(search.best()[1], 4200);
//! ```

#![deny(missing_docs)]

pub mod mcraptor;
pub mod net;
#[doc(hidden)]
pub mod oracle;
pub mod raptor;
#[cfg(feature = "wasm")]
pub mod wasm;
pub mod wire;

use raptor::{Leg, Search, Timetable};
use std::sync::Mutex;

/// 班表重複的日子：凌晨還在跑的是前一天的班次；晚上出發會跨到隔天
pub const DAYS: [i32; 3] = [-1, 0, 1];

struct Loaded {
    graph: net::Graph,
    table: Timetable,
    search: Search,
}

static INPUT: Mutex<Vec<u8>> = Mutex::new(Vec::new());
static LOADED: Mutex<Option<Loaded>> = Mutex::new(None);
static OUTPUT: Mutex<Vec<i32>> = Mutex::new(Vec::new());

/// 要一塊 `len` 個位元組的輸入空間
#[allow(unsafe_code)]
#[unsafe(no_mangle)]
pub extern "C" fn input(len: u32) -> *mut u8 {
    let Ok(mut v) = INPUT.lock() else { return std::ptr::null_mut() };
    *v = vec![0; len as usize];
    v.as_mut_ptr()
}

/// 讀班表、建索引；回傳站數，格式不對回 0
#[allow(unsafe_code)]
#[unsafe(no_mangle)]
pub extern "C" fn load() -> u32 {
    let (Ok(mut data), Ok(mut loaded)) = (INPUT.lock(), LOADED.lock()) else { return 0 };
    let Some(graph) = wire::decode(&std::mem::take(&mut *data)) else { return 0 };
    let table = Timetable::new(&graph, &DAYS);
    let n = table.stations() as u32;
    *loaded = Some(Loaded { graph, table, search: Search::default() });
    n
}

/// 從 `origin` 在 `depart` 秒出發。`mask` 的位元照 `net::SYSTEMS` 的順序。回傳輪數，還沒 `load` 或站不存在回 0
#[allow(unsafe_code)]
#[unsafe(no_mangle)]
pub extern "C" fn query(origin: u32, depart: i32, mask: u32) -> u32 {
    let (Ok(mut loaded), Ok(mut out)) = (LOADED.lock(), OUTPUT.lock()) else { return 0 };
    let Some(l) = loaded.as_mut() else { return 0 };
    let n = l.table.stations() as u32;
    if origin >= n || !(0..net::DAY).contains(&depart) {
        return 0;
    }
    l.search.run(&l.table, origin, depart, mask);
    let rounds = l.search.rides() + 1;
    out.clear();
    out.extend((0..rounds).flat_map(|k| (0..n).map(move |s| (k, s))).map(|(k, s)| l.search.at(k, s)));
    rounds as u32
}

/// 上一次 `query` 到 `station`、搭 `k` 次車的走法；回傳有幾段
#[allow(unsafe_code)]
#[unsafe(no_mangle)]
pub extern "C" fn journey(station: u32, k: u32) -> u32 {
    let (Ok(loaded), Ok(mut out)) = (LOADED.lock(), OUTPUT.lock()) else { return 0 };
    let Some(l) = loaded.as_ref() else { return 0 };
    if station as usize >= l.table.stations() {
        return 0;
    }
    let legs = l.search.journey(&l.table, &l.graph, station, k as usize);
    out.clear();
    for leg in &legs {
        out.extend(match *leg {
            Leg::Walk { from, to, start, end } => [-1, from as i32, to as i32, start, end, 0],
            Leg::Ride { trip, day, start, end, .. } => [trip as i32, start.station as i32, end.station as i32, start.dep, end.arr, day],
        });
    }
    legs.len() as u32
}

/// 輸出陣列的位址；下一次 `query`、`journey` 會換位置
#[allow(unsafe_code)]
#[unsafe(no_mangle)]
pub extern "C" fn output() -> *const i32 {
    OUTPUT.lock().map_or(std::ptr::null(), |v| v.as_ptr())
}
