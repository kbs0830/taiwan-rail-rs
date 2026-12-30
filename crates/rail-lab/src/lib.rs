//! RailLab：三種鐵道閉塞的最小班距與延誤傳播。公式、參數出處與限制寫在 MODEL.md。
//!
//! 給瀏覽器的介面：把 32 個數字寫進 `input()` 指的位置，呼叫 `run()`，再從 `output()` 讀 f32。
//! 快慢車待避是 `mixed_input()`＋`mixed()`、節能駕駛是 `eco_input()`＋`eco()`、前車誤點的綠波是 `wave_input()`＋`wave()`，結果一樣從 `output()` 讀。
//! 核心沒有 unsafe；匯出函式的 `unsafe(no_mangle)` 只是 Rust 2024 的屬性寫法，沒有操作指標。
//!
//! # 範例
//!
//! ```
//! use rail_lab::{FORMAT, params::PRESETS, scenario};
//!
//! // 內建的參考列車：算三種閉塞的班距與軌跡
//! let out = scenario(&PRESETS[1]);
//! assert_eq!(out[0], FORMAT);
//! ```

#![deny(missing_docs)]

pub mod eco;
pub mod headway;
pub mod mixed;
pub mod motion;
pub mod params;
pub mod signal;
pub mod sim;
#[cfg(feature = "wasm")]
pub mod wasm;
pub mod wave;

use eco::ECO_INPUTS;
use headway::{at_speed, free_run, required_block, separation, with_stops};
use mixed::MIXED_INPUTS;
use motion::{Braking, DT};
use params::{INPUTS, PRESETS, Params};
use signal::{MODES, grid};
use std::sync::Mutex;
use wave::WAVE_INPUTS;

/// 輸出的格式版本；改了排列就加一，`engine.ts` 會檢查
pub const FORMAT: f32 = 1.0;
/// 每班車大約最多存幾個取樣點
const SAMPLES: usize = 600;
/// 模擬時每幾步先記一次（4 步＝1 秒）；輸出的間隔是它的整數倍
const KEEP: usize = 4;
/// `scenario` 輸出的檔頭格數
pub const HEAD: usize = 8;
/// `scenario` 輸出裡每種閉塞的格數
pub const PER_MODE: usize = 6;

/// 算一個情境。排列：
/// 檔頭 8 格｜每種閉塞 6 格｜計畫到離站（站數 × 2）｜每種閉塞每班車每站的到、離｜每種閉塞每班車每個取樣點的位置、速度、許可終點
pub fn scenario(input: &[f64; INPUTS]) -> Vec<f32> {
    let mut p = Params::from_input(input);
    let brk = Braking::new(&p);
    // 固定閉塞太短，看到紅燈就煞不住：不夠長的一律當成最短的長度
    let required = required_block(&p, &brk);
    p.block_fixed = p.block_fixed.max(required);
    let plan = free_run(&p, &brk);
    // 後車要排多久的隊，跑完才知道：三種都先跑完，再照最久的那一種決定取樣間隔。用班表估的話，班距太短時後面會被截掉
    let runs = MODES.map(|mode| {
        let (mut n, mut rows) = (0usize, Vec::<f32>::new());
        let done = sim::simulate(&p, &brk, &plan, mode, |_, trains| {
            if n.is_multiple_of(KEEP) {
                for tr in trains {
                    rows.extend(if tr.present && !tr.gone {
                        [tr.state.x as f32, tr.state.v as f32, tr.authority_end().min(1e9) as f32]
                    } else {
                        [f32::NAN; 3]
                    });
                }
            }
            n += 1;
        });
        (done, rows)
    });
    let width = p.trains * 3;
    let longest = runs.iter().map(|(_, rows)| rows.len() / width).max().unwrap_or(0);
    let stride = longest.div_ceil(SAMPLES).max(1);
    // 最後多一格：取樣一定蓋過最後一班離開的時刻
    let samples = longest.div_ceil(stride) + 1;

    let mut out = vec![FORMAT, p.trains as f32, p.stations as f32, ((stride * KEEP) as f64 * DT) as f32, samples as f32];
    out.extend([p.spacing as f32, p.length as f32, brk.distance(&p, p.vmax, 0.0) as f32]);
    for mode in MODES {
        let g = grid(&p, mode);
        let h = with_stops(&p, &brk, &plan, mode);
        out.extend([
            h.seconds as f32,
            h.at as f32,
            at_speed(&p, &brk, &g, mode, p.vmax) as f32,
            separation(&p, &brk, &g, mode, p.vmax) as f32,
            g.len as f32,
            required as f32,
        ]);
    }
    for k in 0..p.stations {
        out.extend([plan.arrive[k.min(plan.arrive.len() - 1)] as f32, plan.depart[k.min(plan.depart.len() - 1)] as f32]);
    }
    for (done, _) in &runs {
        for tr in done {
            for k in 0..p.stations {
                let get = |v: &[f64]| v.get(k).map_or(f32::NAN, |t| *t as f32);
                out.extend([get(&tr.arrive), get(&tr.depart)]);
            }
        }
    }
    for (_, rows) in &runs {
        for k in 0..p.trains {
            for i in 0..samples {
                let at = i * stride * width + k * 3;
                out.extend_from_slice(rows.get(at..at + 3).unwrap_or(&[f32::NAN; 3]));
            }
        }
    }
    out
}

/// 快慢車待避的輸出格式；改了排列就加一。2 是「每一站都給軌跡、不挑最好的」那一種
pub const MIXED_FORMAT: f32 = 1.0;
/// 「每一站都給軌跡」的輸出格式版本
pub const EVERY_FORMAT: f32 = 2.0;
/// 快慢車待避輸出的檔頭格數
pub const MIXED_HEAD: usize = 8;
/// 每個方案幾格
pub const PER_PLAN: usize = 5;

/// 快慢車待避。排列：
/// 檔頭 8 格（格式、班數、站數、站距、取樣間隔、取樣數、方案數、只跑慢車的最小間隔）
/// ｜每個方案 5 格（到終點晚幾秒的總和、乘客 × 晚幾秒、壓縮後幾秒、佔用率、一班快車等於幾班慢車）：不待避、每一個中間站、逐對挑出來最好的
/// ｜最好的方案每班車在哪一站待避｜不待避與最好的方案：每班車每站的到、離，再來每個取樣點的位置、速度。算不出來的是 NaN
///
/// 最後那 16 格的第 13 格是 1 時不逐對挑（那是最花時間的一步）：方案只有不待避與每一個中間站，沒有「最好的方案」那一段，每個方案都有到離與取樣
pub fn mixed_scenario(input: &[f64; MIXED_INPUTS]) -> Vec<f32> {
    let every = input[mixed::EVERY] == 1.0;
    let format = if every { EVERY_FORMAT } else { MIXED_FORMAT };
    let c = mixed::Case::from_input(input);
    let l = &c.line;
    let (Some(slow), Some(fast)) = (mixed::solo(l, mixed::SLOW, 0), mixed::solo(l, mixed::FAST, 0)) else { return vec![format] };
    let free = [slow, fast];
    let starts = mixed::starts(&c);
    let n = c.kinds.len();
    let stops = l.stations - 1;
    let found = (!every).then(|| mixed::search(&c, &free));
    let drawn: Vec<mixed::Plan> = match &found {
        Some(f) => vec![mixed::uniform(&c, 0), f.best.clone()],
        None => (0..stops).map(|k| mixed::uniform(&c, k)).collect(),
    };
    let runs: Vec<_> = drawn
        .iter()
        .map(|plan| {
            let (mut step, mut rows) = (0usize, Vec::<f32>::new());
            let done = mixed::simulate(l, &c.kinds, plan, &starts, |_, trains| {
                if step.is_multiple_of(KEEP) {
                    rows.extend(trains.iter().flat_map(|t| if t.present && !t.gone { [t.state.x as f32, t.state.v as f32] } else { [f32::NAN; 2] }));
                }
                step += 1;
            });
            (done, rows)
        })
        .collect();
    let longest = runs.iter().map(|(_, rows)| rows.len() / (n * 2)).max().unwrap_or(0);
    let stride = longest.div_ceil(SAMPLES).max(1);
    let samples = longest.div_ceil(stride) + 1;
    let mut plans: Vec<(Option<mixed::Cost>, mixed::Plan)> = (0..stops)
        .map(|k| {
            let cost = match &found {
                Some(f) => f.uniform[k],
                None => runs[k].0.as_ref().map(|t| mixed::cost(&c, &free, t)),
            };
            (cost, mixed::uniform(&c, k))
        })
        .collect();
    plans.extend(found.as_ref().map(|f| (f.cost, f.best.clone())));
    let mut paths = mixed::Paths::default();
    let used = mixed::occupancy(&c, &mut paths, &plans[0].1).map_or(f64::NAN, |o| o.slow_only);
    let mut out = vec![format, n as f32, l.stations as f32, l.spacing as f32];
    out.extend([((stride * KEEP) as f64 * DT) as f32, samples as f32, plans.len() as f32, used as f32]);
    for (cost, plan) in &plans {
        let (a, b) = cost.map_or((f64::NAN, f64::NAN), |c| (c.trains, c.riders));
        let o = mixed::occupancy(&c, &mut paths, plan).map_or([f64::NAN; 3], |o| [o.seconds, o.rate, o.slow_lost]);
        out.extend([a, b, o[0], o[1], o[2]].map(|v| v as f32));
    }
    if let Some(f) = &found {
        out.extend(f.best.iter().map(|k| *k as f32));
    }
    for (done, rows) in &runs {
        for i in 0..n {
            for k in 0..l.stations {
                out.extend(done.as_ref().map_or([f32::NAN; 2], |d| [d[i].arrive[k] as f32, d[i].depart[k] as f32]));
            }
        }
        for i in 0..n {
            for s in 0..samples {
                let at = (s * stride * n + i) * 2;
                out.extend_from_slice(rows.get(at..at + 2).unwrap_or(&[f32::NAN; 2]));
            }
        }
    }
    out
}

/// 節能駕駛的輸出格式；改了排列就加一
pub const ECO_FORMAT: f32 = 1.0;
/// 多給 0%、2%……20% 時間各算一次
pub const ECO_CURVE: usize = 11;
/// 速度曲線幾格（含頭尾）
pub const ECO_SPEEDS: usize = 101;

/// 節能駕駛。排列：格式、全速趕點幾秒｜多給 0～20% 時間：時間、最省的 kWh、基準的 kWh，各 11 組
/// ｜全速、基準、最省三種開法各 7 格（時間、牽引 kWh、煞車 kWh、淨用電 kWh、定速 m/s、惰行起點 m、煞車起點 m）
/// ｜三種開法的速度曲線各 101 格。這一段爬不上去就只有一格
pub fn eco_scenario(input: &[f64; ECO_INPUTS]) -> Vec<f32> {
    let (leg, extra) = eco::Leg::from_input(input);
    let Some(fast) = leg.fastest() else { return vec![ECO_FORMAT] };
    let quickest = fast.trip.time;
    let mut out = vec![ECO_FORMAT, quickest as f32];
    for i in 0..ECO_CURVE {
        let time = quickest * (1.0 + i as f64 * 0.02);
        let of = |b: Option<eco::Best>| b.map_or(f32::NAN, |b| leg.energy(&b.trip) as f32);
        out.extend([time as f32, of(leg.solve(time)), of(leg.baseline(time))]);
    }
    let time = quickest * (1.0 + extra);
    let drives = [Some(fast), leg.baseline(time), leg.solve(time)];
    for b in &drives {
        out.extend(b.map_or([f32::NAN; 7], |b| {
            let kwh = |j: f64| (j / 3.6e6) as f32;
            let (t, d) = (&b.trip, &b.drive);
            [t.time as f32, kwh(t.traction), kwh(t.braking), leg.energy(t) as f32, d.cruise as f32, d.coast as f32, leg.brake_point(d).0 as f32]
        }));
    }
    for b in &drives {
        let v = b.map_or(vec![], |b| leg.speeds(&b.drive));
        out.extend((0..ECO_SPEEDS).map(|i| v.get(i * eco::CELLS / (ECO_SPEEDS - 1)).map_or(f32::NAN, |v| *v as f32)));
    }
    out
}

/// 綠波的輸出格式；改了排列就加一
pub const WAVE_FORMAT: f32 = 1.0;
/// 綠波的速度曲線幾格（含頭尾）：站距 6 公里時每 50 公尺一格，號誌前的停車點剛好落在格子上
pub const WAVE_SPEEDS: usize = 121;
/// 綠波輸出的檔頭格數
pub const WAVE_HEAD: usize = 5;
/// 每一種開法幾格
pub const WAVE_PER_RUN: usize = 7;

/// 前車誤點時的綠波。排列：格式、站距、停車號誌機位置、注意號誌機位置、後車最早幾秒看得到號誌開了
/// ｜照常開、提早放慢各 7 格（速度上限 m/s、到站秒、牽引 kWh、煞車 kWh、淨用電 kWh、途中停幾次、停幾秒）
/// ｜兩種開法的速度曲線各 121 格（m/s，等距離）。開不到下一站就只有一格
pub fn wave_scenario(input: &[f64; WAVE_INPUTS]) -> Vec<f32> {
    let Some(case) = wave::Case::from_input(input) else { return vec![WAVE_FORMAT] };
    let Some((usual, early)) = case.compare() else { return vec![WAVE_FORMAT] };
    let station = case.p.spacing;
    let mut out = vec![WAVE_FORMAT, station as f32, case.home() as f32, case.distant() as f32, case.opens() as f32];
    let kwh = |j: f64| (j / 3.6e6) as f32;
    for r in [&usual, &early] {
        out.extend([r.cap as f32, r.time as f32, kwh(r.traction), kwh(r.braking), r.net as f32, r.stops as f32, r.waited as f32]);
    }
    for r in [&usual, &early] {
        let mut at = 0;
        out.extend((0..WAVE_SPEEDS).map(|i| {
            let x = station * i as f64 / (WAVE_SPEEDS - 1) as f64;
            // 車停在終點前幾公分，最後一格一定是 0
            while at + 1 < r.trace.len() && r.trace[at].x < x - 0.3 {
                at += 1;
            }
            if i + 1 == WAVE_SPEEDS { 0.0 } else { r.trace[at].v as f32 }
        }));
    }
    out
}

static WAVE: Mutex<[f64; WAVE_INPUTS]> = Mutex::new(wave::DEMO);
static INPUT: Mutex<[f64; INPUTS]> = Mutex::new([0.0; INPUTS]);
static MIXED: Mutex<[f64; MIXED_INPUTS]> = Mutex::new(mixed::DEMO);
static ECO: Mutex<[f64; ECO_INPUTS]> = Mutex::new(eco::DEMO);
static OUTPUT: Mutex<Vec<f32>> = Mutex::new(Vec::new());

/// 輸入陣列的位址（32 個 f64）
#[allow(unsafe_code)]
#[unsafe(no_mangle)]
pub extern "C" fn input() -> *const f64 {
    INPUT.lock().map_or(std::ptr::null(), |v| v.as_ptr())
}

/// 把第 n 組參考列車寫進輸入陣列；沒有這一組就回傳 0
#[allow(unsafe_code)]
#[unsafe(no_mangle)]
pub extern "C" fn preset(n: u32) -> u32 {
    let (Some(src), Ok(mut dst)) = (PRESETS.get(n as usize), INPUT.lock()) else { return 0 };
    *dst = *src;
    1
}

/// 照輸入陣列算，回傳輸出有幾個 f32
#[allow(unsafe_code)]
#[unsafe(no_mangle)]
pub extern "C" fn run() -> u32 {
    let (Ok(input), Ok(mut out)) = (INPUT.lock(), OUTPUT.lock()) else { return 0 };
    *out = scenario(&input);
    out.len() as u32
}

/// 輸出陣列的位址；`run()` 之後才有意義，下一次 `run()` 會換位置
#[allow(unsafe_code)]
#[unsafe(no_mangle)]
pub extern "C" fn output() -> *const f32 {
    OUTPUT.lock().map_or(std::ptr::null(), |v| v.as_ptr())
}

/// 快慢車待避的輸入（80 個 f64）；一開始是示範情境
#[allow(unsafe_code)]
#[unsafe(no_mangle)]
pub extern "C" fn mixed_input() -> *const f64 {
    MIXED.lock().map_or(std::ptr::null(), |v| v.as_ptr())
}

/// 算快慢車待避，回傳輸出有幾個 f32
#[allow(unsafe_code)]
#[unsafe(no_mangle)]
pub extern "C" fn mixed() -> u32 {
    let (Ok(input), Ok(mut out)) = (MIXED.lock(), OUTPUT.lock()) else { return 0 };
    *out = mixed_scenario(&input);
    out.len() as u32
}

/// 節能駕駛的輸入（44 個 f64）；一開始是示範情境
#[allow(unsafe_code)]
#[unsafe(no_mangle)]
pub extern "C" fn eco_input() -> *const f64 {
    ECO.lock().map_or(std::ptr::null(), |v| v.as_ptr())
}

/// 算節能駕駛，回傳輸出有幾個 f32
#[allow(unsafe_code)]
#[unsafe(no_mangle)]
pub extern "C" fn eco() -> u32 {
    let (Ok(input), Ok(mut out)) = (ECO.lock(), OUTPUT.lock()) else { return 0 };
    *out = eco_scenario(&input);
    out.len() as u32
}

/// 綠波的輸入（34 個 f64）；一開始是示範情境
#[allow(unsafe_code)]
#[unsafe(no_mangle)]
pub extern "C" fn wave_input() -> *const f64 {
    WAVE.lock().map_or(std::ptr::null(), |v| v.as_ptr())
}

/// 算綠波，回傳輸出有幾個 f32
#[allow(unsafe_code)]
#[unsafe(no_mangle)]
pub extern "C" fn wave() -> u32 {
    let (Ok(input), Ok(mut out)) = (WAVE.lock(), OUTPUT.lock()) else { return 0 };
    *out = wave_scenario(&input);
    out.len() as u32
}
