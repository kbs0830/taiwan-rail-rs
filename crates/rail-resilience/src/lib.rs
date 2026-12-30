//! 台鐵連鎖延誤（issue 193）。模型、參數與限制寫在 MODEL.md。
//!
//! 給瀏覽器的介面：`input(長度)` 要一塊空間、把 `wire` 格式寫進去、`load()`；之後每次
//! `run(策略, 事故種類, 邊, 開始秒, 持續秒)`，再從 `output()` 讀 i32：總晚點秒、受影響班次、恢復秒、硬放行次數、每班終點晚點秒。
//! 核心沒有 unsafe；匯出函式的 `unsafe(no_mangle)` 只是 Rust 2024 的屬性寫法，沒有操作指標。
//!
//! # 範例
//!
//! ```
//! use rail_resilience::net::{Edge, Network, Stop, Train};
//! use rail_resilience::sim::{Effect, Incident, Model, Params, Strategy};
//!
//! // 合成路網：兩個節點、一條單線，一班車
//! let net = Network { nodes: 2, edges: vec![Edge { a: 0, b: 1, metres: 3000, kind: 0, single: true }] };
//! let stops = vec![Stop { node: 0, arr: 0, dep: 0 }, Stop { node: 1, arr: 300, dep: 300 }];
//! let train = Train { class: 0, express: false, line: 0, stops };
//! let model = Model::new(&net, &[train], Params::default());
//! let closure = Incident { edge: 0, effect: Effect::Closure, start: 0, duration: 600 };
//! assert!(model.run(Some(closure), Strategy::Overtake).total > 0);
//! assert_eq!(model.run(None, Strategy::Overtake).total, 0);
//! ```

#![deny(missing_docs)]

#[doc(hidden)]
pub mod check;
pub mod net;
pub mod sim;
#[cfg(feature = "wasm")]
pub mod wasm;
pub mod wire;

use sim::{Effect, Incident, Model, Params, Strategy};
use std::sync::Mutex;

static INPUT: Mutex<Vec<i32>> = Mutex::new(Vec::new());
static MODEL: Mutex<Option<Model>> = Mutex::new(None);
static OUTPUT: Mutex<Vec<i32>> = Mutex::new(Vec::new());

/// 要一塊 `len` 個 i32 的輸入空間
#[allow(unsafe_code)]
#[unsafe(no_mangle)]
pub extern "C" fn input(len: u32) -> *mut i32 {
    let Ok(mut v) = INPUT.lock() else { return std::ptr::null_mut() };
    *v = vec![0; len as usize];
    v.as_mut_ptr()
}

/// 讀輸入、展開班表；回傳班次數，格式不對回 0
#[allow(unsafe_code)]
#[unsafe(no_mangle)]
pub extern "C" fn load() -> u32 {
    let (Ok(data), Ok(mut model)) = (INPUT.lock(), MODEL.lock()) else { return 0 };
    let Some((net, trains)) = wire::decode(&data) else { return 0 };
    *model = Some(Model::new(&net, &trains, Params::default()));
    trains.len() as u32
}

/// 策略 0 可超過、1 完全不調度（嚴格照表定順序）、2 快車優先；事故 0 無、1 封閉、2 慢行。回傳輸出有幾個 i32（還沒 `load` 回 0）
#[allow(unsafe_code)]
#[unsafe(no_mangle)]
pub extern "C" fn run(strategy: u32, kind: u32, edge: u32, start: i32, duration: i32) -> u32 {
    let (Ok(model), Ok(mut out)) = (MODEL.lock(), OUTPUT.lock()) else { return 0 };
    let Some(model) = model.as_ref() else { return 0 };
    let effect = match kind {
        1 => Some(Effect::Closure),
        2 => Some(Effect::Slow),
        _ => None,
    };
    let incident = effect.map(|effect| Incident { edge, effect, start, duration });
    let strategy = match strategy {
        1 => Strategy::StrictOrder,
        2 => Strategy::ExpressFirst,
        _ => Strategy::Overtake,
    };
    let r = model.run(incident, strategy);
    out.clear();
    out.extend([i32::try_from(r.total).unwrap_or(i32::MAX), r.affected as i32, r.recovery, r.forced as i32]);
    out.extend(r.terminal);
    out.len() as u32
}

/// 輸出陣列的位址；下一次 `run` 會換位置
#[allow(unsafe_code)]
#[unsafe(no_mangle)]
pub extern "C" fn output() -> *const i32 {
    OUTPUT.lock().map_or(std::ptr::null(), |v| v.as_ptr())
}
