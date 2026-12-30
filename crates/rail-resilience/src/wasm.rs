//! `wasm` feature：給用 `wasm-bindgen` 打包的 JavaScript 呼叫端的薄封裝。倉庫原本的 C ABI 匯出不受影響。
#![allow(unsafe_code)] // `wasm_bindgen` 巨集產生的匯出程式碼

use wasm_bindgen::prelude::{JsError, wasm_bindgen};

use crate::sim::{Effect, Incident, Model, Params, Strategy};
use crate::wire::{self, MAX_TIME};

/// 解班表檔、跑一次。策略與事故種類的編號、回傳排列都同 C ABI 的 `run`
///
/// # Errors
/// 班表檔不合格式、邊不存在，或開始、持續時間超出範圍
#[wasm_bindgen(js_name = railResilienceRun)]
pub fn run(data: &[i32], strategy: u32, kind: u32, edge: u32, start: i32, duration: i32) -> Result<Vec<i32>, JsError> {
    let (net, trains) = wire::decode(data).ok_or_else(|| JsError::new("invalid timetable data"))?;
    let effect = match kind {
        1 => Some(Effect::Closure),
        2 => Some(Effect::Slow),
        _ => None,
    };
    let in_range = |t: i32| (0..=MAX_TIME).contains(&t);
    if effect.is_some() && !(in_range(start) && in_range(duration) && (edge as usize) < net.edges.len()) {
        return Err(JsError::new("incident out of range"));
    }
    let strategy = match strategy {
        1 => Strategy::StrictOrder,
        2 => Strategy::ExpressFirst,
        _ => Strategy::Overtake,
    };
    let r = Model::new(&net, &trains, Params::default()).run(effect.map(|effect| Incident { edge, effect, start, duration }), strategy);
    let mut out = vec![i32::try_from(r.total).unwrap_or(i32::MAX), r.affected as i32, r.recovery, r.forced as i32];
    out.extend(r.terminal);
    Ok(out)
}
