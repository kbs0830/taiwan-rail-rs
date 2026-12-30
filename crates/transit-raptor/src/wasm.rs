//! `wasm` feature：給用 `wasm-bindgen` 打包的 JavaScript 呼叫端的薄封裝。倉庫原本的 C ABI 匯出不受影響。
#![allow(unsafe_code)] // `wasm_bindgen` 巨集產生的匯出程式碼

use wasm_bindgen::prelude::{JsError, wasm_bindgen};

use crate::raptor::{Search, Timetable};
use crate::{DAYS, net, wire};

/// 解班表檔、從一站查到全部車站。回傳 輪數 × 站數 格，排列同 C ABI 的 `query`。
/// 每次呼叫都重建索引；要連續查很多次請直接用 Rust API
///
/// # Errors
/// 班表檔不合格式、起點不存在，或出發時刻超出一天
#[wasm_bindgen(js_name = transitRaptorQuery)]
pub fn query(data: &[u8], origin: u32, depart: i32, mask: u32) -> Result<Vec<i32>, JsError> {
    let graph = wire::decode(data).ok_or_else(|| JsError::new("invalid timetable data"))?;
    if origin as usize >= graph.stations.len() || !(0..net::DAY).contains(&depart) {
        return Err(JsError::new("origin or departure out of range"));
    }
    let table = Timetable::new(&graph, &DAYS);
    let mut search = Search::default();
    search.run(&table, origin, depart, mask);
    let stations = 0..table.stations() as u32;
    Ok((0..=search.rides()).flat_map(|k| stations.clone().map(move |s| (k, s))).map(|(k, s)| search.at(k, s)).collect())
}
