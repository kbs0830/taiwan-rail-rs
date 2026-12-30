//! `wasm` feature：給用 `wasm-bindgen` 打包的 JavaScript 呼叫端的薄封裝。倉庫原本的 C ABI 匯出不受影響。
#![allow(unsafe_code)] // `wasm_bindgen` 巨集產生的匯出程式碼

use wasm_bindgen::prelude::{JsError, wasm_bindgen};

use crate::params::INPUTS;

/// 同 `crate::scenario`。`input` 的長度必須是 32
///
/// # Errors
/// 長度不對
#[wasm_bindgen(js_name = railLabScenario)]
pub fn scenario(input: &[f64]) -> Result<Vec<f32>, JsError> {
    let input: &[f64; INPUTS] = input.try_into().map_err(|_| JsError::new("input must have 32 numbers"))?;
    Ok(crate::scenario(input))
}
