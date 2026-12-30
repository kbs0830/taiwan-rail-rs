# rail-lab

Train motion, minimum headway under fixed, distance-to-go and moving block, overtaking, eco-driving and green-wave advice. Pure Rust, no dependencies by default; the `wasm` feature adds a thin `wasm-bindgen` wrapper.

No timetable or network data is included. Results are model output, not the real performance of any line;
assumptions and limits are in [MODEL.md](MODEL.md) (in Chinese, as are the API docs).

Part of [taiwan-rail-rs](https://github.com/kbs0830/taiwan-rail-rs). Licensed under `MIT OR Apache-2.0`.
