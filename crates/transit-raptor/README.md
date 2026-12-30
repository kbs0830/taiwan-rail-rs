# transit-raptor

RAPTOR timetable routing: earliest arrival from one station to every other, by number of rides. Pure Rust, no dependencies by default; the `wasm` feature adds a thin `wasm-bindgen` wrapper.

The `mcraptor` module adds a second criterion, an additive per-leg cost, and queries with closed track sections or cancelled routes
(`cargo run -p transit-raptor --example mcraptor_pareto`). Fares that get cheaper when bought as one through ticket are not additive and are not handled.

No timetable or network data is included. Results are model output, not the real performance of any line;
assumptions and limits are in [MODEL.md](MODEL.md) (in Chinese, as are the API docs).

Part of [taiwan-rail-rs](https://github.com/kbs0830/taiwan-rail-rs). Licensed under `MIT OR Apache-2.0`.
