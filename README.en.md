# Taiwan Rail Engineering Toolkit (Rust + WebAssembly)

[中文](README.md)

Three independent railway engines in pure Rust (edition 2024), with no third-party dependencies. Each runs natively or as WebAssembly in the browser.

| crate | What it does | Interactive demo (in Chinese) |
|---|---|---|
| [`rail-lab`](crates/rail-lab/MODEL.md) | Train motion, minimum headway under fixed, distance-to-go and moving block, overtaking, eco-driving, green-wave advice | <https://kbs0830.com/land/rail-lab> |
| [`rail-resilience`](crates/rail-resilience/MODEL.md) | Discrete-event simulation of how delay spreads after a section is closed or slowed | <https://kbs0830.com/land/rail-resilience> |
| [`transit-raptor`](crates/transit-raptor/MODEL.md) | RAPTOR routing: earliest arrival from one station to every other, by number of rides | <https://kbs0830.com/land/rail-reach> |

```
your data (network, timetable, parameters)
        |
        +-- rail-lab        Params -> simulation -> headway, trajectories, energy
        +-- rail-resilience Network + Train -> Model::run(incident, strategy) -> delay per train
        +-- transit-raptor  Graph -> Timetable -> Search::run -> Pareto journeys
                 |
                 +-- native Rust (rlib)
                 +-- WebAssembly (cdylib, C ABI, no wasm-bindgen)
```

**No timetable or network data is included.** Examples and tests use small made-up data.

**Results are model output, not the real headway, capacity or expected delay of any line.** Assumptions and limits are in each crate's `MODEL.md` (written in Chinese, as are the source comments).

## Quick start

```sh
cargo test --workspace --all-features
cargo run -p rail-lab --example rail_lab_quickstart
cargo run -p rail-resilience --example rail_resilience_quickstart
cargo run -p transit-raptor --example transit_raptor_quickstart

rustup target add wasm32-unknown-unknown
cargo build --workspace --lib --release --target wasm32-unknown-unknown
```

```js
const { instance } = await WebAssembly.instantiateStreaming(fetch("rail_lab.wasm"));
const x = instance.exports;
x.preset(1); // EMU900-like reference train
const length = x.run();
const output = new Float32Array(x.memory.buffer, x.output(), length); // layout: src/lib.rs
```

## Measurements

Size of the release build above, rustc 1.100.1, 2026-12-28 (other versions differ slightly):

| File | bytes | gzip -9 |
|---|---:|---:|
| `rail_lab.wasm` | 165,128 | 55,558 |
| `rail_resilience.wasm` | 86,526 | 33,106 |
| `transit_raptor.wasm` | 86,168 | 33,695 |

`rail-lab` on an i7-12700, same wasm in Node 26, median: one eco-driving solve about 5 to 10 ms; the full overtaking comparison for 6 trains and 6 stations about 0.18 s. Not measured on phones.

## License, citation, contributing

Dual licensed under `MIT OR Apache-2.0` ([LICENSE-MIT](LICENSE-MIT), [LICENSE-APACHE](LICENSE-APACHE)). To cite, use [CITATION.cff](CITATION.cff). See [CONTRIBUTING.md](CONTRIBUTING.md).

If you connect real data, follow its licence. For example the Taiwan [TDX data licence](https://tdx.transportdata.tw/term) requires attribution, and some datasets need approval or a fee.

Author: PINGWEI LI
