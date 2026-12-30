# Taiwan Rail Engineering Toolkit（Rust + WebAssembly）

[English](README.en.md)

三個彼此獨立的鐵道計算引擎，純 Rust（edition 2024）、函式庫本身沒有任何第三方相依（基準測試用的 Criterion 只在開發時下載），可以原生執行，也可以編成 WebAssembly 在瀏覽器裡跑。

| crate | 做什麼 | 線上互動展示 |
|---|---|---|
| [`rail-lab`](crates/rail-lab/MODEL.md) | 列車運動、固定／準移動／移動閉塞的最小班距、快慢車待避、節能駕駛、綠波 | <https://kbs0830.com/land/rail-lab> |
| [`rail-resilience`](crates/rail-resilience/MODEL.md) | 鐵路網上的延誤傳播（離散事件模擬）：區間封閉或慢行之後，誤點怎麼擴散 | <https://kbs0830.com/land/rail-resilience> |
| [`transit-raptor`](crates/transit-raptor/MODEL.md) | RAPTOR 時刻表路由：從一站出發，最早幾點到其他每一站、各要搭幾次車 | <https://kbs0830.com/land/rail-reach> |

```
你的資料（路網、時刻表、參數）
        │
        ├── rail-lab        Params ─▶ 模擬 ─▶ 班距、軌跡、能量
        ├── rail-resilience Network + Train ─▶ Model::run(事故, 調度策略) ─▶ 每班車晚幾秒
        └── transit-raptor  Graph ─▶ Timetable ─▶ Search::run ─▶ Pareto 走法
                 │
                 ├── 原生 Rust（rlib）
                 └── WebAssembly（cdylib，C ABI，不需要 wasm-bindgen）
```

**不含任何時刻表或路網資料。** 線上展示用的是作者另外整理的公開資料；這裡的範例與測試全部是自己編的小型假資料。

**模型的結果不是任何一條路線的實際班距、容量或預測誤點。** 假設與限制寫在各 crate 的 `MODEL.md`。

## 快速上手

原生（需要 Rust stable）：

```sh
cargo test --workspace --all-features
cargo run -p rail-lab --example rail_lab_quickstart
cargo run -p rail-resilience --example rail_resilience_quickstart
cargo run -p transit-raptor --example transit_raptor_quickstart
cargo run -p transit-raptor --example mcraptor_pareto        # 時間 × 成本 × 轉乘，含中斷繞道
```

瀏覽器（WebAssembly；不需要任何相依）。想用 `wasm-bindgen` 打包的話，三個 crate 各有預設關閉的 `wasm` feature，提供一層薄封裝。原本的 C ABI：

```sh
rustup target add wasm32-unknown-unknown
cargo build --workspace --lib --release --target wasm32-unknown-unknown
```

```js
// rail-lab：載入 EMU900 參考參數，算一個情境
const { instance } = await WebAssembly.instantiateStreaming(fetch("rail_lab.wasm"));
const x = instance.exports;
x.preset(1);
const length = x.run();
const output = new Float32Array(x.memory.buffer, x.output(), length); // 排列見 src/lib.rs
```

## 量測

2026-12-28，rustc 1.100.1，上面那行 release 指令編出來的大小（不同版本會略有差異）：

| 檔案 | 位元組 | gzip -9 |
|---|---:|---:|
| `rail_lab.wasm` | 165,128 | 55,558 |
| `rail_resilience.wasm` | 86,526 | 33,106 |
| `transit_raptor.wasm` | 86,168 | 33,695 |

`rail-lab` 的計算時間（i7-12700，Node 26 跑同一份 wasm，中位數）：節能駕駛一次求解約 5～10 毫秒；快慢車待避 6 班、6 站的完整比較約 0.18 秒。手機沒有量。

### 原生微基準

```sh
cargo bench --workspace
```

2026-12-31，i7-12700、Windows 11、rustc 1.100.1、Criterion 0.8 的中位估計。全部是合成資料；量的時候機器上還有別的工作，同一個項目兩次之間差過 20%，只能看量級。`rail-lab` 用的是跟 WASM 一樣的 `opt-level = "s"`。

| 項目 | 內容 | 時間 |
|---|---|---:|
| `lab/simulate_moving` | 移動閉塞，7 班車、11,887 步 | 5.2 ms |
| `lab/scenario` | 三種閉塞的完整情境 | 19 ms |
| `lab/eco_scenario` | 節能駕駛的完整比較 | 65 ms |
| `resilience/wire_decode` | 276 邊、300 班的班表檔 | 61 µs |
| `resilience/model_new` | 展開上面那份班表 | 5.2 ms |
| `resilience/closure_overtake` | 封閉 1 小時，「可超過」 | 50 ms |
| `resilience/closure_strict` | 同上，「完全不調度」 | 8.1 ms |
| `resilience/closure_express_first` | 同上，「快車優先」 | 9.0 ms |
| `raptor/wire_decode` | 240 站、960 班的班表檔 | 277 µs |
| `raptor/timetable_new` | 同一份班表建索引 | 298 µs |
| `raptor/query` | 單一起點查到全部 240 站 | 6.2 µs |

二進位解碼器另有固定種子的畸形輸入測試（`cargo test` 就會跑）與 `fuzz/` 的 cargo-fuzz 目標（CI 跑，需要 nightly）。

檢查方式（含隨機合成網路對照另一套獨立演算法）寫在各 `MODEL.md` 與 `tests/`。

## 授權、引用、貢獻

`MIT OR Apache-2.0` 雙授權，任選其一（[LICENSE-MIT](LICENSE-MIT)、[LICENSE-APACHE](LICENSE-APACHE)）。引用請用 [CITATION.cff](CITATION.cff)。參與方式見 [CONTRIBUTING.md](CONTRIBUTING.md)。

自己接真實資料時，請遵守資料來源的授權。例如臺灣 [TDX 資料授權利用條款](https://tdx.transportdata.tw/term) 要求清楚標示來源，部分資料需審核或收費。

作者：PINGWEI LI
