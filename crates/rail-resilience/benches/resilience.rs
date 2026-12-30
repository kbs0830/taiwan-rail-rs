//! 基準：`cargo bench -p rail-resilience --bench resilience`。合成路網：一條 276 邊的幹線，每三段有一段單線。

use criterion::{Criterion, criterion_group, criterion_main};
use rail_resilience::net::{Edge, Network, Stop, Train};
use rail_resilience::sim::{Effect, Incident, Model, Params, Strategy};
use rail_resilience::wire;
use std::hint::black_box;

const EDGES: u32 = 276;

fn network() -> Network {
    let edges = (0..EDGES)
        .map(|i| Edge {
            a: i,
            b: i + 1,
            metres: 2000,
            kind: 0,
            single: i % 3 == 0,
        })
        .collect();
    Network {
        nodes: EDGES as usize + 1,
        edges,
    }
}

/// 兩個方向各 150 班，每 6 分一班，每 12 個節點停一次
fn trains() -> Vec<Train> {
    (0..300)
        .map(|n: i32| {
            let (up, start) = (n % 2 == 1, 18_000 + n / 2 * 360);
            let stops = (0..=EDGES / 12)
                .map(|k| {
                    let at = start + k as i32 * 1200;
                    Stop {
                        node: if up { EDGES - k * 12 } else { k * 12 },
                        arr: at,
                        dep: at + 60,
                    }
                })
                .collect();
            Train {
                class: (n % 4) as u32,
                express: n % 5 == 0,
                line: 0,
                stops,
            }
        })
        .collect()
}

fn benches(c: &mut Criterion) {
    let (net, trains, params) = (network(), trains(), Params::default());
    let data = wire::encode(&net, &trains);
    let model = Model::new(&net, &trains, params);
    let closure = Some(Incident {
        edge: EDGES / 2,
        effect: Effect::Closure,
        start: 36_000,
        duration: 3600,
    });
    c.bench_function("resilience/wire_decode", |b| b.iter(|| wire::decode(black_box(&data))));
    c.bench_function("resilience/model_new", |b| b.iter(|| Model::new(black_box(&net), &trains, params)));
    for (name, strategy) in [
        ("overtake", Strategy::Overtake),
        ("strict", Strategy::StrictOrder),
        ("express_first", Strategy::ExpressFirst),
    ] {
        c.bench_function(&format!("resilience/closure_{name}"), |b| b.iter(|| model.run(black_box(closure), strategy)));
    }
}

criterion_group! {
    name = group;
    config = Criterion::default().sample_size(20);
    targets = benches
}
criterion_main!(group);
