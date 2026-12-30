//! 基準：`cargo bench -p rail-lab --bench lab`。情境用內建的參考列車。

use criterion::{Criterion, criterion_group, criterion_main};
use rail_lab::headway::free_run;
use rail_lab::motion::Braking;
use rail_lab::params::{PRESETS, Params};
use rail_lab::signal::Mode;
use rail_lab::{eco, eco_scenario, scenario, sim};
use std::hint::black_box;

fn benches(c: &mut Criterion) {
    let p = Params::from_input(&PRESETS[1]);
    let brk = Braking::new(&p);
    let plan = free_run(&p, &brk);
    let mut steps = 0;
    sim::simulate(&p, &brk, &plan, Mode::Moving, |_, _| steps += 1);
    println!("lab/simulate_moving: {} trains, {steps} steps", p.trains);
    c.bench_function("lab/simulate_moving", |b| b.iter(|| sim::simulate(black_box(&p), &brk, &plan, Mode::Moving, |_, _| {}).len()));
    c.bench_function("lab/scenario", |b| b.iter(|| scenario(black_box(&PRESETS[1]))));
    c.bench_function("lab/eco_scenario", |b| b.iter(|| eco_scenario(black_box(&eco::DEMO))));
}

criterion_group! {
    name = group;
    config = Criterion::default().sample_size(20);
    targets = benches
}
criterion_main!(group);
