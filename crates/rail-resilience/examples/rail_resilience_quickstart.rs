//! A made-up three-station single line with one closure. `cargo run -p rail-resilience --example rail_resilience_quickstart`

use rail_resilience::net::{Edge, Network, Stop, Train};
use rail_resilience::sim::{Effect, Incident, Model, Params, Strategy};

fn main() {
    let edge = |a, b| Edge {
        a,
        b,
        metres: 5000,
        kind: 0,
        single: true,
    };
    let net = Network {
        nodes: 3,
        edges: vec![edge(0, 1), edge(1, 2)],
    };
    let train = |stops: &[(u32, i32)]| Train {
        class: 1,
        express: false,
        line: 0,
        stops: stops.iter().map(|&(node, t)| Stop { node, arr: t, dep: t }).collect(),
    };
    let trains = [train(&[(0, 0), (1, 600), (2, 1200)]), train(&[(2, 1800), (1, 2400), (0, 3000)])];
    let closure = Incident {
        edge: 0,
        effect: Effect::Closure,
        start: 0,
        duration: 900,
    };
    let result = Model::new(&net, &trains, Params::default()).run(Some(closure), Strategy::Overtake);
    println!("delay at the terminus, seconds per train: {:?}", result.terminal);
}
