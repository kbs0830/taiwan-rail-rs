#![no_main]

use libfuzzer_sys::fuzz_target;
use rail_resilience::sim::{Effect, Incident, Model, Params, Strategy};
use rail_resilience::wire;

fuzz_target!(|bytes: &[u8]| {
    let data: Vec<i32> = bytes.as_chunks::<4>().0.iter().map(|b| i32::from_le_bytes(*b)).collect();
    let Some((net, trains)) = wire::decode(&data) else { return };
    let model = Model::new(&net, &trains, Params::default());
    if !net.edges.is_empty() {
        model.run(Some(Incident { edge: 0, effect: Effect::Closure, start: 0, duration: 600 }), Strategy::Overtake);
    }
});
