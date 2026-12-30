#![no_main]

use libfuzzer_sys::fuzz_target;
use transit_raptor::DAYS;
use transit_raptor::raptor::{Search, Timetable};
use transit_raptor::wire;

fuzz_target!(|data: &[u8]| {
    let Some(graph) = wire::decode(data) else { return };
    let table = Timetable::new(&graph, &DAYS);
    if table.stations() > 0 {
        Search::default().run(&table, 0, 28_800, u32::MAX);
    }
});
