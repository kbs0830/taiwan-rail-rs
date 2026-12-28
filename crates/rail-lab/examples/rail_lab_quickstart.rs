//! Minimum headway of the three kinds of block signalling. `cargo run -p rail-lab --example rail_lab_quickstart`

use rail_lab::headway::{free_run, with_stops};
use rail_lab::motion::Braking;
use rail_lab::params::{PRESETS, Params};
use rail_lab::signal::MODES;

fn main() {
    // PRESETS[1] is an EMU900-like train; sources and assumptions are in MODEL.md.
    let params = Params::from_input(&PRESETS[1]);
    let braking = Braking::new(&params);
    let run = free_run(&params, &braking);
    for mode in MODES {
        let headway = with_stops(&params, &braking, &run, mode);
        println!("{mode:?}: minimum headway {:.1} s", headway.seconds);
    }
}
