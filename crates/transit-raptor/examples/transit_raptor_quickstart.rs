//! A made-up three-station network: one transfer at B. `cargo run -p transit-raptor --example transit_raptor_quickstart`

use transit_raptor::DAYS;
use transit_raptor::net::{Graph, Place, Station, Stop, Trip};
use transit_raptor::raptor::{Search, Timetable};

fn main() {
    let station = |code: &str| Station { system: 0, code: code.to_owned(), zh: code.to_owned(), lon: 121.0, lat: 24.0, place: Place::Exact, change: 180 };
    let stop = |station, arr, dep| Stop { station, arr, dep };
    let trip = |no: &str, stops| Trip { system: 0, no: no.to_owned(), stops };
    let graph = Graph {
        stations: vec![station("A"), station("B"), station("C")],
        trips: vec![
            trip("1", vec![stop(0, 8 * 3600, 8 * 3600), stop(1, 8 * 3600 + 600, 8 * 3600 + 600)]),
            trip("2", vec![stop(1, 8 * 3600 + 900, 8 * 3600 + 900), stop(2, 8 * 3600 + 1800, 8 * 3600 + 1800)]),
        ],
        walks: vec![],
    };
    let table = Timetable::new(&graph, &DAYS);
    let mut search = Search::default();
    search.run(&table, 0, 8 * 3600, u32::MAX);
    for (rides, arrival) in search.pareto(2) {
        println!("A -> C: {rides} rides, arrive {:02}:{:02}", arrival / 3600, arrival % 3600 / 60);
    }
}
