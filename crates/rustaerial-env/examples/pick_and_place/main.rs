//! Two drones, one with an arm and a gripper and one with a suction cup, each take a box of
//! 0.2 kg from the ground and put it down a metre away.
//!
//! ```text
//! cargo run --release -p rustaerial-env --example pick_and_place
//! ```
//!
//! With `-- arm.csv`, the positions of the drone with the arm go to this file, 25 times per second:
//! the time, and then all positions of the state in the order of the model.

mod carrier;

use std::path::Path;

use carrier::{ARM, SUCTION, pick_and_place};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let examples = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples"));
    let file = std::env::args_os().nth(1);
    let mut rows = String::new();
    for carrier in [ARM, SUCTION] {
        let is_recorded = file.is_some() && carrier.file == ARM.file;
        let mut next = 0.0;
        let report = pick_and_place(examples, &carrier, [1.0, 0.5], |time, state| {
            if is_recorded && time > next - 1e-9 {
                next += 0.04;
                let numbers = std::iter::once(&time).chain(&state.positions);
                let row: Vec<_> = numbers.map(|number| format!("{number:.5}")).collect();
                rows += &(row.join(",") + "\n");
            }
        })?;
        println!(
            "{}: lifted the box to {:.2} m, and put it down {:.1} mm from its place after {:.1} s. \
             It moves at {:.3} m/s.",
            carrier.file,
            report.highest,
            1000.0 * report.miss,
            report.seconds,
            report.speed
        );
    }
    if let Some(file) = file {
        std::fs::write(file, rows)?;
    }
    Ok(())
}
