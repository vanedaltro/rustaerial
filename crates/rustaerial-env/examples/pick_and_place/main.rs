//! Two drones, one with an arm and a gripper and one with a suction cup, each take a box of
//! 0.2 kg from the ground and put it down a metre away.
//!
//! ```text
//! cargo run --release -p rustaerial-env --example pick_and_place
//! ```

mod carrier;

use std::path::Path;

use carrier::{ARM, SUCTION, pick_and_place};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let examples = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples"));
    for carrier in [ARM, SUCTION] {
        let report = pick_and_place(examples, &carrier, [1.0, 0.5])?;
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
    Ok(())
}
