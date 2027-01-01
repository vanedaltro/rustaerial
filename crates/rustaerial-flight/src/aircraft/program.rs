//! Runs the functions of aircraft.

use rustaerial_math::Real;
use rustaerial_model::aircraft::{Program, Tables};

/// Runs all operations. The model made sure that every register exists.
pub(super) fn run<T: Real>(program: &Program, tables: &Tables<T>, registers: &mut [T]) {
    program.run(tables, registers);
}
