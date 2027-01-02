//! What differs between episodes.
//!
//! Everything stays possible: masses are scaled together with their inertia, inertia itself by
//! how the mass is spread along each axis, and all else by factors above zero.

pub(crate) mod air;
mod body;
mod power;
mod start;
pub(crate) mod trim;
mod world;

use rustaerial_math::{Real, Vec3};

use crate::registry::{Entry, Randomise};
use crate::{Distribution, Draw};

pub(crate) fn list<T: Real>() -> Vec<Entry<T, dyn Randomise<T>>> {
    let mut list = start::list();
    list.extend(trim::list());
    list.extend(body::list());
    list.extend(power::list());
    list.extend(world::list());
    list.extend(air::list());
    list
}

/// Factors for what cannot be zero. Beyond the upper one is a typing mistake.
const FACTOR: [f64; 2] = [1e-3, 1e3];

fn draw_vector<T: Real>(distribution: &Distribution, draw: &mut Draw) -> Vec3<T> {
    let mut next = || distribution.draw(draw);
    Vec3::new(next(), next(), next())
}
