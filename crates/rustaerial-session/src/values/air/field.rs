use rustaerial::model::air::{FieldSpec, Grid};

use crate::values::When::{Always, Never};
use crate::values::fields::{Field, Place, field};

pub(super) fn fields(wind: &mut FieldSpec) -> Vec<Field<'_>> {
    let FieldSpec { name: _, position, factor, is_extended, grid } = wind;
    let Grid { axes: [x, y, z], times, velocities: _ } = grid;
    // Its numbers are in a file, and there can be millions.
    let size = format!("{} x {} x {} places, {} moments", x.count, y.count, z.count, times.count);
    vec![
        field("grid", "", Never, Place::Fixed(size), "How many places along x, y and z it has"),
        field(
            "position",
            "m",
            Always,
            Place::Vector(position),
            "Where the origin of its own places is in the world",
        ),
        field("factor", "1", Always, Place::Number(factor), "Its velocities are multiplied by it"),
        field(
            "is_extended",
            "",
            Always,
            Place::Flag(is_extended),
            "Whether it goes on outside of its grid with the wind at the nearest edge",
        ),
    ]
}
