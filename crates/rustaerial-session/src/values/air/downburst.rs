use rustaerial::model::air::DownburstSpec;

use crate::values::When::Always;
use crate::values::fields::{Field, Place, field};

pub(super) fn fields(downburst: &mut DownburstSpec) -> Vec<Field<'_>> {
    let DownburstSpec { name: _, position, radius, speed, height } = downburst;
    vec![
        field(
            "position",
            "m",
            Always,
            Place::Vector(position),
            "Where its middle meets the ground, in the world",
        ),
        field("radius", "m", Always, Place::Number(radius), "Radius of the falling column"),
        field("speed", "m/s", Always, Place::Number(speed), "Largest horizontal speed of its air"),
        field(
            "height",
            "m",
            Always,
            Place::Number(height),
            "Height above its position at which the wind outward is strongest",
        ),
    ]
}
