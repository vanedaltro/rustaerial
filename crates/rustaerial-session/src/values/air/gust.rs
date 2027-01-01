use rustaerial::Model;
use rustaerial::model::Quantity;
use rustaerial::model::air::{GustMemory as Memory, GustSpec};

use crate::values::fields::Field;
use crate::values::states::Check;
use crate::values::{List, ONE, Shape, THREE, ValueKind};

/// Every copy has its own numbers, which start with those of the description.
pub(super) fn fields(gust: &mut GustSpec) -> Vec<Field<'_>> {
    let GustSpec { name: _, velocity: _, axes: _, start: _, rise: _, hold: _, fall: _ } = gust;
    Vec::new()
}

/// What each copy can change of the gust with this number.
pub(super) fn list(list: &mut List<'_>, model: &Model<f64>, number: usize, path: &str) {
    let Some(gust) = model.air().gusts.get(number) else { return };
    let time = || Shape(&[], Check::NotNegative, 1);
    for (name, unit, place, shape, description) in [
        (
            "start",
            "s",
            Memory::START,
            ONE,
            "When the gust starts, or below 0 if nothing does. It is -1 after the start",
        ),
        (
            "running",
            "",
            Memory::RUNS,
            Shape(&[], Check::Flag, 1),
            "Whether the gust blows. Setting it starts the gust with the next step",
        ),
        ("rise", "s", Memory::RISE, time(), "How long the gust rises"),
        ("hold", "s", Memory::HOLD, time(), "How long the gust stays at its strongest"),
        ("fall", "s", Memory::FALL, time(), "How long the gust falls"),
        ("speed", "m/s", Memory::SPEED, ONE, "Speed of the gust where it is strongest"),
        (
            "direction",
            "1",
            Memory::DIRECTION,
            THREE,
            "Direction of the gust in its axes; its length does not count",
        ),
        (
            "axes",
            "1",
            Memory::AXES,
            ONE,
            "Axes of the direction: 1 body, 2 flow, both at the start, 3 north, west and up, 4 \
             world. No other number has a gust",
        ),
        (
            "constant",
            "m/s",
            Memory::CONSTANT,
            THREE,
            "Another velocity to the north, west and upward, which is always there",
        ),
        ("time", "s", Memory::TIME, ONE, "How long the gust blows already, or -1"),
    ] {
        let place = (Quantity::Air, gust.place() + place);
        list.state(format!("{path}{name}"), ValueKind::Input, unit, place, shape, description);
    }
}
