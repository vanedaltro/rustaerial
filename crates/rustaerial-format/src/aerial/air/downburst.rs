use rustaerial_math::Vec3;
use rustaerial_model::air::DownburstSpec;

use crate::aerial::read::{Item, Reader};
use crate::aerial::table::{Entry, Field, NAME, Need, Sign, Value};
use crate::aerial::units::Quantity;
use crate::document::Element;
use crate::names::Affixes;

pub(super) static DOWNBURST: Entry = Entry {
    name: "downburst",
    about: "A round column of air that falls from a cloud and spreads over the ground to all sides, \
            by the model of Oseguera and Bowles. Its wind is added to the others",
    is_single: false,
    fields: &[
        NAME,
        Field::new(
            "position",
            Value::Numbers(Quantity::Length, 3, Sign::Any),
            "Where its middle meets the ground, in the world",
        )
        .own()
        .needed(Need::Here),
        Field::number(
            "radius",
            Quantity::Length,
            Sign::Positive,
            "The radius of the falling column. The wind outward is strongest at 1.12 times this",
        )
        .own()
        .needed(Need::Here),
        Field::number(
            "speed",
            Quantity::Velocity,
            Sign::Any,
            "The largest horizontal speed of its air. Below zero, the air streams in and rises",
        )
        .own()
        .needed(Need::Here),
        Field::number(
            "height",
            Quantity::Length,
            Sign::Positive,
            "How high above 'position' the wind outward is strongest; 1/20 of the radius if left \
             out. The air in the middle falls with up to 17.8 speed * height / radius",
        )
        .own(),
    ],
    children: &[],
};

pub(super) fn read<'a>(
    reader: &mut Reader<'_, 'a, '_>,
    element: Element<'a>,
    item: &Item<'a>,
) -> DownburstSpec {
    let numbers = item.numbers("position").and_then(|numbers| numbers.try_into().ok());
    let usual = DownburstSpec::default();
    let radius = item.number("radius").unwrap_or(usual.radius);
    DownburstSpec {
        name: reader.name("downburst", element, &Affixes::default()),
        position: numbers.map_or(Vec3::ZERO, Vec3::from_array),
        radius,
        speed: item.number("speed").unwrap_or(usual.speed),
        height: item.number("height").unwrap_or(radius * DownburstSpec::USUAL_HEIGHT),
    }
}
