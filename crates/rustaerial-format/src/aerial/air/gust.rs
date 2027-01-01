use rustaerial_math::Vec3;
use rustaerial_model::air::{GustAxes, GustSpec};

use crate::aerial::read::{Item, Reader};
use crate::aerial::table::{Entry, Field, NAME, Need, Sign, Value};
use crate::aerial::units::Quantity;
use crate::document::Element;
use crate::names::Affixes;

/// For [`GustSpec::start`].
const LATER: &str = "waits";

pub(super) static GUST: Entry = Entry {
    name: "gust",
    about: "Wind that rises as half a cosine, stays and falls in the same way. It is the same \
            everywhere, and it is added to the other wind",
    is_single: false,
    fields: &[
        NAME,
        Field::new(
            "velocity",
            Value::Numbers(Quantity::Velocity, 3, Sign::Any),
            "The velocity of its air where it is strongest",
        )
        .own()
        .needed(Need::Here),
        Field::new(
            "axes",
            Value::Word(&["world", "compass", "body", "flow"]),
            "The axes of the velocity: those of the world, which is the default; north, west and \
             up; or those of each vehicle at the start of the gust. 'body' is forward, left and \
             up, and with 'flow' forward is along the velocity through the air",
        )
        .own(),
        Field::number("start", Quantity::Time, Sign::NotNegative, "When it starts; 0 if left out")
            .own(),
        Field::new(
            "begin",
            Value::Word(&["time", LATER]),
            "What starts it: 'time', which is the default, or nothing if it 'waits' for somebody \
             who sets gust/<name>/running",
        )
        .own(),
        Field::number("rise", Quantity::Time, Sign::NotNegative, "How long it rises")
            .own()
            .needed(Need::Here),
        Field::number(
            "hold",
            Quantity::Time,
            Sign::NotNegative,
            "How long it stays at its strongest; 0 if left out",
        )
        .own(),
        Field::number(
            "fall",
            Quantity::Time,
            Sign::NotNegative,
            "How long it falls; as long as it rises if left out",
        )
        .own(),
    ],
    children: &[],
};

pub(super) fn read<'a>(
    reader: &mut Reader<'_, 'a, '_>,
    element: Element<'a>,
    item: &Item<'a>,
) -> GustSpec {
    let waits = item.word("begin") == Some(LATER);
    if waits && element.attribute("start").is_some() {
        let text = "this has no effect: the gust waits until somebody starts it";
        reader.context.report.warn_at(element, "start", text);
    }
    let numbers = item.numbers("velocity").and_then(|numbers| numbers.try_into().ok());
    let rise = item.number("rise").unwrap_or_default();
    GustSpec {
        name: reader.name("gust", element, &Affixes::default()),
        velocity: numbers.map_or(Vec3::ZERO, Vec3::from_array),
        axes: match item.word("axes") {
            Some("compass") => GustAxes::Compass,
            Some("body") => GustAxes::Body,
            Some("flow") => GustAxes::Flow,
            _ => GustAxes::World,
        },
        start: (!waits).then(|| item.number("start").unwrap_or_default()),
        rise,
        hold: item.number("hold").unwrap_or_default(),
        fall: item.number("fall").unwrap_or(rise),
    }
}
