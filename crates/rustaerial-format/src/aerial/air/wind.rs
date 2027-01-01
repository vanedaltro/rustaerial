//! The steady wind and its profile.

use std::f64::consts::TAU;

use rustaerial_math::Vec3;
use rustaerial_model::air::ProfileSpec;

use super::{downburst, field, gust, turbulence};
use crate::aerial::read::{Item, Reader};
use crate::aerial::table::{Entry, Field, Need, Sign, Value};
use crate::aerial::units::Quantity;
use crate::document::Element;

/// The height at which weather services measure the wind, in m.
const HEIGHT: f64 = 10.0;
/// The usual exponent over open land.
const EXPONENT: f64 = 1.0 / 7.0;

static LAYER: Entry = Entry {
    name: "layer",
    about: "A height in the table of a wind with the profile 'table'. Between two heights the wind \
            changes in a straight line, and it stays the same below the first and above the last",
    is_single: false,
    fields: &[
        Field::number(
            "height",
            Quantity::Length,
            Sign::Any,
            "The height above the ground, more than that of the layer before",
        )
        .own()
        .needed(Need::Here),
        Field::number(
            "factor",
            Quantity::Ratio,
            Sign::Any,
            "The wind there as a share of the velocity of <wind>",
        )
        .own()
        .needed(Need::Here),
    ],
    children: &[],
};

pub(in crate::aerial) static WIND: Entry = Entry {
    name: "wind",
    about: "The steady wind, and how it changes with the height, with the place and with time. \
            The ground is at z = 0. Its velocity is 'velocity', or 'speed' and 'from', or else \
            'wind' of the MuJoCo option",
    is_single: true,
    fields: &[
        Field::new(
            "velocity",
            Value::Numbers(Quantity::Velocity, 3, Sign::Any),
            "The velocity of the air in world axes",
        )
        .own(),
        Field::number("speed", Quantity::Velocity, Sign::NotNegative, "Its speed; needs 'from'")
            .own(),
        Field::number(
            "from",
            Quantity::Angle,
            Sign::Any,
            "Where it comes from on a compass that knows true north, as in a weather report: \
             270 deg is a west wind. 'heading' of <place> says where north is",
        )
        .own(),
        Field::new(
            "profile",
            Value::Word(&["uniform", "logarithmic", "power", "table"]),
            "How it changes with the height z: not at all, which is the default; with \
             ln(z / roughness) / ln(height / roughness); with (z / height) ^ exponent; or by the \
             elements <layer>",
        )
        .own(),
        Field::number(
            "height",
            Quantity::Length,
            Sign::Positive,
            "The height at which a wind with a profile has the given velocity; 10 m if left out",
        )
        .own(),
        Field::number(
            "roughness",
            Quantity::Length,
            Sign::Positive,
            "The roughness length of the ground, which a logarithmic profile needs: about 0.0002 m \
             for water, 0.03 m for grass, 0.5 m for a suburb. There is no wind below this height",
        )
        .own(),
        Field::number(
            "exponent",
            Quantity::Ratio,
            Sign::NotNegative,
            "The exponent of a power profile, from 0 to 1; 1/7 if left out",
        )
        .own(),
    ],
    children: &[&LAYER, &turbulence::TURBULENCE, &gust::GUST, &downburst::DOWNBURST, &field::FIELD],
};

pub(super) fn read<'a>(reader: &mut Reader<'_, 'a, '_>, element: Element<'a>, item: &Item<'a>) {
    if let Some(velocity) = velocity(reader, element, item) {
        let options = &mut reader.context.builder.options;
        if options.wind == Vec3::ZERO {
            options.wind = velocity;
        } else {
            let text = "'wind' of the MuJoCo option is not zero either; give the wind only once";
            reader.context.report.error(element, text);
        }
    }
    reader.context.builder.air.profile = profile(reader, element, item);
}

/// `None` if it has none or a wrong one.
fn velocity<'a>(
    reader: &mut Reader<'_, 'a, '_>,
    element: Element<'a>,
    item: &Item<'a>,
) -> Option<Vec3<f64>> {
    let has = |name| element.attribute(name).is_some();
    let report = &mut *reader.context.report;
    if has("velocity") && (has("speed") || has("from")) {
        report.error(element, "a wind has either a 'velocity' or 'speed' and 'from', not both");
        return None;
    }
    if has("speed") != has("from") {
        let missing = if has("speed") { "from" } else { "speed" };
        report.error(element, format!("attribute '{missing}' is missing"));
        return None;
    }
    if has("velocity") {
        let numbers = item.numbers("velocity")?;
        return Some(Vec3::from_array(numbers.try_into().ok()?));
    }
    let (speed, from) = (item.number("speed")?, item.number("from")?);
    if !(-TAU..=TAU).contains(&from) {
        report.error_at(element, "from", "'from' must be from -360 to 360 deg");
        return None;
    }
    let (sin, cos) = from.sin_cos();
    let place = reader.context.builder.options.place.unwrap_or_default();
    // It blows to the other side. The axes are north, east and down.
    Some(place.to_world(Vec3::new(-cos, -sin, 0.0) * speed))
}

fn profile<'a>(
    reader: &mut Reader<'_, 'a, '_>,
    element: Element<'a>,
    item: &Item<'a>,
) -> ProfileSpec {
    let kind = match item.word("profile") {
        Some(kind @ ("uniform" | "logarithmic" | "power" | "table")) => kind,
        // It has an error already, and nobody knows what it would use.
        Some(_) => return ProfileSpec::Uniform,
        None => "uniform",
    };
    let report = &mut *reader.context.report;
    for (name, needs) in
        [("height", "logarithmic or power"), ("roughness", "logarithmic"), ("exponent", "power")]
    {
        if element.attribute(name).is_some() && !needs.contains(kind) {
            let text = format!("this has no effect: only a profile that is {needs} uses it");
            report.warn_at(element, name, text);
        }
    }
    let layers = || element.children_named(LAYER.name);
    if kind != "table"
        && let Some(layer) = layers().next()
    {
        report.warn(layer, "this has no effect: only a profile that is a table uses it");
    }
    let height = item.number("height").unwrap_or(HEIGHT);
    match kind {
        "table" => {
            // The check of the block has found everything that is missing or wrong in them.
            let layers: Vec<_> = layers().map(|layer| Item::new(&LAYER, vec![layer])).collect();
            let all = |name| layers.iter().filter_map(|layer| layer.number(name)).collect();
            let (heights, shares): (Vec<_>, Vec<_>) = (all("height"), all("factor"));
            if layers.is_empty() {
                report.error(element, "a profile that is a table needs at least one <layer>");
                return ProfileSpec::Uniform;
            }
            // Otherwise one of them has an error already.
            if [heights.len(), shares.len()] != [layers.len(); 2] {
                return ProfileSpec::Uniform;
            }
            ProfileSpec::Table { heights, shares }
        }
        "logarithmic" => {
            if element.attribute("roughness").is_none() {
                let text = "attribute 'roughness' is missing: a logarithmic profile needs it";
                report.error(element, text);
            }
            let roughness = item.number("roughness").unwrap_or(height / 2.0);
            ProfileSpec::Logarithmic { height, roughness }
        }
        "power" => {
            ProfileSpec::Power { height, exponent: item.number("exponent").unwrap_or(EXPONENT) }
        }
        _ => ProfileSpec::Uniform,
    }
}
