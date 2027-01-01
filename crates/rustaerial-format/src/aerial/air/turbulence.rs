use rustaerial_model::air::{TurbulenceKind, TurbulenceSpec};

use crate::aerial::read::{Item, Reader};
use crate::aerial::table::{Entry, Field, Sign, Value};
use crate::aerial::units::Quantity;
use crate::document::Element;

const CULP: &str = "culp";

pub(super) static TURBULENCE: Entry = Entry {
    name: "turbulence",
    about: "Random wind, which each vehicle has for itself. It is added to the other wind",
    is_single: true,
    fields: &[
        Field::new(
            "model",
            Value::Word(&["dryden", "von_karman", CULP]),
            "Its model: 'dryden' of MIL-F-8785C, which is the default, 'von_karman' of the same \
             specification, or 'culp', which JSBSim has too",
        )
        .own(),
        Field::number(
            "wind_speed",
            Quantity::Velocity,
            Sign::NotNegative,
            "The speed of the wind 6 m above the ground, which gives the strength below 600 m: 8 \
             m/s is light, 15 m/s moderate and 23 m/s severe turbulence. Needed, except for 'culp'",
        )
        .own(),
        Field::number(
            "severity",
            Quantity::Ratio,
            Sign::NotNegative,
            "The strength above 300 m, from 0 to 7: 3 is light, which is the default, 4 moderate \
             and 6 severe. 0 turns the turbulence off at every height",
        )
        .own(),
        Field::number(
            "span",
            Quantity::Length,
            Sign::NotNegative,
            "The wing span, which says how turbulence turns the air around a vehicle; 0 for \
             turbulence that does not turn. If left out, that of the aircraft, or from tip to tip \
             of the rotors",
        )
        .own(),
        Field::number(
            "gain",
            Quantity::Ratio,
            Sign::NotNegative,
            "Only for 'culp': its strength, from 0 to 1; 1 if left out, which is up to 12 m/s",
        )
        .own(),
        Field::number(
            "rate",
            Quantity::Frequency,
            Sign::NotNegative,
            "Only for 'culp': how often it goes up and down, to 30 Hz; 10 Hz if left out",
        )
        .own(),
        Field::number(
            "rhythm",
            Quantity::Ratio,
            Sign::NotNegative,
            "Only for 'culp': the share of the rhythm, from 0 to 1; 0.1 if left out. The rest is \
             random spikes",
        )
        .own(),
    ],
    children: &[],
};

pub(super) fn read<'a>(
    reader: &mut Reader<'_, 'a, '_>,
    element: Element<'a>,
    item: &Item<'a>,
) -> TurbulenceSpec {
    let kind = match item.word("model") {
        Some("von_karman") => TurbulenceKind::VonKarman,
        Some(CULP) => TurbulenceKind::Culp,
        _ => TurbulenceKind::Dryden,
    };
    let report = &mut *reader.context.report;
    let is_culp = kind == TurbulenceKind::Culp;
    if !is_culp && element.attribute("wind_speed").is_none() {
        report.error(element, "attribute 'wind_speed' is missing");
    }
    let unused: &[_] =
        if is_culp { &["wind_speed", "severity"] } else { &["gain", "rate", "rhythm"] };
    for name in unused.iter().filter(|name| element.attribute(name).is_some()) {
        let who = if is_culp { "'dryden' or 'von_karman'" } else { "'culp'" };
        report.warn_at(element, name, format!("this has no effect: only {who} uses it"));
    }
    let usual = TurbulenceSpec::default();
    TurbulenceSpec {
        kind,
        wind_speed: item.number("wind_speed").unwrap_or(usual.wind_speed),
        severity: item.number("severity").unwrap_or(usual.severity),
        span: item.number("span"),
        gain: item.number("gain").unwrap_or(usual.gain),
        rate: item.number("rate").unwrap_or(usual.rate),
        rhythm: item.number("rhythm").unwrap_or(usual.rhythm),
    }
}
