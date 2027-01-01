//! Numbers with units.
//!
//! Each quantity has a short list of units. Expressions such as `kg*m^2/s` are
//! not needed: what a data sheet gives is in the list.

use std::f64::consts::PI;

/// What a number measures.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Quantity {
    /// A number without a unit.
    Ratio,
    Length,
    Area,
    Inertia,
    /// How much faster a motor turns with each volt.
    SpeedConstant,
    Resistance,
    Current,
    Charge,
    Time,
    /// How fast something turns.
    Speed,
    Angle,
    Frequency,
    // What only sensors measure.
    Acceleration,
    Rate,
    AngularAcceleration,
    Velocity,
    MagneticField,
    Pressure,
    Force,
    Torque,
    AngularMomentum,
    Energy,
    Voltage,
    // What only the air has.
    /// A difference between two temperatures.
    Temperature,
    PressureGradient,
}

/// The number of a sensor can have the unit of its readings, or one that follows from it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Per {
    /// The unit itself.
    One,
    /// Of a noise density.
    RootHertz,
    /// Of a random walk.
    RootSecond,
}

impl Per {
    /// What stands behind the unit.
    pub(super) fn ending(self) -> &'static str {
        match self {
            Self::One => "",
            Self::RootHertz => "/sqrt(Hz)",
            Self::RootSecond => "/sqrt(s)",
        }
    }
}

/// Turns per minute in rad/s.
pub(super) const RPM: f64 = PI / 30.0;
const INCH: f64 = 0.0254;
const FOOT: f64 = 0.3048;
/// The gravity that data sheets of sensors mean: by definition of 1901, in m/s^2.
pub(super) const GRAVITY: f64 = 9.80665;
pub(super) const DEGREE: f64 = PI / 180.0;

impl Quantity {
    /// Its name in messages and, with `_` for spaces, in the schema.
    pub(super) fn name(self) -> &'static str {
        match self {
            Self::Ratio => "number",
            Self::Length => "length",
            Self::Area => "area",
            Self::Inertia => "moment of inertia",
            Self::SpeedConstant => "speed constant",
            Self::Resistance => "resistance",
            Self::Current => "current",
            Self::Charge => "charge",
            Self::Time => "time",
            Self::Speed => "speed",
            Self::Angle => "angle",
            Self::Frequency => "rate",
            Self::Acceleration => "acceleration",
            Self::Rate => "rate of turn",
            Self::AngularAcceleration => "angular acceleration",
            Self::Velocity => "velocity",
            Self::MagneticField => "magnetic field",
            Self::Pressure => "pressure",
            Self::Force => "force",
            Self::Torque => "torque",
            Self::AngularMomentum => "angular momentum",
            Self::Energy => "energy",
            Self::Voltage => "voltage",
            Self::Temperature => "difference of temperatures",
            Self::PressureGradient => "pressure gradient",
        }
    }

    /// Its units and how much of the SI unit each is. The SI unit is the first.
    pub(super) fn units(self) -> &'static [(&'static str, f64)] {
        match self {
            Self::Ratio => &[],
            // An inch and a foot are defined by these numbers.
            Self::Length => &[
                ("m", 1.0),
                ("cm", 1e-2),
                ("mm", 1e-3),
                ("inch", INCH),
                ("in", INCH),
                ("ft", FOOT),
            ],
            Self::Area => &[
                ("m2", 1.0),
                ("cm2", 1e-4),
                ("mm2", 1e-6),
                ("in2", INCH * INCH),
                ("ft2", FOOT * FOOT),
            ],
            Self::Inertia => &[
                ("kg*m2", 1.0),
                ("kg*cm2", 1e-4),
                ("g*m2", 1e-3),
                ("g*cm2", 1e-7),
                ("g*mm2", 1e-9),
            ],
            Self::SpeedConstant => &[("rad/s/V", 1.0), ("rpm/V", RPM)],
            Self::Resistance => &[("Ohm", 1.0), ("mOhm", 1e-3)],
            Self::Current => &[("A", 1.0), ("mA", 1e-3)],
            Self::Charge => &[("C", 1.0), ("Ah", 3600.0), ("mAh", 3.6)],
            Self::Time => &[("s", 1.0), ("ms", 1e-3)],
            Self::Speed => &[("rad/s", 1.0), ("rpm", RPM)],
            Self::Angle => &[("rad", 1.0), ("deg", DEGREE), ("mrad", 1e-3)],
            Self::Frequency => &[("Hz", 1.0), ("kHz", 1e3)],
            Self::Acceleration => {
                &[("m/s2", 1.0), ("g", GRAVITY), ("mg", 1e-3 * GRAVITY), ("ug", 1e-6 * GRAVITY)]
            }
            Self::Rate => &[
                ("rad/s", 1.0),
                ("deg/s", DEGREE),
                ("mdeg/s", 1e-3 * DEGREE),
                ("deg/h", DEGREE / 3600.0),
                ("rpm", RPM),
            ],
            Self::AngularAcceleration => &[("rad/s2", 1.0), ("deg/s2", DEGREE)],
            Self::Velocity => &[("m/s", 1.0), ("cm/s", 1e-2), ("mm/s", 1e-3), ("km/h", 1.0 / 3.6)],
            Self::MagneticField => {
                &[("T", 1.0), ("mT", 1e-3), ("uT", 1e-6), ("nT", 1e-9), ("G", 1e-4), ("mG", 1e-7)]
            }
            Self::Pressure => &[("Pa", 1.0), ("hPa", 1e2), ("kPa", 1e3), ("mbar", 1e2)],
            Self::Force => &[("N", 1.0), ("mN", 1e-3), ("kN", 1e3)],
            Self::Torque => &[("N*m", 1.0), ("mN*m", 1e-3)],
            Self::AngularMomentum => &[("kg*m2/s", 1.0)],
            Self::Energy => &[("J", 1.0)],
            Self::Voltage => &[("V", 1.0), ("mV", 1e-3)],
            Self::Temperature => &[("K", 1.0), ("degC", 1.0), ("degF", 5.0 / 9.0)],
            Self::PressureGradient => &[("Pa/m", 1.0), ("hPa/km", 0.1)],
        }
    }

    /// All that a sensor can measure.
    pub(super) const MEASURED: [Self; 17] = [
        Self::Ratio,
        Self::Acceleration,
        Self::Rate,
        Self::AngularAcceleration,
        Self::Velocity,
        Self::MagneticField,
        Self::Length,
        Self::Angle,
        Self::Pressure,
        Self::Force,
        Self::Torque,
        Self::AngularMomentum,
        Self::Voltage,
        Self::Current,
        Self::Charge,
        Self::Time,
        Self::Energy,
    ];
}

/// What is wrong with a value, to complete the sentence "attribute 'x' ...".
#[derive(Debug, PartialEq)]
pub(super) struct Problem {
    pub text: String,
    /// A word that may be meant to be one of these.
    pub word: Option<(String, Vec<&'static str>)>,
}

impl Problem {
    pub(super) fn new(text: impl Into<String>) -> Self {
        Self { text: text.into(), word: None }
    }
}

/// Numbers with the word behind them, if there is one.
type Written<'v> = (Vec<f64>, Option<&'v str>);

/// Reads numbers with one unit behind them, or without a unit for SI. `counts` says how
/// many there can be, the largest last.
pub(super) fn parse(
    value: &str,
    quantity: Quantity,
    counts: &[usize],
) -> Result<Vec<f64>, Problem> {
    let (numbers, unit) = split(value, counts)?;
    let factor = unit.map_or(Ok(1.0), |unit| factor(unit, quantity, Per::One))?;
    Ok(numbers.into_iter().map(|number| number * factor).collect())
}

/// Reads numbers with a unit of any sensor, without knowing which sensor it is.
pub(super) fn parse_measured(value: &str, per: Per, counts: &[usize]) -> Result<Vec<f64>, Problem> {
    let (numbers, unit) = split(value, counts)?;
    if let Some(unit) = unit
        && !Quantity::MEASURED.iter().any(|quantity| factor(unit, *quantity, per).is_ok())
    {
        let is_unit = |quantity: &Quantity| factor(unit, *quantity, Per::One).is_ok();
        let text = if Quantity::MEASURED.iter().any(is_unit) {
            format!("needs a unit with '{}' at its end, not '{}'", per.ending(), short(unit))
        } else {
            format!("has the unit '{}', which no sensor has here", short(unit))
        };
        let names = Quantity::MEASURED.iter().flat_map(|quantity| quantity.units());
        // The ending is the same for all, so it is only added if it is there.
        let word = unit.strip_suffix(per.ending()).filter(|_| per != Per::One);
        let names = names.map(|(name, _)| *name).collect();
        return Err(Problem { text, word: word.map(|word| (short(word), names)) });
    }
    Ok(numbers)
}

/// The same for a sensor that measures this.
pub(super) fn parse_per(
    value: &str,
    quantity: Quantity,
    per: Per,
    counts: &[usize],
) -> Result<Vec<f64>, Problem> {
    let (numbers, unit) = split(value, counts)?;
    let factor = unit.map_or(Ok(1.0), |unit| factor(unit, quantity, per))?;
    Ok(numbers.into_iter().map(|number| number * factor).collect())
}

/// How much of the SI unit a unit is.
fn factor(unit: &str, quantity: Quantity, per: Per) -> Result<f64, Problem> {
    let units = quantity.units();
    let ending = per.ending();
    let name = unit.strip_suffix(ending);
    if let Some((_, factor)) = units.iter().find(|(other, _)| Some(*other) == name) {
        return Ok(*factor);
    }
    let names: Vec<_> = units.iter().map(|(name, _)| *name).collect();
    if names.is_empty() {
        let text = format!("has no unit, but '{}' is behind the number", short(unit));
        return Err(Problem { text, word: Some((short(unit), names)) });
    }
    let all: Vec<_> = names.iter().map(|name| format!("{name}{ending}")).collect();
    let what = match per {
        Per::One => String::new(),
        Per::RootHertz => " noise density".into(),
        Per::RootSecond => " drift".into(),
    };
    let quantity = quantity.name();
    let article = if quantity.starts_with(['a', 'e', 'i']) { "an" } else { "a" };
    let text = format!(
        "has the unit '{}', but {article} {quantity}{what} is in {}",
        short(unit),
        all.join(", ")
    );
    // Without the ending no other unit is meant.
    Err(Problem { text, word: name.map(|name| (short(name), names)) })
}

/// Separates numbers from their unit.
fn split<'v>(value: &'v str, counts: &[usize]) -> Result<Written<'v>, Problem> {
    let most = counts.last().copied().unwrap_or_default();
    let mut words = value.split_ascii_whitespace().peekable();
    let mut numbers = Vec::new();
    // Files can have very long values, so nothing is read beyond what is needed.
    while numbers.len() < most
        && let Some(word) = words.next_if(|word| is_number(word))
    {
        match word.parse::<f64>() {
            Ok(number) if number.is_finite() => numbers.push(number),
            _ => {
                return Err(Problem::new(format!(
                    "has a number that is too large: {}",
                    short(word)
                )));
            }
        }
    }
    let next = words.next();
    if !counts.contains(&numbers.len()) || next.is_some_and(is_number) {
        let needs: Vec<String> = counts
            .iter()
            .map(|count| match count {
                1 => "one number".into(),
                count => format!("{count} numbers"),
            })
            .collect();
        let found = match next {
            Some(word) if !is_number(word) => format!(", and '{}' is none", short(word)),
            _ => String::new(),
        };
        return Err(Problem::new(format!("needs {}{found}", needs.join(" or "))));
    }
    if words.next().is_some() {
        return Err(Problem::new("has something behind the unit"));
    }
    Ok((numbers, next))
}

/// Whether this is meant to be a number. The names `inf` and `nan` are not: the
/// schema could not tell them from units, and no value here can be either.
fn is_number(word: &str) -> bool {
    word.contains(|c: char| c.is_ascii_digit()) && word.parse::<f64>().is_ok()
}

/// The start of a word, which can be very long in a damaged file.
pub(super) fn short(word: &str) -> String {
    word.chars().take(30).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn one(value: &str, quantity: Quantity) -> Result<f64, String> {
        parse(value, quantity, &[1]).map(|found| found[0]).map_err(|problem| problem.text)
    }

    #[test]
    fn units_become_si() {
        for (value, quantity, expected) in [
            ("10 inch", Quantity::Length, 0.254),
            (" 10  in ", Quantity::Length, 0.254),
            ("10", Quantity::Length, 10.0),
            ("1 ft2", Quantity::Area, 0.09290304),
            ("120 g*cm2", Quantity::Inertia, 1.2e-5),
            // 60 turns per minute are one turn per second.
            ("60 rpm/V", Quantity::SpeedConstant, std::f64::consts::TAU),
            ("1500 mAh", Quantity::Charge, 5400.0),
            ("50 ms", Quantity::Time, 0.05),
            ("60 rpm", Quantity::Speed, std::f64::consts::TAU),
            ("12 mOhm", Quantity::Resistance, 0.012),
            ("-.5e1", Quantity::Ratio, -5.0),
        ] {
            let found = one(value, quantity).unwrap();
            // Only the rounding of one product differs.
            assert!((found - expected).abs() <= 4e-16 * expected.abs(), "{value}: {found}");
        }
        assert_eq!(parse("1 2 3 cm", Quantity::Length, &[1, 3]).unwrap(), [0.01, 0.02, 0.03]);
    }

    #[test]
    fn wrong_values_say_what_is_wrong() {
        let units = "a length is in m, cm, mm, inch, in, ft";
        for (value, quantity, expected) in [
            ("10 kg", Quantity::Length, format!("has the unit 'kg', but {units}")),
            ("10 Inch", Quantity::Length, format!("has the unit 'Inch', but {units}")),
            ("1 m", Quantity::Ratio, "has no unit, but 'm' is behind the number".into()),
            ("", Quantity::Length, "needs one number".into()),
            ("1 2", Quantity::Length, "needs one number".into()),
            ("10inch", Quantity::Length, "needs one number, and '10inch' is none".into()),
            ("nan", Quantity::Length, "needs one number, and 'nan' is none".into()),
            ("inf m", Quantity::Length, "needs one number, and 'inf' is none".into()),
            ("1e999", Quantity::Length, "has a number that is too large: 1e999".into()),
            ("1 m m", Quantity::Length, "has something behind the unit".into()),
        ] {
            assert_eq!(one(value, quantity), Err(expected), "{value}");
        }
    }

    #[test]
    fn names_of_units_are_different() {
        let others = [
            Quantity::Area,
            Quantity::Inertia,
            Quantity::SpeedConstant,
            Quantity::Resistance,
            Quantity::Speed,
            Quantity::Frequency,
        ];
        for quantity in Quantity::MEASURED.into_iter().chain(others) {
            let mut names: Vec<_> = quantity.units().iter().map(|(name, _)| *name).collect();
            assert!(quantity.units().first().is_none_or(|(_, factor)| *factor == 1.0));
            names.sort_unstable();
            names.dedup();
            assert_eq!(names.len(), quantity.units().len(), "{quantity:?}");
        }
    }
}
