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
}

/// Turns per minute in rad/s.
pub(super) const RPM: f64 = PI / 30.0;
const INCH: f64 = 0.0254;
const FOOT: f64 = 0.3048;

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
        }
    }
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

/// Reads numbers with one unit behind them, or without a unit for SI.
pub(super) fn parse(value: &str, quantity: Quantity, count: usize) -> Result<Vec<f64>, Problem> {
    let mut words = value.split_ascii_whitespace().peekable();
    let mut numbers = Vec::new();
    // Files can have very long values, so nothing is read beyond what is needed.
    while numbers.len() < count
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
    if numbers.len() < count || next.is_some_and(is_number) {
        let needs = if count == 1 { "one number".into() } else { format!("{count} numbers") };
        let found = match next {
            Some(word) if !is_number(word) => format!(", and '{}' is none", short(word)),
            _ => String::new(),
        };
        return Err(Problem::new(format!("needs {needs}{found}")));
    }
    let Some(unit) = next else { return Ok(numbers) };
    let units = quantity.units();
    if words.next().is_some() {
        return Err(Problem::new("has something behind the unit"));
    }
    let Some((_, factor)) = units.iter().find(|(name, _)| *name == unit) else {
        let names: Vec<_> = units.iter().map(|(name, _)| *name).collect();
        let (unit, name) = (short(unit), quantity.name());
        let text = if names.is_empty() {
            format!("has no unit, but '{unit}' is behind the number")
        } else {
            format!("has the unit '{unit}', but a {name} is in {}", names.join(", "))
        };
        return Err(Problem { text, word: Some((unit, names)) });
    };
    Ok(numbers.into_iter().map(|number| number * factor).collect())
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
        parse(value, quantity, 1).map(|found| found[0]).map_err(|problem| problem.text)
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
        assert_eq!(parse("1 2 3 cm", Quantity::Length, 3).unwrap(), [0.01, 0.02, 0.03]);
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
        for quantity in [
            Quantity::Ratio,
            Quantity::Length,
            Quantity::Area,
            Quantity::Inertia,
            Quantity::SpeedConstant,
            Quantity::Resistance,
            Quantity::Current,
            Quantity::Charge,
            Quantity::Time,
            Quantity::Speed,
        ] {
            let mut names: Vec<_> = quantity.units().iter().map(|(name, _)| *name).collect();
            assert!(quantity.units().first().is_none_or(|(_, factor)| *factor == 1.0));
            names.sort_unstable();
            names.dedup();
            assert_eq!(names.len(), quantity.units().len(), "{quantity:?}");
        }
    }
}
