//! What a value holds, and how a text becomes one.

use serde::{Deserialize, Serialize};

/// The content of a named value. In JSON it is a plain number, list, `true`, text or
/// `null`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum Data {
    /// Yes or no.
    Flag(bool),
    /// A whole number, such as a seed. It also counts as a number.
    Integer(u64),
    /// A number.
    Number(f64),
    /// Several numbers, such as a position.
    Vector(Vec<f64>),
    /// Pairs of advance ratio and coefficient.
    Table(Vec<[f64; 2]>),
    /// A name, or one of several words.
    Text(String),
    /// Not given. A limit then does not exist.
    Nothing,
}

impl Data {
    /// Reads what a person typed: `1.5`, `0 0 1` or `0,0,1` for several numbers,
    /// `true` or `false`, `none`, and otherwise a text. Whether it fits a value is
    /// checked when it is used.
    #[must_use]
    pub fn from_text(text: &str) -> Self {
        let text = text.trim();
        match text {
            "true" => return Self::Flag(true),
            "false" => return Self::Flag(false),
            "none" => return Self::Nothing,
            _ => {}
        }
        if let Ok(number) = text.parse() {
            return Self::Integer(number);
        }
        let parts = text.split(|c: char| c == ',' || c.is_whitespace());
        let numbers: Result<Vec<f64>, _> =
            parts.filter(|part| !part.is_empty()).map(str::parse).collect();
        match numbers.as_deref() {
            Ok([number]) => Self::Number(*number),
            Ok([_, ..]) => Self::Vector(numbers.unwrap_or_default()),
            _ => Self::Text(text.into()),
        }
    }

    /// Its numbers, if it is made of numbers.
    #[must_use]
    pub fn numbers(&self) -> Option<Vec<f64>> {
        match self {
            // Above 2^53 the nearest number is good enough.
            #[allow(clippy::cast_precision_loss, reason = "it is meant as a number")]
            Self::Integer(number) => Some(vec![*number as f64]),
            Self::Number(number) => Some(vec![*number]),
            Self::Vector(numbers) => Some(numbers.clone()),
            _ => None,
        }
    }

    /// One number, or several as a list.
    pub(crate) fn from_numbers(numbers: &[f64]) -> Self {
        match numbers {
            [number] => Self::Number(*number),
            _ => Self::Vector(numbers.to_vec()),
        }
    }

    /// Exactly `count` finite numbers.
    pub(crate) fn exactly(&self, count: usize) -> Result<Vec<f64>, String> {
        let numbers = self.numbers().filter(|numbers| numbers.len() == count);
        let numbers = numbers.ok_or_else(|| match count {
            1 => "a single number is needed".to_owned(),
            _ => format!("{count} numbers are needed"),
        })?;
        if numbers.iter().all(|number| number.is_finite()) {
            Ok(numbers)
        } else {
            Err("numbers must be finite".into())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn typed_texts_become_what_they_look_like() {
        for (text, data) in [
            ("1.5", Data::Number(1.5)),
            (" 7 ", Data::Integer(7)),
            ("-7", Data::Number(-7.0)),
            ("18446744073709551615", Data::Integer(u64::MAX)),
            ("0 0 1", Data::Vector(vec![0.0, 0.0, 1.0])),
            ("0, 0,-1e-3", Data::Vector(vec![0.0, 0.0, -1e-3])),
            ("true", Data::Flag(true)),
            ("none", Data::Nothing),
            ("RK4", Data::Text("RK4".into())),
            ("", Data::Text(String::new())),
            ("1 kg", Data::Text("1 kg".into())),
        ] {
            assert_eq!(Data::from_text(text), data, "{text}");
        }
    }

    #[test]
    fn json_has_plain_values() {
        for (data, json) in [
            (Data::Flag(true), "true"),
            (Data::Integer(3), "3"),
            (Data::Number(1.5), "1.5"),
            (Data::Vector(vec![1.0, 2.0]), "[1.0,2.0]"),
            (Data::Table(vec![[0.0, 0.1], [0.5, 0.0]]), "[[0.0,0.1],[0.5,0.0]]"),
            (Data::Text("cw".into()), "\"cw\""),
            (Data::Nothing, "null"),
        ] {
            assert_eq!(serde_json::to_string(&data).unwrap(), json);
            assert_eq!(serde_json::from_str::<Data>(json).unwrap(), data);
        }
    }

    #[test]
    fn numbers_must_be_finite_and_as_many_as_needed() {
        assert_eq!(Data::Integer(2).exactly(1), Ok(vec![2.0]));
        for data in ["nan", "inf", "1 2", "cw"].map(Data::from_text) {
            assert!(data.exactly(1).is_err(), "{data:?}");
        }
    }
}
