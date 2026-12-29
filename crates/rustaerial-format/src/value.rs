//! Reads the values of attributes.

use crate::document::{Attribute, Element};
use crate::report::{Message, Report};

/// The elements that together give the attributes of one: those of the default
/// classes first, then the element itself. Later ones win.
#[derive(Clone, Debug)]
pub(crate) struct Layers<'a>(Vec<Element<'a>>);

impl<'a> Layers<'a> {
    /// `elements` must not be empty.
    pub(crate) fn new(elements: Vec<Element<'a>>) -> Self {
        Self(elements)
    }

    /// An element without defaults.
    pub(crate) fn only(element: Element<'a>) -> Self {
        Self(vec![element])
    }

    /// The elements, the weakest first. The element itself is the last.
    pub(crate) fn elements(&self) -> &[Element<'a>] {
        &self.0
    }

    /// The attributes with this name that have a value, the weakest first.
    /// MuJoCo treats an empty number as if it were not there.
    fn given<'n>(
        &self,
        name: &'n str,
    ) -> impl DoubleEndedIterator<Item = (Element<'a>, &'a Attribute)> + use<'_, 'a, 'n> {
        let all = self.0.iter().filter_map(move |e| Some((*e, e.attribute(name)?)));
        all.filter(|(_, attribute)| !attribute.value.trim().is_empty())
    }

    /// Whether any of them gives this attribute.
    pub(crate) fn has(&self, name: &str) -> bool {
        self.given(name).next().is_some()
    }

    /// The numbers of an attribute that must have exactly `N`.
    pub(crate) fn numbers<const N: usize>(
        &self,
        name: &str,
        report: &mut Report,
    ) -> Option<[f64; N]> {
        let mut values = None;
        for (element, attribute) in self.given(name) {
            let Some(found) = numbers(element, attribute, N, report) else { continue };
            match <[f64; N]>::try_from(found) {
                Ok(found) => values = Some(found),
                Err(found) => {
                    let (needs, has) = (count(N), found.len());
                    let text = format!("attribute '{name}' needs {needs}, not {has}");
                    report.add(Message::error(attribute.place.clone(), text).about(element.name()));
                }
            }
        }
        values
    }

    /// The numbers of an attribute that can have up to `N`. Each layer replaces
    /// only as many as it gives: `7` after a default of `1 2 3` makes `7 2 3`.
    pub(crate) fn some_numbers<const N: usize>(
        &self,
        name: &str,
        default: [f64; N],
        report: &mut Report,
    ) -> [f64; N] {
        let mut values = default;
        for (element, attribute) in self.given(name) {
            let Some(found) = numbers(element, attribute, N, report) else { continue };
            for (value, found) in values.iter_mut().zip(found) {
                *value = found;
            }
        }
        values
    }

    /// The value of an attribute with one number.
    pub(crate) fn number(&self, name: &str, report: &mut Report) -> Option<f64> {
        self.numbers(name, report).map(|[value]| value)
    }

    /// All numbers of an attribute that can have any number of them.
    pub(crate) fn list(&self, name: &str, report: &mut Report) -> Option<Vec<f64>> {
        let (element, attribute) = self.given(name).next_back()?;
        numbers(element, attribute, usize::MAX, report)
    }

    /// The whole numbers of an attribute that must have exactly `N`.
    pub(crate) fn integers<const N: usize>(
        &self,
        name: &str,
        report: &mut Report,
    ) -> Option<[i32; N]> {
        let mut values = None;
        for (element, attribute) in self.given(name) {
            let words = attribute.value.split_ascii_whitespace();
            // One more than needed shows that there are too many.
            let found: Option<Vec<i32>> = words.take(N + 1).map(|word| word.parse().ok()).collect();
            if let Some(found) = found.and_then(|found| found.try_into().ok()) {
                values = Some(found);
            } else {
                let needs =
                    if N == 1 { "one whole number".into() } else { format!("{N} whole numbers") };
                let text = format!("attribute '{name}' must be {needs}");
                report.add(Message::error(attribute.place.clone(), text).about(element.name()));
            }
        }
        values
    }

    /// The value of an attribute with one whole number.
    pub(crate) fn integer(&self, name: &str, report: &mut Report) -> Option<i32> {
        self.integers(name, report).map(|[value]| value)
    }

    /// The text of an attribute, also if it is empty.
    pub(crate) fn text(&self, name: &str) -> Option<&'a str> {
        self.0.iter().rev().find_map(|element| element.value(name))
    }

    /// The value of an attribute with one of these words.
    pub(crate) fn word<T: Copy>(
        &self,
        name: &str,
        words: &[(&str, T)],
        report: &mut Report,
    ) -> Option<T> {
        let mut value = None;
        // Not `given`: an empty word is a mistake.
        for element in &self.0 {
            let Some(attribute) = element.attribute(name) else { continue };
            if let Some((_, found)) = words.iter().find(|(word, _)| *word == attribute.value) {
                value = Some(*found);
                continue;
            }
            let all: Vec<_> = words.iter().map(|(word, _)| format!("'{word}'")).collect();
            let text = format!("attribute '{name}' must be {}", all.join(" or "));
            let words = words.iter().map(|(word, _)| *word);
            report.unknown(*element, name, &attribute.value, words, text);
        }
        value
    }

    /// The value of an attribute that is `true` or `false`.
    pub(crate) fn boolean(&self, name: &str, report: &mut Report) -> Option<bool> {
        self.word(name, &[("true", true), ("false", false)], report)
    }

    /// Reports that a needed attribute is missing.
    pub(crate) fn require(&self, names: &[&str], report: &mut Report) -> bool {
        let Some(&element) = self.0.last() else { return false };
        let mut has_all = true;
        for name in names.iter().filter(|name| !self.has(name)) {
            report.error(element, format!("attribute '{name}' is missing"));
            has_all = false;
        }
        has_all
    }
}

fn count(numbers: usize) -> String {
    if numbers == 1 { "1 number".into() } else { format!("{numbers} numbers") }
}

/// Up to `most` numbers, or `None` after reporting what is wrong.
fn numbers(
    element: Element<'_>,
    attribute: &Attribute,
    most: usize,
    report: &mut Report,
) -> Option<Vec<f64>> {
    let mut found = Vec::new();
    let mut problem = None;
    for word in attribute.value.split_ascii_whitespace() {
        if found.len() == most {
            problem = Some(format!("has more than {}", count(most)));
            break;
        }
        match number(word) {
            Ok(number) => found.push(number),
            Err(reason) => {
                problem = Some(reason);
                break;
            }
        }
    }
    let Some(problem) = problem else { return Some(found) };
    let text = format!("attribute '{}' {problem}", attribute.name);
    report.add(Message::error(attribute.place.clone(), text).about(element.name()));
    None
}

/// Reads one number. The error completes the sentence "the attribute ...".
fn number(word: &str) -> Result<f64, String> {
    // A damaged file can have a very long word.
    let shown: String = word.chars().take(30).collect();
    match word.parse::<f64>() {
        Ok(value) if value.is_nan() => Err("must not be 'nan'".into()),
        // MuJoCo allows `inf`, but not a number that is too large.
        Ok(value) if value.is_infinite() && word.contains(|c: char| c.is_ascii_digit()) => {
            Err(format!("has the number '{shown}', which is too large"))
        }
        Ok(value) => Ok(value),
        Err(_) => Err(format!("has '{shown}', which is not a number")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::report::Place;
    use crate::xml;

    fn with_layers(layers: &[&str], test: impl Fn(&Layers<'_>, &mut Report)) -> Vec<String> {
        let text = format!("<m>{}</m>", layers.join("\n"));
        let mut report = Report::default();
        let document = xml::parse(&text, &Place::start_of("m"), &mut report).unwrap();
        test(&Layers::new(document.root().children().collect()), &mut report);
        report.messages().iter().map(ToString::to_string).collect()
    }

    #[test]
    fn later_layers_replace_what_they_give() {
        let layers = ["<a x='1 2 3' y='1 2 3' z='1'/>", "<a x='7' y='4 5 6' z=' '/>", "<a/>"];
        let messages = with_layers(&layers, |layers, report| {
            assert_eq!(layers.some_numbers("x", [0.0; 4], report), [7.0, 2.0, 3.0, 0.0]);
            assert_eq!(layers.numbers("y", report), Some([4.0, 5.0, 6.0]));
            assert_eq!(layers.number("z", report), Some(1.0));
            assert_eq!(layers.number("w", report), None);
            assert_eq!(layers.list("x", report), Some(vec![7.0]));
            assert_eq!(layers.integer("z", report), Some(1));
        });
        assert_eq!(messages, [""; 0]);
    }

    #[test]
    fn numbers_are_those_of_mujoco() {
        for (word, value) in [
            ("+1.5", 1.5),
            ("5.", 5.0),
            (".5", 0.5),
            ("-1E3", -1000.0),
            ("1e-999", 0.0),
            ("inf", f64::INFINITY),
            ("-Infinity", f64::NEG_INFINITY),
        ] {
            assert_eq!(number(word), Ok(value), "{word}");
        }
        for word in ["nan", "-nan", "1e999", "1,2", "1d2", "x", "--1", "1_0"] {
            assert!(number(word).is_err(), "{word}");
        }
    }

    #[test]
    fn wrong_values_are_named() {
        let layers = ["<a x='1 2' y='1 b' z='1 2 3 4' w='True' v='1e999'/>"];
        let messages = with_layers(&layers, |layers, report| {
            for name in ["x", "y", "z"] {
                assert_eq!(layers.numbers::<3>(name, report), None);
            }
            assert_eq!(layers.boolean("w", report), None);
            assert_eq!(layers.number("v", report), None);
            assert_eq!(layers.integer("x", report), None);
            assert!(!layers.require(&["x", "u"], report));
        });
        assert_eq!(
            messages,
            [
                "m:1:7: error: <a>: attribute 'x' needs 3 numbers, not 2",
                "m:1:15: error: <a>: attribute 'y' has 'b', which is not a number",
                "m:1:23: error: <a>: attribute 'z' has more than 3 numbers",
                "m:1:35: error: <a>: attribute 'w' must be 'true' or 'false'; did you mean 'true'?",
                "m:1:44: error: <a>: attribute 'v' has the number '1e999', which is too large",
                "m:1:7: error: <a>: attribute 'x' must be one whole number",
                "m:1:4: error: <a>: attribute 'u' is missing",
            ]
        );
    }
}
