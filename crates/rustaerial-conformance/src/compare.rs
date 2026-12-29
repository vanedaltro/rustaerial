//! Compares results with a reference.
//!
//! Adapted from rustscape (MIT), see `THIRD-PARTY.md`.

use std::collections::BTreeMap;

use serde::Serialize;

use crate::case::Tolerance;
use crate::table::Table;

/// One compared value.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Sample {
    /// Signal name.
    pub signal: String,
    /// Time in seconds.
    pub time: f64,
    /// Our value.
    pub actual: f64,
    /// The value of the reference.
    pub expected: f64,
    /// Size of the difference between the two.
    pub difference: f64,
    /// Largest difference that passes.
    pub allowed: f64,
    /// The difference divided by the allowed one, so above 1 fails. Empty if
    /// the values differ although no difference is allowed.
    pub share_of_tolerance: Option<f64>,
}

impl Sample {
    fn within(&self) -> bool {
        self.difference <= self.allowed
    }

    fn share(&self) -> f64 {
        self.share_of_tolerance.unwrap_or(f64::INFINITY)
    }
}

/// The outcome of comparing every sample of a reference.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Comparison {
    /// Number of compared values.
    pub compared: usize,
    /// The largest difference.
    pub largest: Sample,
    /// The value that uses the largest share of its tolerance. It can be
    /// another one than `largest`, because each signal has its own tolerance.
    pub closest_to_limit: Sample,
    /// The first value outside the tolerance, for each signal that has one.
    pub violations: Vec<Sample>,
}

/// Compares `actual`, sampled at the times of the reference, with it.
///
/// A value passes when `|actual - expected| <= absolute + relative *
/// |expected|`. The caller has checked that all three name the same signals;
/// what is missing or not finite is an error all the same.
pub fn compare(
    reference: &Table,
    actual: &BTreeMap<String, Vec<f64>>,
    tolerances: &BTreeMap<String, Tolerance>,
) -> Result<Comparison, String> {
    let mut compared = 0;
    let mut largest: Option<Sample> = None;
    let mut closest: Option<Sample> = None;
    let mut violations = Vec::new();
    for (signal, expected) in &reference.signals {
        let tolerance =
            tolerances.get(signal).ok_or_else(|| format!("signal `{signal}` has no tolerance"))?;
        let actual = actual
            .get(signal)
            .filter(|values| values.len() == reference.times.len())
            .ok_or_else(|| format!("signal `{signal}` has no result for every time"))?;
        let mut failed = false;
        for ((&time, &expected), &actual) in reference.times.iter().zip(expected).zip(actual) {
            let sample = sample(signal, time, actual, expected, tolerance)?;
            compared += 1;
            if !sample.within() && !failed {
                failed = true;
                violations.push(sample.clone());
            }
            // The first of equal values stays, so the report is stable.
            if closest.as_ref().is_none_or(|best| sample.share() > best.share()) {
                closest = Some(sample.clone());
            }
            if largest.as_ref().is_none_or(|best| sample.difference > best.difference) {
                largest = Some(sample);
            }
        }
    }
    match (largest, closest) {
        (Some(largest), Some(closest_to_limit)) => {
            Ok(Comparison { compared, largest, closest_to_limit, violations })
        }
        _ => Err("nothing was compared".to_owned()),
    }
}

fn sample(
    signal: &str,
    time: f64,
    actual: f64,
    expected: f64,
    tolerance: &Tolerance,
) -> Result<Sample, String> {
    if !actual.is_finite() {
        return Err(format!("our result for `{signal}` at t = {time} s is {actual}"));
    }
    let difference = (actual - expected).abs();
    let allowed = tolerance.absolute + tolerance.relative * expected.abs();
    // An infinite limit would let everything pass.
    if !difference.is_finite() || !allowed.is_finite() {
        return Err(format!("`{signal}` at t = {time} s is too large to compare"));
    }
    let share = if difference == 0.0 { 0.0 } else { difference / allowed };
    let share_of_tolerance = share.is_finite().then_some(share);
    let signal = signal.to_owned();
    Ok(Sample { signal, time, actual, expected, difference, allowed, share_of_tolerance })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tolerance(absolute: f64, relative: f64) -> Tolerance {
        Tolerance { absolute, relative, reason: "test".to_owned() }
    }

    fn one(actual: &[f64], expected: &[f64], limit: Tolerance) -> Result<Comparison, String> {
        let mut time = 0.0;
        let times = expected.iter().map(|_| {
            time += 1.0;
            time
        });
        let reference =
            Table { times: times.collect(), signals: vec![("x".to_owned(), expected.to_vec())] };
        compare(
            &reference,
            &BTreeMap::from([("x".to_owned(), actual.to_vec())]),
            &BTreeMap::from([("x".to_owned(), limit)]),
        )
    }

    fn passes(actual: f64, expected: f64, absolute: f64, relative: f64) -> bool {
        one(&[actual], &[expected], tolerance(absolute, relative)).unwrap().violations.is_empty()
    }

    #[test]
    fn a_difference_equal_to_the_limit_passes_and_the_next_number_fails() {
        // Powers of two, so that the sums are exact.
        assert!(passes(0.25, 0.0, 0.25, 0.0));
        assert!(!passes(0.25_f64.next_up(), 0.0, 0.25, 0.0));
        assert!(passes(-0.25, 0.0, 0.25, 0.0));
        assert!(!passes(-0.25_f64.next_up(), 0.0, 0.25, 0.0));
        // 0.25 + 0.5 * |-4| = 2.25
        assert!(passes(-1.75, -4.0, 0.25, 0.5));
        assert!(!passes(-1.75 + 4.0 * f64::EPSILON, -4.0, 0.25, 0.5));
        // The relative part follows the reference, not our value.
        assert!(!passes(8.0, 4.0, 0.0, 0.5));
        assert!(passes(4.0, 8.0, 0.0, 0.5));
    }

    #[test]
    fn a_zero_tolerance_asks_for_equal_values() {
        assert!(passes(1.0, 1.0, 0.0, 0.0));
        let result = one(&[1.0_f64.next_up()], &[1.0], tolerance(0.0, 0.0)).unwrap();
        assert_eq!(result.violations.len(), 1);
        assert_eq!(result.closest_to_limit.share_of_tolerance, None);
    }

    #[test]
    fn a_failure_reports_the_first_sample_and_the_largest() {
        let result = one(&[1.0, 1.5, 4.0], &[1.0, 1.0, 1.0], tolerance(0.25, 0.0)).unwrap();
        assert_eq!(result.compared, 3);
        assert_eq!(result.violations.len(), 1);
        let first = &result.violations[0];
        assert_eq!((first.time, first.actual, first.expected), (2.0, 1.5, 1.0));
        assert_eq!((first.difference, first.allowed), (0.5, 0.25));
        assert_eq!(result.largest.time, 3.0);
        assert_eq!(result.largest.share_of_tolerance, Some(12.0));
    }

    #[test]
    fn largest_and_closest_to_limit_can_be_different_signals() {
        let reference = Table {
            times: vec![0.0],
            signals: vec![("far".to_owned(), vec![0.0]), ("near".to_owned(), vec![0.0])],
        };
        let actual =
            BTreeMap::from([("far".to_owned(), vec![1.0]), ("near".to_owned(), vec![0.5])]);
        let tolerances = BTreeMap::from([
            ("far".to_owned(), tolerance(8.0, 0.0)),
            ("near".to_owned(), tolerance(1.0, 0.0)),
        ]);
        let result = compare(&reference, &actual, &tolerances).unwrap();
        assert_eq!(result.violations, []);
        assert_eq!((result.largest.signal.as_str(), result.largest.difference), ("far", 1.0));
        assert_eq!(result.closest_to_limit.signal, "near");
        assert_eq!(result.closest_to_limit.share_of_tolerance, Some(0.5));
    }

    #[test]
    fn what_cannot_be_compared_is_an_error() {
        let limit = || tolerance(1.0, 0.0);
        assert!(one(&[f64::NAN], &[1.0], limit()).unwrap_err().contains("NaN"));
        assert!(one(&[f64::INFINITY], &[1.0], limit()).unwrap_err().contains("inf"));
        assert!(one(&[1.0], &[1.0, 1.0], limit()).unwrap_err().contains("every time"));
        assert!(one(&[], &[], limit()).unwrap_err().contains("nothing"));
        assert!(one(&[f64::MAX], &[f64::MIN], limit()).unwrap_err().contains("too large"));
        let wide = tolerance(f64::MAX, 1.0);
        assert!(one(&[0.0], &[f64::MAX], wide).unwrap_err().contains("too large"));
        let reference = Table { times: vec![0.0], signals: vec![("x".to_owned(), vec![0.0])] };
        let none = BTreeMap::new();
        assert!(compare(&reference, &none, &BTreeMap::new()).unwrap_err().contains("tolerance"));
    }
}
