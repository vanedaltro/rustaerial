//! Compares attitudes as one angle, because single elements of a quaternion say
//! little, and q and -q are the same attitude.

use std::collections::BTreeMap;

use crate::table::Table;

const SUFFIX: &str = ".attitude";
const ELEMENTS: [&str; 4] = [".w", ".x", ".y", ".z"];

/// How far the length of an attitude may be from one. Programs normalise it at
/// every step, so more than rounding means that a column is wrong.
const LENGTH_TOLERANCE: f64 = 1e-9;

pub fn is_attitude(signal: &str) -> bool {
    signal.ends_with(SUFFIX)
}

/// The columns of a signal: four for an attitude, otherwise one.
pub fn columns(signal: &str) -> Vec<String> {
    if is_attitude(signal) {
        ELEMENTS.iter().map(|element| format!("{signal}{element}")).collect()
    } else {
        vec![signal.to_owned()]
    }
}

/// Replaces the four columns of each attitude by one. The reference becomes
/// zero, and our value the angle between the two, in rad.
pub fn to_angles(
    reference: &mut Table,
    ours: &mut BTreeMap<String, Vec<f64>>,
) -> Result<(), String> {
    let first = |(name, _): &(String, Vec<f64>)| {
        name.strip_suffix(ELEMENTS[0]).filter(|signal| is_attitude(signal)).map(str::to_owned)
    };
    let signals: Vec<String> = reference.signals.iter().filter_map(first).collect();
    for signal in signals {
        let mut expected = Vec::new();
        let mut actual = Vec::new();
        for column in columns(&signal) {
            let missing = || format!("`{column}` is missing");
            let place = reference.signals.iter().position(|(name, _)| *name == column);
            expected.push(reference.signals.remove(place.ok_or_else(missing)?).1);
            actual.push(ours.remove(&column).ok_or_else(missing)?);
        }
        let rows = reference.times.len();
        let angles = (0..rows)
            .map(|row| {
                let expected = quaternion(&expected, row);
                let actual = quaternion(&actual, row);
                match (expected, actual) {
                    (Some(a), Some(b)) => Ok(angle(a, b)),
                    (None, _) => Err("the reference"),
                    (_, None) => Err("our result"),
                }
                .map_err(|owner| {
                    let time = reference.times[row];
                    format!("{owner} for `{signal}` at t = {time} s is not of length one")
                })
            })
            .collect::<Result<Vec<f64>, String>>()?;
        reference.signals.push((signal.clone(), vec![0.0; rows]));
        ours.insert(signal, angles);
    }
    Ok(())
}

/// One row of four columns, if it has length one.
fn quaternion(columns: &[Vec<f64>], row: usize) -> Option<[f64; 4]> {
    let mut result = [0.0; 4];
    for (element, column) in result.iter_mut().zip(columns) {
        *element = *column.get(row)?;
    }
    let length = result.iter().map(|v| v * v).sum::<f64>().sqrt();
    // False for NaN as well.
    ((length - 1.0).abs() <= LENGTH_TOLERANCE).then_some(result)
}

/// The angle of the turn from one attitude to the other, from 0 to pi. The arc
/// tangent keeps small angles exact, where an arc cosine would lose half the
/// digits.
fn angle([aw, ax, ay, az]: [f64; 4], [bw, bx, by, bz]: [f64; 4]) -> f64 {
    let x = aw * bx - ax * bw - ay * bz + az * by;
    let y = aw * by + ax * bz - ay * bw - az * bx;
    let z = aw * bz - ax * by + ay * bx - az * bw;
    let w = aw * bw + ax * bx + ay * by + az * bz;
    2.0 * x.hypot(y).hypot(z).atan2(w.abs())
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;

    #[test]
    fn the_angle_is_that_of_the_shorter_turn() {
        let start = [0.5, 0.5, -0.5, 0.5];
        // `start` turned by `angle` about its own y axis.
        let turned = |angle: f64| {
            let (s, c) = (angle / 2.0).sin_cos();
            let [w, x, y, z] = start;
            [w * c - y * s, x * c - z * s, y * c + w * s, z * c + x * s]
        };
        for size in [0.0, 1e-12, 1e-6, 0.3, 3.0, PI] {
            for sign in [1.0, -1.0] {
                let other = turned(size * sign);
                // Rounding of the elements, 1.1e-16 each, moves an angle by less.
                assert!((angle(start, other) - size).abs() < 1e-15, "{size}");
                assert!((angle(start, other.map(|v| -v)) - size).abs() < 1e-15, "{size}");
            }
        }
        // Beyond half a turn, the other way round is shorter.
        assert!((angle(start, turned(4.0)) - (2.0 * PI - 4.0)).abs() < 1e-15);
    }

    fn one_row(w: f64) -> (Table, BTreeMap<String, Vec<f64>>) {
        let names = columns("body.attitude");
        let reference = names.iter().zip([1.0, 0.0, 0.0, 0.0]);
        let ours = names.iter().zip([w, 0.0, 0.0, 0.0]);
        (
            Table {
                times: vec![0.0],
                signals: reference.map(|(name, value)| (name.clone(), vec![value])).collect(),
            },
            ours.map(|(name, value)| (name.clone(), vec![value])).collect(),
        )
    }

    #[test]
    fn four_columns_become_one_and_the_sign_does_not_matter() {
        let (mut reference, mut ours) = one_row(-1.0);
        to_angles(&mut reference, &mut ours).unwrap();
        assert_eq!(reference.signals, [("body.attitude".to_owned(), vec![0.0])]);
        assert_eq!(ours, BTreeMap::from([("body.attitude".to_owned(), vec![0.0])]));
    }

    #[test]
    fn an_attitude_must_have_length_one_and_all_columns() {
        for w in [0.0, 1.1, f64::NAN, f64::INFINITY] {
            let (mut reference, mut ours) = one_row(w);
            let error = to_angles(&mut reference, &mut ours).unwrap_err();
            assert!(error.contains("our result for `body.attitude` at t = 0 s"), "{error}");
        }
        let (mut reference, mut ours) = one_row(1.0);
        ours.remove("body.attitude.y");
        let error = to_angles(&mut reference, &mut ours).unwrap_err();
        assert!(error.contains("`body.attitude.y` is missing"), "{error}");
    }
}
