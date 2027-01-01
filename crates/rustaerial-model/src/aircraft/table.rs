//! The tables that functions look values up in.

use std::ops::Range;

use rustaerial_math::Real;

/// The numbers of a table with one or two inputs, or a layer of one with three.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Layer {
    /// Where it is among the other layers. Without others this is ignored.
    pub place: f64,
    /// The first input at each row, rising.
    pub rows: Vec<f64>,
    /// The second input at each column, rising. Empty for a table with one input.
    pub columns: Vec<f64>,
    /// The values, row after row.
    pub values: Vec<f64>,
}

/// The descriptions of all tables of an aircraft.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TableSpecs {
    /// Each table has one layer, or several with rising places for a third input.
    pub tables: Vec<Vec<Layer>>,
}

/// Where a layer is in [`Tables::numbers`]: its rows, then its columns, then its values.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Grid {
    start: u32,
    rows: u32,
    /// Zero for a table with one input.
    columns: u32,
}

/// All tables of a compiled aircraft, as flat lists.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Tables<T> {
    /// All numbers of all tables, one after the other.
    pub numbers: Vec<T>,
    grids: Vec<Grid>,
    /// The layers of each table in `grids`, and where their places begin in the numbers.
    stacks: Vec<(Range<u32>, u32)>,
}

impl TableSpecs {
    /// Adds a table, and returns its number.
    pub fn add(&mut self, layers: Vec<Layer>) -> u32 {
        self.tables.push(layers);
        // More than that many do not fit into memory.
        u32::try_from(self.tables.len() - 1).unwrap_or(u32::MAX)
    }

    /// The first thing that is wrong.
    pub(crate) fn check<T: Real>(&self) -> Result<(), String> {
        let is_finite = |numbers: &[f64]| numbers.iter().all(|n| T::from_f64(*n).is_finite());
        // Two that are equal in the number type of the model would be divided by zero.
        let rises = |numbers: &[f64]| {
            numbers.windows(2).all(|pair| T::from_f64(pair[0]) < T::from_f64(pair[1]))
        };
        let count: usize = self.tables.iter().flatten().map(Layer::size).sum();
        if u32::try_from(count).is_err() {
            return Err("its tables have too many numbers".into());
        }
        for (number, layers) in self.tables.iter().enumerate() {
            let places: Vec<_> = layers.iter().map(|layer| layer.place).collect();
            let is_right = |layer: &Layer| {
                let size = layer.rows.len() * layer.columns.len().max(1);
                !layer.rows.is_empty()
                    && layer.values.len() == size
                    && [&layer.rows, &layer.columns].iter().all(|n| is_finite(n) && rises(n))
                    && is_finite(&layer.values)
            };
            let has_places = layers.len() < 2 || is_finite(&places) && rises(&places);
            if layers.is_empty() || !has_places || !layers.iter().all(is_right) {
                return Err(format!(
                    "table {number} needs finite numbers, rising rows, columns and layers, and a \
                     value for each of them"
                ));
            }
        }
        Ok(())
    }

    pub(crate) fn compile<T: Real>(&self) -> Tables<T> {
        let mut compiled = Tables { numbers: Vec::new(), grids: Vec::new(), stacks: Vec::new() };
        // The check found that there are fewer.
        let small = |count: usize| u32::try_from(count).unwrap_or(u32::MAX);
        for layers in &self.tables {
            let first = small(compiled.grids.len());
            for layer in layers {
                compiled.grids.push(Grid {
                    start: small(compiled.numbers.len()),
                    rows: small(layer.rows.len()),
                    columns: small(layer.columns.len()),
                });
                let numbers = [&layer.rows, &layer.columns, &layer.values].into_iter().flatten();
                compiled.numbers.extend(numbers.map(|number| T::from_f64(*number)));
            }
            let places = small(compiled.numbers.len());
            compiled.numbers.extend(layers.iter().map(|layer| T::from_f64(layer.place)));
            compiled.stacks.push((first..small(compiled.grids.len()), places));
        }
        compiled
    }
}

impl Layer {
    /// How many numbers it has, with its place.
    fn size(&self) -> usize {
        1 + self.rows.len() + self.columns.len() + self.values.len()
    }
}

impl<T: Real> Tables<T> {
    /// The value at a row, column and layer. A table ignores the inputs that it does not
    /// have. Beyond an end, the value there is used. NaN if there is no such table.
    #[inline]
    #[must_use]
    pub fn look_up(&self, table: u32, [row, column, layer]: [T; 3]) -> T {
        let Some((layers, places)) = self.stacks.get(table as usize) else {
            return T::from_f64(f64::NAN);
        };
        let grids = &self.grids[layers.start as usize..layers.end as usize];
        let at = |number: usize| self.look_into(grids[number], row, column);
        if grids.len() == 1 {
            return at(0);
        }
        let places = &self.numbers[*places as usize..][..grids.len()];
        let (low, share) = between(places, layer);
        if share == T::ZERO {
            return at(low);
        }
        let (one, other) = (at(low), at(low + 1));
        share * (other - one) + one
    }

    #[inline]
    fn look_into(&self, grid: Grid, row: T, column: T) -> T {
        let Grid { start, rows, columns } = grid;
        let (rows, columns) = (rows as usize, columns as usize);
        let (at_rows, rest) = self.numbers[start as usize..].split_at(rows);
        let (low, share) = between(at_rows, row);
        if columns == 0 {
            let value = rest[low];
            // Also where there is no next row.
            return if share == T::ZERO { value } else { share * (rest[low + 1] - value) + value };
        }
        let (at_columns, values) = rest.split_at(columns);
        let (left, side) = between(at_columns, column);
        let first = &values[low * columns..][..columns];
        let next = &values[(low * columns + columns).min((rows - 1) * columns)..][..columns];
        let mixed = |column: usize| share * next[column] + (T::ONE - share) * first[column];
        let value = mixed(left);
        if side == T::ZERO { value } else { side * (mixed(left + 1) - value) + value }
    }
}

/// The last number that is not above `x`, and how far `x` is from there to the next. Beyond
/// the ends this is the end itself. The share is zero if there is no next one.
#[inline]
fn between<T: Real>(rising: &[T], x: T) -> (usize, T) {
    let last = rising.len() - 1;
    if x >= rising[last] {
        return (last, T::ZERO);
    }
    if x <= rising[0] || last == 0 {
        return (0, T::ZERO);
    }
    let (mut low, mut high) = (0, last);
    while high - low > 1 {
        let middle = low.midpoint(high);
        if rising[middle] <= x {
            low = middle;
        } else {
            high = middle;
        }
    }
    (low, (x - rising[low]) / (rising[high] - rising[low]))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn layer(place: f64, rows: &[f64], columns: &[f64], values: &[f64]) -> Layer {
        let [rows, columns, values] = [rows, columns, values].map(<[f64]>::to_vec);
        Layer { place, rows, columns, values }
    }

    #[test]
    fn layers_can_have_their_own_rows() {
        let mut specs = TableSpecs::default();
        let line = specs.add(vec![layer(0.0, &[1.0, 2.0, 4.0], &[], &[10.0, 20.0, 0.0])]);
        let layers = specs.add(vec![
            layer(0.0, &[0.0, 1.0], &[0.0, 1.0, 2.0], &[0.0, 1.0, 2.0, 10.0, 11.0, 12.0]),
            layer(2.0, &[0.0], &[0.0, 4.0], &[100.0, 140.0]),
        ]);
        specs.check::<f32>().unwrap();
        let tables = specs.compile::<f64>();
        let at = |table, inputs| tables.look_up(table, inputs);
        for (row, value) in [(0.0, 10.0), (1.5, 15.0), (2.0, 20.0), (3.0, 10.0), (9.0, 0.0)] {
            assert_eq!(at(line, [row, 7.0, 7.0]), value, "{row}");
        }
        assert_eq!(at(layers, [0.5, 1.5, 0.0]), 6.5);
        assert_eq!(at(layers, [0.5, 1.5, 3.0]), 115.0);
        assert_eq!(at(layers, [0.5, 1.5, 1.0]), f64::midpoint(6.5, 115.0));
        assert!(at(line, [f64::NAN; 3]).is_nan() && at(layers, [f64::NAN, 1.0, 0.0]).is_nan());
        assert!(at(2, [0.0; 3]).is_nan());
    }

    #[test]
    fn what_would_divide_by_zero_is_refused() {
        // These are two numbers in f64, but one in f32.
        let close = layer(0.0, &[1.0, 1.0 + 1e-12], &[], &[0.0, 1.0]);
        let specs = TableSpecs { tables: vec![vec![close]] };
        assert!(specs.check::<f64>().is_ok() && specs.check::<f32>().is_err());
        for wrong in [
            vec![],
            vec![layer(0.0, &[], &[], &[])],
            vec![layer(0.0, &[1.0, 0.0], &[], &[0.0, 1.0])],
            vec![layer(0.0, &[0.0, 1.0], &[0.0, 1.0], &[0.0, 1.0])],
            vec![layer(0.0, &[0.0], &[], &[f64::INFINITY])],
            vec![layer(1.0, &[0.0], &[], &[0.0]), layer(1.0, &[0.0], &[], &[0.0])],
        ] {
            assert!(
                TableSpecs { tables: vec![wrong.clone()] }.check::<f64>().is_err(),
                "{wrong:?}"
            );
        }
    }
}
