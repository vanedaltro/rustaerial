//! The points of a grid, by their numbers.

use crate::TrimError;

/// The most points, and the most axes.
const MOST_POINTS: usize = 1_000_000;
const MOST_AXES: usize = 8;

/// A number that changes over a sweep.
#[derive(Clone, Debug, PartialEq)]
pub struct Axis {
    /// Its name, for the reader.
    pub name: String,
    /// Its values. Searches continue from one to the next, so they should be in order.
    pub values: Vec<f64>,
}

impl Axis {
    /// With these values.
    #[must_use]
    pub fn new(name: &str, values: Vec<f64>) -> Self {
        Self { name: name.to_owned(), values }
    }

    /// With as many values at equal distances, including both ends.
    #[must_use]
    pub fn even(name: &str, first: f64, last: f64, count: usize) -> Self {
        // One more than is allowed is enough to be refused.
        let count = count.min(MOST_POINTS + 1);
        #[expect(clippy::cast_precision_loss, reason = "at most a million")]
        let value = |at: usize| match at {
            0 => first,
            _ if at + 1 == count => last,
            _ => first + (last - first) * (at as f64 / (count - 1) as f64),
        };
        Self::new(name, (0..count).map(value).collect())
    }
}

/// All combinations of the values of some axes.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Grid {
    axes: Vec<Axis>,
    /// For each axis, how far its next value is in the list of points.
    strides: Vec<usize>,
    size: usize,
}

impl Grid {
    pub fn new(axes: Vec<Axis>) -> Result<Self, TrimError> {
        if axes.len() > MOST_AXES {
            return Err(TrimError::new(format!(
                "a sweep can have at most {MOST_AXES} axes, and not {}",
                axes.len()
            )));
        }
        for axis in &axes {
            if axis.values.is_empty() || !axis.values.iter().all(|value| value.is_finite()) {
                return Err(TrimError::new(format!(
                    "the axis '{}' of a sweep needs at least one value, and only finite ones",
                    axis.name
                )));
            }
        }
        let mut size = 1_usize;
        let mut strides = vec![0; axes.len()];
        for (axis, stride) in axes.iter().zip(&mut strides).rev() {
            *stride = size;
            size = size.saturating_mul(axis.values.len());
        }
        if size > MOST_POINTS {
            return Err(TrimError::new(format!(
                "a sweep can have at most {MOST_POINTS} points; take fewer values"
            )));
        }
        Ok(Self { axes, strides, size })
    }

    pub fn axes(&self) -> &[Axis] {
        &self.axes
    }

    pub fn size(&self) -> usize {
        self.size
    }

    /// The number of the value that a point has on an axis.
    pub fn index(&self, point: usize, axis: usize) -> usize {
        point / self.strides[axis] % self.axes[axis].values.len()
    }

    /// The point with these numbers of values. `None` if one is too large or missing.
    pub fn point(&self, indices: &[usize]) -> Option<usize> {
        if indices.len() != self.axes.len() {
            return None;
        }
        let parts = indices.iter().zip(&self.axes).zip(&self.strides);
        parts
            .map(|((index, axis), stride)| (*index < axis.values.len()).then(|| index * stride))
            .sum()
    }

    pub fn values(&self, point: usize) -> Vec<f64> {
        let axes = self.axes.iter().enumerate();
        axes.map(|(number, axis)| axis.values[self.index(point, number)]).collect()
    }

    /// A point with the names of its values, for a message.
    pub fn describe(&self, point: usize) -> String {
        let pairs = self.axes.iter().zip(self.values(point));
        let words: Vec<_> = pairs.map(|(axis, value)| format!("{} {value}", axis.name)).collect();
        if words.is_empty() { "the only point".to_owned() } else { words.join(", ") }
    }

    /// All points, in groups with the same number of steps from the first point.
    pub fn levels(&self) -> Vec<Vec<usize>> {
        let most = self.axes.iter().map(|axis| axis.values.len() - 1).sum::<usize>();
        let mut levels = vec![Vec::new(); most + 1];
        for point in 0..self.size {
            let level: usize = (0..self.axes.len()).map(|axis| self.index(point, axis)).sum();
            levels[level].push(point);
        }
        levels
    }

    /// The neighbour on a side: the one before on the first axis, the one after on it, and so on
    /// for all axes.
    pub fn neighbour(&self, point: usize, side: usize) -> Option<usize> {
        let axis = side / 2;
        let (index, stride) = (self.index(point, axis), self.strides[axis]);
        if side.is_multiple_of(2) {
            (index > 0).then(|| point - stride)
        } else {
            (index + 1 < self.axes[axis].values.len()).then(|| point + stride)
        }
    }

    /// The neighbours that are nearer to the first point.
    pub fn below(&self, point: usize) -> impl Iterator<Item = usize> + '_ {
        (0..self.axes.len()).filter_map(move |axis| self.neighbour(point, 2 * axis))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn points_know_their_neighbours() {
        let axes = vec![Axis::even("a", 0.0, 1.0, 3), Axis::new("b", vec![5.0, 7.0])];
        let grid = Grid::new(axes).expect("it is small");
        assert_eq!(grid.size(), 6);
        assert_eq!(grid.values(3), [0.5, 7.0]);
        assert_eq!(grid.point(&[1, 1]), Some(3));
        assert_eq!(grid.point(&[1, 2]), None);
        assert_eq!(grid.point(&[1]), None);
        let neighbours: Vec<_> = (0..4).map(|side| grid.neighbour(3, side)).collect();
        assert_eq!(neighbours, [Some(1), Some(5), Some(2), None]);
        assert_eq!(grid.levels(), [vec![0], vec![1, 2], vec![3, 4], vec![5]]);
        assert_eq!(grid.describe(3), "a 0.5, b 7");
    }

    #[test]
    fn grids_that_make_no_sense_are_refused() {
        for axes in [
            vec![Axis::new("a", Vec::new())],
            vec![Axis::new("a", vec![0.0, f64::NAN])],
            vec![Axis::even("a", 0.0, 1.0, usize::MAX)],
            vec![Axis::even("a", 0.0, 1.0, 2000); 2],
            vec![Axis::even("a", 0.0, 1.0, 1_000_000); 8],
            vec![Axis::even("a", 0.0, 1.0, 1); 9],
        ] {
            assert!(Grid::new(axes).is_err());
        }
        // Without an axis there is one point.
        assert_eq!(Grid::new(Vec::new()).expect("it is a grid").levels(), [[0]]);
        assert_eq!(Axis::even("a", 2.0, 3.0, 1).values, [2.0]);
    }
}
