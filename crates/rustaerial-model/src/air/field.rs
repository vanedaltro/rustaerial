//! Wind on a regular grid in space, and optionally over time.

use std::ops::Range;
use std::sync::Arc;

use rustaerial_math::{Real, Vec3};

use super::Plan;
use crate::builder::fits;

/// Evenly spaced places along an axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Axis {
    /// The smallest one.
    pub first: f64,
    /// The distance between two of them, above zero. It has no meaning if there is only one.
    pub step: f64,
    /// How many there are. With only one the wind is the same all along this axis.
    pub count: usize,
}

impl Axis {
    /// Where one of its places is. The first has the number 0.
    #[must_use]
    pub fn place(&self, number: usize) -> f64 {
        #[allow(clippy::cast_precision_loss, reason = "at most a few million")]
        let number = number as f64;
        self.first + self.step * number
    }
}

impl Default for Axis {
    fn default() -> Self {
        Self { first: 0.0, step: 1.0, count: 1 }
    }
}

/// Velocities of the air at regular places and moments. Between them they change linearly.
#[derive(Clone, Debug, PartialEq)]
pub struct Grid {
    /// The places along x, y and z in m.
    pub axes: [Axis; 3],
    /// The moments in s. Before the first and after the last one, the wind stays as it is there.
    pub times: Axis,
    /// The velocities in m/s in the axes of the world. The places along x follow each other, then
    /// come those of the next y, then those of the next z, and then those of the next moment.
    pub velocities: Arc<[Vec3<f64>]>,
}

impl Default for Grid {
    /// Still air.
    fn default() -> Self {
        let velocities = Arc::new([Vec3::ZERO]);
        Self { axes: [Axis::default(); 3], times: Axis::default(), velocities }
    }
}

impl Grid {
    /// The most velocities that a grid can have. They take 100 MB for a model with 64 bits.
    pub const MOST: usize = 1 << 22;

    /// The axes x, y, z and that of time.
    fn all(&self) -> [Axis; 4] {
        let [x, y, z] = self.axes;
        [x, y, z, self.times]
    }
}

/// Wind on a grid, such as from a file.
#[derive(Clone, Debug, PartialEq)]
pub struct FieldSpec {
    /// Its name, or empty.
    pub name: String,
    /// Where the origin of the grid's own coordinates is in the world.
    pub position: Vec3<f64>,
    /// The velocities are multiplied by this.
    pub factor: f64,
    /// What is outside of the grid: the wind at the nearest place of it if this is set, and
    /// otherwise nothing.
    pub is_extended: bool,
    /// The velocities.
    pub grid: Grid,
}

impl Default for FieldSpec {
    fn default() -> Self {
        Self {
            name: String::new(),
            position: Vec3::ZERO,
            factor: 1.0,
            is_extended: false,
            grid: Grid::default(),
        }
    }
}

/// A wind field in a compiled model. Its lists have the axes x, y, z and time.
#[derive(Clone, Debug, PartialEq)]
pub struct Field<T> {
    /// Where the origin of the grid's own coordinates is in the world.
    pub position: Vec3<T>,
    /// The velocities are multiplied by this.
    pub factor: T,
    /// Whether places outside have the wind of the nearest one inside.
    pub is_extended: bool,
    /// The smallest coordinate along each axis.
    pub first: [T; 4],
    /// One through the distance between two places along each axis.
    pub inverse_step: [T; 4],
    /// How many places there are along each axis.
    pub counts: [usize; 4],
    /// Where the velocities are in [`AirModel::numbers`](super::AirModel::numbers), three numbers
    /// for each, in the order of [`Grid::velocities`].
    pub numbers: Range<usize>,
}

impl FieldSpec {
    pub(super) fn check<T: Real>(&self) -> Result<(), String> {
        let Self { name: _, position, factor, is_extended: _, grid } = self;
        if !fits::<T>(&position.to_array()) || !fits::<T>(&[*factor]) {
            return Err("the position and the factor must be finite".into());
        }
        let mut points = 1_usize;
        for axis in grid.all() {
            let Axis { first, step, count } = axis;
            points = points.saturating_mul(count);
            let end = axis.place(count);
            let has_step = fits::<T>(&[step, step.recip(), end]) && step > 0.0;
            if !fits::<T>(&[first]) || (count > 1 && !has_step) {
                return Err("its places must be finite and have a distance above zero".into());
            }
        }
        if points == 0 || points > Grid::MOST {
            return Err(format!("its grid must have from 1 to {} points", Grid::MOST));
        }
        if grid.velocities.len() != points {
            let count = grid.velocities.len();
            return Err(format!("it has {count} velocities for the {points} points of its grid"));
        }
        // With the factor, so that no product becomes infinite.
        let is_finite = |velocity: &Vec3<f64>| {
            fits::<T>(&velocity.to_array()) && fits::<T>(&(*velocity * *factor).to_array())
        };
        if !grid.velocities.iter().all(is_finite) {
            return Err("its velocities must be finite".into());
        }
        Ok(())
    }

    pub(super) fn compile<T: Real>(&self, plan: &mut Plan<T>) -> Field<T> {
        let axes = self.grid.all();
        let velocities = self.grid.velocities.iter();
        Field {
            position: self.position.cast(),
            factor: T::from_f64(self.factor),
            is_extended: self.is_extended,
            first: axes.map(|axis| T::from_f64(axis.first)),
            inverse_step: axes
                .map(|axis| if axis.count > 1 { T::from_f64(axis.step.recip()) } else { T::ZERO }),
            counts: axes.map(|axis| axis.count),
            numbers: plan
                .store(velocities.flat_map(|velocity| velocity.to_array().map(T::from_f64))),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::air::AirPart;
    use crate::{Element, ModelBuilder};

    fn grid(counts: [usize; 4]) -> Grid {
        let [x, y, z, times] = counts.map(|count| Axis { first: -1.0, step: 0.5, count });
        let count = counts.iter().product();
        let axis = Axis { first: 0.0, step: 1.0, count };
        let velocities = (0..count).map(|number| Vec3::splat(axis.place(number))).collect();
        Grid { axes: [x, y, z], times, velocities }
    }

    #[test]
    fn grids_are_one_list_of_numbers() {
        let mut builder = ModelBuilder::new();
        let first = FieldSpec { grid: grid([2, 1, 3, 1]), ..FieldSpec::default() };
        let second = FieldSpec { grid: grid([1, 1, 1, 4]), ..FieldSpec::default() };
        builder.air.fields = vec![first, second];
        let model = builder.build::<f32>().unwrap();
        let [first, second] = &model.air().fields[..] else { panic!("both are there") };
        assert_eq!((first.numbers.clone(), second.numbers.clone()), (0..18, 18..30));
        assert_eq!(first.inverse_step, [2.0, 0.0, 2.0, 0.0]);
        assert_eq!(model.air().numbers[3..7], [1.0, 1.0, 1.0, 2.0]);
        assert!(!model.air().is_uniform() && model.air().start.is_empty());
    }

    #[test]
    fn impossible_grids_are_refused() {
        let good = FieldSpec { grid: grid([2, 2, 1, 2]), ..FieldSpec::default() };
        let refused = |change: fn(&mut FieldSpec), text: &str| {
            let mut field = good.clone();
            change(&mut field);
            let mut builder = ModelBuilder::new();
            builder.air.fields = vec![good.clone(), field];
            let problem = builder.build::<f64>().unwrap_err();
            assert_eq!(problem.element(), Element::Air(AirPart::Field(1)));
            assert!(problem.to_string().contains(text), "{problem}");
        };
        refused(|field| field.position.x = f64::NAN, "the position");
        refused(|field| field.factor = f64::INFINITY, "the factor");
        refused(|field| field.grid.axes[0].step = 0.0, "a distance above zero");
        refused(|field| field.grid.axes[1].step = -1.0, "a distance above zero");
        refused(|field| field.grid.times.first = f64::NAN, "must be finite");
        refused(|field| field.grid.axes[2].count = 0, "from 1 to");
        refused(|field| field.grid.axes[2].count = usize::MAX, "from 1 to");
        refused(|field| field.grid.axes[2].count = 2, "8 velocities for the 16 points");
        refused(|field| field.grid.velocities = Arc::new([Vec3::splat(f64::NAN); 8]), "finite");
        refused(|field| field.factor = 1e308, "its velocities must be finite");
    }
}
