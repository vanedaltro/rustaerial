//! Requests for sweeps.

use rustaerial_model::State;
use serde::{Deserialize, Serialize};

use super::{TrimRequest, Vehicle, Wanted, flight_name};
use crate::sweep::{Axis, Map, Sweep};
use crate::{Evaluator, Flight, TrimError};

/// The same flight for many values of some of its numbers.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct SweepRequest {
    /// What all points have in common. A number that an axis has too, under any of its names, does
    /// not count.
    pub trim: TrimRequest,
    /// What changes. The last one changes fastest.
    pub axes: Vec<AxisRequest>,
}

/// A number of a [`TrimRequest`] with its values.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AxisRequest {
    /// Its [name](super).
    pub name: String,
    /// Its values, in an order in which neighbours are near to each other. The search begins with
    /// the first, which should be an easy one.
    pub values: Vec<f64>,
}

impl SweepRequest {
    /// The grid, to ask it for its size.
    ///
    /// # Errors
    ///
    /// See [`Sweep::new`]. Also when two axes have the same name, or there is none.
    pub fn sweep(&self) -> Result<Sweep, TrimError> {
        // One number can be written in several ways.
        let plain =
            |name: &str| flight_name(name).map_or(name, |place| Flight::NAMES[place]).to_owned();
        let axes: Vec<_> = self
            .axes
            .iter()
            .map(|axis| Axis::new(&plain(&axis.name), axis.values.clone()))
            .collect();
        if axes.is_empty() {
            return Err(TrimError::new("a sweep needs at least one number that changes"));
        }
        for (number, axis) in axes.iter().enumerate() {
            if axes[..number].iter().any(|other| other.name == axis.name) {
                return Err(TrimError::new(format!("a sweep has '{}' twice", axis.name)));
            }
        }
        Sweep::new(axes)
    }

    /// Solves all points: see [`Sweep::run`].
    ///
    /// # Errors
    ///
    /// As [`sweep`](Self::sweep), [`Sweep::run`] and [`TrimRequest::trim`].
    pub fn run(
        &self,
        evaluator: &Evaluator<f64>,
        threads: usize,
        start: &State<f64>,
    ) -> Result<Map, TrimError> {
        let sweep = self.sweep()?;
        let mut common = self.trim.clone();
        let vehicle = Vehicle::named(evaluator, &common.vehicle)?;
        vehicle.check_names(common.kind, common.numbers.keys())?;
        // An axis whose name does not exist is an error of its first point.
        let meaning = |name: &str| vehicle.meaning(common.kind, name).ok();
        let axes: Vec<_> = self.axes.iter().filter_map(|axis| meaning(&axis.name)).collect();
        let kept = |name: &String| {
            let own = meaning(name);
            !own.is_some_and(|own| axes.iter().any(|axis| axis.meets(&own)))
        };
        let numbers = self.trim.numbers.iter().filter(|(name, _)| kept(name));
        common.numbers = numbers.map(|(name, wanted)| (name.clone(), *wanted)).collect();
        sweep.run(evaluator, threads, start, |values| {
            let mut point = common.clone();
            for (axis, value) in self.axes.iter().zip(values) {
                point.numbers.insert(axis.name.clone(), Wanted::Given(*value));
            }
            point.trim(evaluator, start)
        })
    }
}
