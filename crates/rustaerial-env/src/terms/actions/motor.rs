use rustaerial_math::Real;
use rustaerial_model::{Range, State};

use super::share;
use crate::registry::Action;
use crate::{EnvError, Field, Settings, Setup, View};

pub(super) struct Motor<T> {
    names: Vec<String>,
    /// For each actuator of each vehicle, one vehicle after the other.
    ranges: Vec<Range<T>>,
    start: T,
}

impl<T: Real> Motor<T> {
    pub fn new(settings: &mut Settings, setup: &Setup<T>) -> Result<Self, EnvError> {
        let start = T::from_f64(settings.within("start", 0.0, [-1.0, 1.0])?);
        let model = &setup.model;
        let size = setup.vehicles[0].actuators.len();
        let mut ranges = Vec::new();
        for vehicle in &setup.vehicles {
            let (name, found) = (&vehicle.name, vehicle.actuators.len());
            if found == 0 {
                return Err(settings.error(format!("vehicle '{name}' has no actuators")));
            }
            if found != size {
                let first = &setup.vehicles[0].name;
                return Err(settings.error(format!(
                    "vehicle '{name}' has {found} actuators and '{first}' has {size}; all \
                     vehicles of a task need the same number"
                )));
            }
            for &actuator in &vehicle.actuators {
                ranges.push(model.actuators()[actuator].control_range.ok_or_else(|| {
                    settings.error(format!(
                        "actuator '{}' has no limits, so nothing says what 1 means; give it a \
                         ctrlrange",
                        model.actuator_name(actuator)
                    ))
                })?);
            }
        }
        let name = |&actuator: &usize| match model.actuator_name(actuator) {
            "" => format!("@{actuator}"),
            name => name.to_owned(),
        };
        let names = setup.vehicles[0].actuators.iter().map(name).collect();
        Ok(Self { names, ranges, start })
    }
}

impl<T: Real> Action<T> for Motor<T> {
    fn fields(&self) -> Vec<Field> {
        self.names.iter().map(|name| Field::new(name, "1").within([-1.0, 1.0])).collect()
    }

    fn start(&self, action: &mut [T]) {
        action.fill(self.start);
    }

    fn start_from(&self, setup: &Setup<T>, agent: usize, state: &State<T>, action: &mut [T]) {
        let controls = &setup.vehicles[agent].controls;
        let ranges = &self.ranges[agent * controls.len()..];
        for ((action, &place), range) in action.iter_mut().zip(controls).zip(ranges) {
            *action = share(range, state.controls[place]);
        }
    }

    fn control(&self, view: &View<'_, T>, _: &mut [T], controls: &mut [T]) {
        let ranges = &self.ranges[view.agent * controls.len()..];
        for ((control, action), range) in controls.iter_mut().zip(view.action()).zip(ranges) {
            let share = (*action + T::ONE) * T::HALF;
            *control = range.lower + (range.upper - range.lower) * share;
        }
    }
}
