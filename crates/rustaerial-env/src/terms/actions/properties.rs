use rustaerial_math::Real;
use rustaerial_model::aircraft::{Properties, Source, View as Seen};
use rustaerial_model::{Range, State};

use super::share;
use crate::registry::Action;
use crate::settings::suggestion;
use crate::{EnvError, Field, Settings, Setup, Value, View};

/// Sets named numbers of an aircraft. What the control system writes at the end of a step, this
/// overwrites before the next one. So it can give commands as a pilot does, and with the switch
/// of a channel in `off` it takes the place of the channel, while all others go on.
pub(super) struct PropertyCommands<T> {
    fields: Vec<Field>,
    /// What -1 and 1 mean for each number, in the unit of the state.
    ranges: Vec<Range<T>>,
    /// For each vehicle the places of these numbers, and then of what is off.
    places: Vec<Vec<usize>>,
    start: Vec<T>,
}

impl<T: Real> PropertyCommands<T> {
    pub fn new(settings: &mut Settings, setup: &Setup<T>) -> Result<Self, EnvError> {
        let names = texts(settings, "names", None)?;
        if names.is_empty() {
            return Err(settings.error("'names' is empty, so the action would do nothing"));
        }
        let off = texts(settings, "off", Some(Vec::new()))?;
        let low = numbers(settings, "low", names.len(), -1.0)?;
        let high = numbers(settings, "high", names.len(), 1.0)?;
        if let Some(wrong) = (0..names.len()).find(|&at| low[at] >= high[at]) {
            let problem = format!("'low' of '{}' must be below its 'high'", names[wrong]);
            return Err(settings.error(problem));
        }
        let (mut places, mut ranges, mut start) = (Vec::new(), Vec::new(), Vec::new());
        for vehicle in &setup.vehicles {
            let mut aircraft = setup.model.aircraft().iter().zip(&setup.aircraft);
            let own = aircraft.find(|(aircraft, _)| vehicle.bodies.contains(&aircraft.body));
            let Some((aircraft, known)) = own else {
                let problem =
                    format!("vehicle '{}' is no aircraft with named values", vehicle.name);
                return Err(settings.error(problem));
            };
            let mut found = Vec::new();
            for name in names.iter().chain(&off) {
                let (place, view) = look_up(settings, known, name)?;
                found.push((aircraft.stored + place, view));
            }
            if places.is_empty() {
                let limits = low.iter().zip(&high).zip(&found);
                for ((low, high), (place, view)) in limits {
                    let ends = [view.back(*low), view.back(*high)].map(T::from_f64);
                    let range = Range { lower: ends[0], upper: ends[1] };
                    let now = setup.model.property_start()[*place];
                    let part = (now - range.lower) / (range.upper - range.lower) * T::TWO - T::ONE;
                    let part = part.select_less(-T::ONE, -T::ONE, part);
                    start.push(T::ONE.select_less(part, T::ONE, part));
                    ranges.push(range);
                }
            }
            places.push(found.iter().map(|(place, _)| *place).collect());
        }
        let fields = names.iter().map(|name| Field::new(name, "1").within([-1.0, 1.0])).collect();
        Ok(Self { fields, ranges, places, start })
    }
}

/// The place of a number that can be set.
fn look_up(settings: &Settings, known: &Properties, name: &str) -> Result<(usize, Seen), EnvError> {
    let view = known.look_up(name, &[]).or_else(|| known.find_si(name));
    match view.map(|view| (view.source, view)) {
        Some((Source::Stored(place), view)) if !view.takes_size => Ok((place, view)),
        Some(_) => Err(settings.error(format!("'{name}' is computed, so nothing can set it"))),
        None => {
            let names: Vec<&str> = known.all_names().collect();
            let hint = suggestion(name, &names);
            Err(settings.error(format!("the aircraft has no value '{name}'{hint}")))
        }
    }
}

fn texts(
    settings: &mut Settings,
    name: &str,
    default: Option<Vec<Value>>,
) -> Result<Vec<String>, EnvError> {
    let value = settings.value(name, default.map(Value::List))?;
    let texts = match &value {
        Value::List(list) => list
            .iter()
            .map(|value| match value {
                Value::Text(text) => Some(text.clone()),
                _ => None,
            })
            .collect(),
        _ => None,
    };
    texts.ok_or_else(|| settings.error(format!("'{name}' must be a list of names")))
}

/// One number for each name, or one for all.
fn numbers(
    settings: &mut Settings,
    name: &str,
    count: usize,
    default: f64,
) -> Result<Vec<f64>, EnvError> {
    let value = settings.value(name, Some(Value::Number(default)))?;
    let number = |value: &Value| match value {
        Value::Number(number) if number.is_finite() => Some(*number),
        _ => None,
    };
    let numbers: Option<Vec<f64>> = match &value {
        Value::List(list) => list.iter().map(number).collect(),
        single => number(single).map(|number| vec![number; count]),
    };
    numbers.filter(|numbers| numbers.len() == count).ok_or_else(|| {
        settings.error(format!("'{name}' must be a number, or a list with one for each name"))
    })
}

impl<T: Real> Action<T> for PropertyCommands<T> {
    fn fields(&self) -> Vec<Field> {
        self.fields.clone()
    }

    fn properties(&self, agent: usize) -> &[usize] {
        &self.places[agent]
    }

    fn start(&self, action: &mut [T]) {
        action.copy_from_slice(&self.start);
    }

    fn start_from(&self, _: &Setup<T>, agent: usize, state: &State<T>, action: &mut [T]) {
        for ((action, &place), range) in
            action.iter_mut().zip(&self.places[agent]).zip(&self.ranges)
        {
            *action = share(range, state.properties[place]);
        }
    }

    fn control(&self, view: &View<'_, T>, _: &mut [T], controls: &mut [T]) {
        let (actuators, values) = controls.split_at_mut(view.vehicle().controls.len());
        for (control, &place) in actuators.iter_mut().zip(&view.vehicle().controls) {
            *control = view.state.controls[place];
        }
        let (set, off) = values.split_at_mut(self.ranges.len());
        for ((value, action), range) in set.iter_mut().zip(view.action()).zip(&self.ranges) {
            let share = (*action + T::ONE) * T::HALF;
            *value = range.lower + (range.upper - range.lower) * share;
        }
        off.fill(T::ZERO);
    }
}
