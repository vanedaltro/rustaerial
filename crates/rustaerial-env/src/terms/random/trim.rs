//! Episodes that begin in a steady flight.

use std::collections::BTreeMap;
use std::ops::Range;
use std::thread;

use rustaerial_analysis::request::{AxisRequest, Kind, Prefer, SweepRequest, TrimRequest, Wanted};
use rustaerial_analysis::sweep::Axis;
use rustaerial_analysis::{Evaluator, Found};
use rustaerial_math::Real;
use rustaerial_model::{Joint, JointKind, Model, RotorState, State};
use rustaerial_sim::multirotor::Vehicle;

use super::start::{choose, heading, turn};
use crate::registry::{Entry, Randomise};
use crate::settings::Value;
use crate::{Distribution, Draw, EnvError, Settings, Setup};

/// The name of the term. The setup prepares what it needs.
pub(crate) const START_TRIM: &str = "start_trim";

/// The most steady flights. Each keeps the numbers of its vehicles.
const MOST_FLIGHTS: usize = 1000;

pub(super) fn list<T: Real>() -> Vec<Entry<T, dyn Randomise<T>>> {
    vec![Entry {
        name: START_TRIM,
        summary: "Each vehicle begins in a steady flight, such as a cruise, with the control values \
                  for it. They are found once, when the environments are made",
        make: |settings, setup| Ok(Box::new(StartTrim::new(settings, setup)?)),
    }]
}

/// Numbers of a state that steady flights change: which ones, and their values in each flight, one
/// flight after the other.
#[derive(Debug)]
struct Part<V> {
    places: Vec<usize>,
    values: Vec<V>,
}

impl<V: Copy + PartialEq> Part<V> {
    /// Those that are not as at the start in any flight, and those that count anyway.
    fn new<T: Real>(
        start: &State<T>,
        flights: &[State<T>],
        of: impl Fn(&State<T>) -> &[V],
        counts: impl Fn(usize) -> Option<bool>,
    ) -> Self {
        let changes = |place: &usize| {
            counts(*place).unwrap_or_else(|| {
                flights.iter().any(|flight| of(flight)[*place] != of(start)[*place])
            })
        };
        let places: Vec<usize> = (0..of(start).len()).filter(changes).collect();
        let values = flights.iter().flat_map(|flight| places.iter().map(|at| of(flight)[*at]));
        Self { values: values.collect(), places }
    }

    fn copy(&self, flight: usize, to: &mut [V]) {
        let values = &self.values[flight * self.places.len()..];
        for (&place, value) in self.places.iter().zip(values) {
            to[place] = *value;
        }
    }
}

/// The places in a state that belong to one vehicle.
#[derive(Default)]
struct Own {
    positions: Vec<Range<usize>>,
    velocities: Vec<Range<usize>>,
    activations: Vec<Range<usize>>,
    rotors: Vec<usize>,
    controls: Vec<usize>,
    properties: Vec<Range<usize>>,
}

impl Own {
    fn new<T: Real>(model: &Model<T>, vehicle: &Vehicle) -> Self {
        let bodies = || model.bodies()[vehicle.bodies.clone()].iter();
        let is_own = |body: usize| vehicle.bodies.contains(&body);
        let positions = |joint: &Joint<T>| {
            let count = match joint.kind {
                JointKind::Free => 7,
                JointKind::Ball => 4,
                JointKind::Hinge | JointKind::Slide => 1,
            };
            joint.position..joint.position + count
        };
        let aircraft = model.aircraft().iter().filter(|aircraft| is_own(aircraft.body));
        let controllers = model.controllers().iter().filter(|own| is_own(own.body));
        Self {
            positions: bodies()
                .flat_map(|body| &model.joints()[body.joints.clone()])
                .map(positions)
                .collect(),
            velocities: bodies().map(|body| body.velocities.clone()).collect(),
            activations: vehicle
                .actuators
                .iter()
                .map(|actuator| model.actuators()[*actuator].activations.clone())
                .collect(),
            rotors: vehicle.rotors.clone(),
            controls: vehicle.controls.clone(),
            properties: aircraft
                .map(|aircraft| aircraft.numbers.clone())
                .chain(controllers.map(|controller| controller.numbers.clone()))
                .collect(),
        }
    }
}

/// The steady flights of one vehicle.
#[derive(Debug)]
struct Flights<T> {
    positions: Part<T>,
    velocities: Part<T>,
    activations: Part<T>,
    rotors: Part<RotorState<T>>,
    controls: Part<T>,
    properties: Part<T>,
}

impl<T: Real> Flights<T> {
    /// `has_height` says whether the height is that of the flight too. What belongs to one of the
    /// `others` stays as it is, since a trim also lets their actuators come to rest.
    fn new(
        vehicle: &Vehicle,
        others: &[Own],
        start: &State<T>,
        flights: &[State<T>],
        has_height: bool,
    ) -> Self {
        let not_in = |ranges: fn(&Own) -> &[Range<usize>], at: usize| {
            let is_others = others.iter().flat_map(ranges).any(|range| range.contains(&at));
            is_others.then_some(false)
        };
        let not_among = |places: fn(&Own) -> &[usize], at: usize| {
            others.iter().flat_map(places).any(|place| *place == at).then_some(false)
        };
        let place = vehicle.positions;
        let within = |range: Range<usize>, at: usize| range.contains(&at).then_some(true);
        // Where it is in the world is a matter of other terms.
        let of_positions = |at: usize| match at.checked_sub(place) {
            Some(0 | 1) => Some(false),
            Some(2) => Some(has_height),
            _ => within(place + 3..place + 7, at).or_else(|| not_in(|own| &own.positions, at)),
        };
        let of_velocities = |at| {
            within(vehicle.velocities..vehicle.velocities + 6, at)
                .or_else(|| not_in(|own| &own.velocities, at))
        };
        let of_activations = |at| not_in(|own| &own.activations, at);
        let of_properties = |at| not_in(|own| &own.properties, at);
        Self {
            positions: Part::new(start, flights, |state| &state.positions, of_positions),
            velocities: Part::new(start, flights, |state| &state.velocities, of_velocities),
            activations: Part::new(start, flights, |state| &state.activations, of_activations),
            rotors: Part::new(
                start,
                flights,
                |state| &state.rotors,
                |at| not_among(|own| &own.rotors, at),
            ),
            controls: Part::new(
                start,
                flights,
                |state| &state.controls,
                |at| not_among(|own| &own.controls, at),
            ),
            properties: Part::new(start, flights, |state| &state.properties, of_properties),
        }
    }
}

/// Puts each vehicle into one of its steady flights, all equally likely.
struct StartTrim<T> {
    /// For each vehicle.
    vehicles: Vec<Flights<T>>,
    /// How many each has.
    count: usize,
    heading: Distribution,
}

impl<T: Real> StartTrim<T> {
    fn new(settings: &mut Settings, setup: &Setup<T>) -> Result<Self, EnvError> {
        let kinds = ["flight", "glide"];
        let kind = [Kind::Flight, Kind::Glide][settings.choice("kind", Some("flight"), &kinds)?];
        let better = ["nearest", "power"];
        let prefer = [Prefer::Nearest, Prefer::Power]
            [settings.choice("prefer", Some("nearest"), &better)?];
        let points = settings.whole("points", 5, [2, 1000])? as usize;
        let given = limits(settings, "numbers")?;
        let found = limits(settings, "find")?;
        let half = 2.0 * std::f64::consts::PI;
        let heading = Distribution::read(settings, "heading", 0.0, [-half, half])?;

        let mut axes = Vec::new();
        let mut numbers = BTreeMap::new();
        for (name, [low, high]) in given {
            if low == high {
                numbers.insert(name, Wanted::Given(low));
            } else {
                let values = Axis::even(&name, low, high, points).values;
                axes.push(AxisRequest { name, values });
            }
        }
        for (name, [low, high]) in found {
            let is_twice = axes.iter().any(|axis| axis.name == name);
            if is_twice || numbers.insert(name.clone(), Wanted::Between(low, high)).is_some() {
                let problem = format!("'{name}' is in 'numbers' and in 'find'");
                return Err(settings.error(problem));
            }
        }
        let count = axes.iter().try_fold(1_usize, |count, _| count.checked_mul(points));
        let count = count.filter(|count| *count <= MOST_FLIGHTS).ok_or_else(|| {
            settings.error(format!(
                "{points} values for each of {} ranges are more than {MOST_FLIGHTS} flights; take \
                 fewer 'points'",
                axes.len()
            ))
        })?;
        let is_height = |name: &String| name == "height";
        let has_height =
            numbers.keys().any(is_height) || axes.iter().any(|axis| is_height(&axis.name));

        let Some(evaluator) = &setup.trims else {
            return Err(settings.error("works only in a task"));
        };
        let start = State::new(evaluator.model());
        let start_here = State::new(&setup.model);
        let mut vehicles = Vec::new();
        for (number, vehicle) in setup.vehicles.iter().enumerate() {
            let wrong =
                |problem: String| settings.error(format!("vehicle '{}': {problem}", vehicle.name));
            let trim = TrimRequest {
                kind,
                prefer,
                vehicle: vehicle.name.clone(),
                numbers: numbers.clone(),
                speed_of: None,
            };
            let flights = solve(trim, &axes, evaluator, &start).map_err(wrong)?;
            let flights = flights.iter().map(|found| found.state_for(&setup.model));
            let flights = flights.collect::<Result<Vec<_>, _>>();
            let flights = flights.map_err(|error| wrong(error.to_string()))?;
            let others = setup.vehicles.iter().enumerate().filter(|(other, _)| *other != number);
            let others: Vec<_> = others.map(|(_, other)| Own::new(&setup.model, other)).collect();
            vehicles.push(Flights::new(vehicle, &others, &start_here, &flights, has_height));
        }
        Ok(Self { vehicles, count, heading })
    }
}

/// A table of numbers by name, each with its lowest and highest value.
fn limits(settings: &mut Settings, name: &str) -> Result<Vec<(String, [f64; 2])>, EnvError> {
    let value = settings.value(name, Some(Value::Table(BTreeMap::new())))?;
    let of = |value: &Value| {
        let limits = match value {
            Value::Number(number) => [*number; 2],
            Value::List(list) => match list[..] {
                [Value::Number(low), Value::Number(high)] => [low, high],
                _ => return None,
            },
            _ => return None,
        };
        (limits[0] <= limits[1] && limits.iter().all(|limit| limit.is_finite())).then_some(limits)
    };
    let read = match &value {
        Value::Table(table) => {
            table.iter().map(|(name, value)| Some((name.clone(), of(value)?))).collect()
        }
        _ => None,
    };
    read.ok_or_else(|| {
        let wanted = "a table such as { speed = 12, \"climb angle\" = [-0.1, 0.1] }";
        settings.wrong(name, wanted, &value, None)
    })
}

/// Finds all flights, which must be steady.
fn solve(
    trim: TrimRequest,
    axes: &[AxisRequest],
    evaluator: &Evaluator<f64>,
    start: &State<f64>,
) -> Result<Vec<Found>, String> {
    if axes.is_empty() {
        let found = trim.trim(evaluator, start).and_then(|trim| {
            rustaerial_analysis::Trimmer::with_evaluator(evaluator.clone(), &trim)?.find(start)
        });
        let found = found.map_err(|error| error.to_string())?;
        return if found.is_steady() { Ok(vec![found]) } else { Err(found.to_string()) };
    }
    // An axis takes the place of a number under any of its names. Here both were asked for.
    let mut first = trim.clone();
    for AxisRequest { name, values } in axes {
        first.numbers.extend(values.first().map(|value| (name.clone(), Wanted::Given(*value))));
    }
    first.trim(evaluator, start).map_err(|error| error.to_string())?;
    let threads = thread::available_parallelism().map_or(1, usize::from);
    let sweep = SweepRequest { trim, axes: axes.to_vec() };
    let map = sweep.run(evaluator, threads, start).map_err(|error| error.to_string())?;
    let steady = map.points().iter().map(|point| {
        if point.found.is_steady() {
            return Ok(point.found.clone());
        }
        let at = axes.iter().zip(&point.values);
        let at: Vec<_> = at.map(|(axis, value)| format!("{} {value}", axis.name)).collect();
        Err(format!("with {}: {}", at.join(" and "), point.found))
    });
    steady.collect()
}

impl<T: Real> Randomise<T> for StartTrim<T> {
    fn start(&self, setup: &Setup<T>, draw: &Draw, state: &mut State<T>) {
        for (agent, (vehicle, flights)) in setup.vehicles.iter().zip(&self.vehicles).enumerate() {
            let mut draw = draw.for_vehicle(agent);
            let flight = choose(&mut draw, self.count);
            flights.positions.copy(flight, &mut state.positions);
            flights.velocities.copy(flight, &mut state.velocities);
            flights.activations.copy(flight, &mut state.activations);
            flights.rotors.copy(flight, &mut state.rotors);
            flights.controls.copy(flight, &mut state.controls);
            flights.properties.copy(flight, &mut state.properties);
            let about = heading(self.heading.draw(&mut draw));
            turn(vehicle, state, about);
            let velocity = about.rotate(vehicle.velocity(state)).to_array();
            state.velocities[vehicle.velocities..][..3].copy_from_slice(&velocity);
        }
    }

    fn sets_controls(&self) -> bool {
        true
    }
}
