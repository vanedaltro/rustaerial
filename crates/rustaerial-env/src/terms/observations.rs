use std::ops::Range;

use rustaerial_math::Real;

use super::{Axes, Subject, What, write};
use crate::registry::{Entry, Observe};
use crate::{EnvError, Field, Settings, Setup, View};

pub(crate) fn list<T: Real>() -> Vec<Entry<T, dyn Observe<T>>> {
    vec![
        Entry {
            name: "target_offset",
            summary: "From the vehicle, or from another `body`, to the commanded position",
            make: |settings, setup| {
                let target = setup.position_command(settings, "target")?;
                let subject = Subject::read(settings, setup)?;
                Ok(Box::new(TargetOffset { target, subject, axes: Axes::read(settings)? }))
            },
        },
        Entry {
            name: "targets_ahead",
            summary: "From the vehicle to where the commanded position will be",
            make: |settings, setup| Ok(Box::new(TargetsAhead::new(settings, setup)?)),
        },
        Entry {
            name: "gates",
            summary: "For the next two gates: from the vehicle to the middle, and the direction \
                      in which to fly through",
            make: |settings, setup| Ok(Box::new(Gates::new(settings, setup)?)),
        },
        Entry {
            name: "position",
            summary: "Where the vehicle is in the world",
            make: |_, _| Ok(Box::new(Position)),
        },
        Entry {
            name: "attitude",
            summary: "The body axes x, y and z in world axes, which have no jumps as angles do",
            make: |_, _| Ok(Box::new(Attitude)),
        },
        Entry {
            name: "velocity",
            summary: "The velocity of the vehicle",
            make: |settings, _| Ok(Box::new(Velocity(Axes::read(settings)?))),
        },
        Entry {
            name: "velocity_offset",
            summary: "The commanded velocity without that of the vehicle",
            make: |settings, setup| {
                let target = setup.velocity_command(settings)?;
                Ok(Box::new(VelocityOffset { target, axes: Axes::read(settings)? }))
            },
        },
        Entry {
            name: "turn_rate",
            summary: "How fast the vehicle turns, in body axes",
            make: |_, _| Ok(Box::new(TurnRate)),
        },
        Entry {
            name: "last_action",
            summary: "The action that led here",
            make: |_, setup| Ok(Box::new(LastAction(setup.action_size))),
        },
        Entry {
            name: "touching",
            summary: "1 if the vehicle touched something during the last action, else 0",
            make: |settings, _| Ok(Box::new(Touching(What::read(settings)?))),
        },
        Entry {
            name: "others",
            summary: "For each other vehicle: from this one to it, and its velocity without the \
                      own",
            make: |settings, setup| Ok(Box::new(Others::new(settings, setup)?)),
        },
        Entry {
            name: "nearest",
            summary: "The same as `others`, but only for the `count` nearest vehicles, the \
                      nearest first",
            make: |settings, setup| Ok(Box::new(Nearest::new(settings, setup)?)),
        },
        Entry {
            name: "sensor",
            summary: "The reading of the sensor of the model with the name `sensor`, with all \
                      its errors",
            make: |settings, setup| {
                let sensors = setup.sensors(settings, "sensor")?;
                let infos = sensors.iter().map(|&sensor| &setup.model.sensors()[sensor]);
                let mut sizes = infos.map(|sensor| (sensor.kind, sensor.values.len()));
                let first = sizes.next();
                if sizes.any(|other| Some(other) != first) {
                    return Err(settings.error("the vehicles have different sensors of this name"));
                }
                let fields = sensor_fields(&setup.model.sensors()[sensors[0]]);
                Ok(Box::new(Sensor { sensors, fields }))
            },
        },
        Entry {
            name: "rotor_health",
            summary: "How much of its thrust each rotor has left, from 0 to 1. Real vehicles do \
                      not know this",
            make: |settings, setup| {
                let count = setup.vehicles[0].rotors.len();
                if setup.vehicles.iter().any(|vehicle| vehicle.rotors.len() != count) {
                    return Err(settings.error("the vehicles have different numbers of rotors"));
                }
                Ok(Box::new(RotorHealth(count)))
            },
        },
    ]
}

struct TargetOffset {
    target: Range<usize>,
    subject: Subject,
    axes: Axes,
}

impl<T: Real> Observe<T> for TargetOffset {
    fn fields(&self) -> Vec<Field> {
        Field::vector("m")
    }

    fn observe(&self, view: &View<'_, T>, values: &mut [T]) {
        let offset = view.command_vector(&self.target) - self.subject.position(view);
        write(self.axes.turned(view, offset), values);
    }
}

struct TargetsAhead {
    /// All of them, three numbers for each.
    points: Range<usize>,
    axes: Axes,
}

impl TargetsAhead {
    fn new<T: Real>(settings: &mut Settings, setup: &Setup<T>) -> Result<Self, EnvError> {
        let what = "says where it will be";
        let points = setup.command(settings, "target", what, "trajectory", |command| {
            let first =
                command.vector("", "1").filter(|_| command.column("direction_x").is_none())?;
            let is_there = |at: &usize| command.vector("", &at.to_string()).is_some();
            let count = (1..=command.fields.len()).take_while(is_there).count();
            Some(first.start..first.start + 3 * count)
        })?;
        Ok(Self { points, axes: Axes::read(settings)? })
    }
}

/// `x1` to `z1` for the first, and so on.
fn numbered(count: usize, unit: &str) -> impl Iterator<Item = Field> {
    (1..=count).flat_map(move |number| {
        ["x", "y", "z"].map(|axis| Field::new(&format!("{axis}{number}"), unit))
    })
}

impl<T: Real> Observe<T> for TargetsAhead {
    fn fields(&self) -> Vec<Field> {
        numbered(self.points.len() / 3, "m").collect()
    }

    fn observe(&self, view: &View<'_, T>, values: &mut [T]) {
        for (start, values) in self.points.clone().step_by(3).zip(values.chunks_mut(3)) {
            let offset = view.command_vector(&(start..start + 3)) - view.position();
            write(self.axes.turned(view, offset), values);
        }
    }
}

struct Gates {
    /// The middle and the direction of each.
    gates: Vec<[Range<usize>; 2]>,
    axes: Axes,
}

impl Gates {
    fn new<T: Real>(settings: &mut Settings, setup: &Setup<T>) -> Result<Self, EnvError> {
        let gates = setup.command(settings, "target", "has gates", "gates", |command| {
            let gate = |after: &str| {
                Some([command.vector("", after)?, command.vector("direction_", after)?])
            };
            Some(vec![gate("")?, gate("1")?])
        })?;
        Ok(Self { gates, axes: Axes::read(settings)? })
    }
}

impl<T: Real> Observe<T> for Gates {
    fn fields(&self) -> Vec<Field> {
        let gate = |number: usize| {
            let field = |before: &'static str, unit: &'static str| {
                ["x", "y", "z"]
                    .map(|axis| Field::new(&format!("{before}{axis}{}", number + 1), unit))
            };
            field("", "m").into_iter().chain(field("direction_", "1"))
        };
        (0..self.gates.len()).flat_map(gate).collect()
    }

    fn observe(&self, view: &View<'_, T>, values: &mut [T]) {
        for ([center, direction], values) in self.gates.iter().zip(values.chunks_mut(6)) {
            let offset = view.command_vector(center) - view.position();
            write(self.axes.turned(view, offset), &mut values[..3]);
            write(self.axes.turned(view, view.command_vector(direction)), &mut values[3..]);
        }
    }
}

struct Position;

impl<T: Real> Observe<T> for Position {
    fn fields(&self) -> Vec<Field> {
        Field::vector("m")
    }

    fn observe(&self, view: &View<'_, T>, values: &mut [T]) {
        write(view.position(), values);
    }
}

struct Attitude;

impl<T: Real> Observe<T> for Attitude {
    fn fields(&self) -> Vec<Field> {
        let axis = |body| ["x", "y", "z"].map(|world| Field::new(&format!("{body}_{world}"), "1"));
        ["x", "y", "z"].into_iter().flat_map(axis).collect()
    }

    fn observe(&self, view: &View<'_, T>, values: &mut [T]) {
        // The columns of the matrix are the axes of the body.
        let axes = view.attitude().to_matrix().transpose();
        for (axis, values) in [axes.x, axes.y, axes.z].into_iter().zip(values.chunks_mut(3)) {
            write(axis, values);
        }
    }
}

struct Velocity(Axes);

impl<T: Real> Observe<T> for Velocity {
    fn fields(&self) -> Vec<Field> {
        Field::vector("m/s")
    }

    fn observe(&self, view: &View<'_, T>, values: &mut [T]) {
        write(self.0.turned(view, view.velocity()), values);
    }
}

struct VelocityOffset {
    target: Range<usize>,
    axes: Axes,
}

impl<T: Real> Observe<T> for VelocityOffset {
    fn fields(&self) -> Vec<Field> {
        Field::vector("m/s")
    }

    fn observe(&self, view: &View<'_, T>, values: &mut [T]) {
        let offset = view.command_vector(&self.target) - view.velocity();
        write(self.axes.turned(view, offset), values);
    }
}

struct TurnRate;

impl<T: Real> Observe<T> for TurnRate {
    fn fields(&self) -> Vec<Field> {
        Field::vector("rad/s")
    }

    fn observe(&self, view: &View<'_, T>, values: &mut [T]) {
        write(view.turn_rate(), values);
    }
}

struct LastAction(usize);

impl<T: Real> Observe<T> for LastAction {
    fn fields(&self) -> Vec<Field> {
        (0..self.0).map(|number| Field::new(&number.to_string(), "1")).collect()
    }

    fn observe(&self, view: &View<'_, T>, values: &mut [T]) {
        values.copy_from_slice(view.action());
    }
}

struct Touching(What);

impl<T: Real> Observe<T> for Touching {
    fn fields(&self) -> Vec<Field> {
        vec![Field::new("", "1")]
    }

    fn observe(&self, view: &View<'_, T>, values: &mut [T]) {
        values[0] = if self.0.is_touched(&view.touch()) { T::ONE } else { T::ZERO };
    }
}

struct Others {
    others: usize,
    axes: Axes,
}

impl Others {
    fn new<T: Real>(settings: &mut Settings, setup: &Setup<T>) -> Result<Self, EnvError> {
        let others = setup.vehicles.len() - 1;
        if others == 0 {
            return Err(settings.error("there is only one vehicle"));
        }
        Ok(Self { others, axes: Axes::read(settings)? })
    }
}

impl<T: Real> Observe<T> for Others {
    fn fields(&self) -> Vec<Field> {
        seen_of_others(self.others)
    }

    fn observe(&self, view: &View<'_, T>, values: &mut [T]) {
        let others = (0..=self.others).filter(|&agent| agent != view.agent);
        for (agent, values) in others.zip(values.chunks_mut(6)) {
            see_other(view, agent, self.axes, values);
        }
    }
}

/// The numbers for so many other vehicles.
fn seen_of_others(count: usize) -> Vec<Field> {
    let other = |number: usize| {
        let named = |before: &str, unit: &str| {
            ["x", "y", "z"].map(|axis| Field::new(&format!("{before}{axis}{}", number + 1), unit))
        };
        named("", "m").into_iter().chain(named("velocity_", "m/s"))
    };
    (0..count).flat_map(other).collect()
}

fn see_other<T: Real>(view: &View<'_, T>, agent: usize, axes: Axes, values: &mut [T]) {
    let other = view.of(agent);
    write(axes.turned(view, other.position() - view.position()), &mut values[..3]);
    write(axes.turned(view, other.velocity() - view.velocity()), &mut values[3..]);
}

struct Nearest {
    count: usize,
    axes: Axes,
}

impl Nearest {
    fn new<T: Real>(settings: &mut Settings, setup: &Setup<T>) -> Result<Self, EnvError> {
        let most = u32::try_from(setup.vehicles.len() - 1).unwrap_or(u32::MAX);
        if most == 0 {
            return Err(settings.error("there is only one vehicle"));
        }
        let count = settings.whole("count", most.min(4), [1, most])? as usize;
        Ok(Self { count, axes: Axes::read(settings)? })
    }
}

impl<T: Real> Observe<T> for Nearest {
    fn fields(&self) -> Vec<Field> {
        seen_of_others(self.count)
    }

    fn observe(&self, view: &View<'_, T>, values: &mut [T]) {
        let place = view.position();
        // At the same distance, the one with the smaller number comes first.
        let others = (0..view.setup.vehicles.len()).filter(|&agent| agent != view.agent);
        let others = others.map(|agent| {
            let offset = view.of(agent).position() - place;
            (offset.dot(offset), agent)
        });
        let mut last = None;
        for values in values.chunks_mut(6) {
            // Each round looks for the next one, so nothing has to be kept or sorted.
            let left = others.clone().filter(|other| last.is_none_or(|last| *other > last));
            let Some(next) = left.reduce(|a, b| if b < a { b } else { a }) else {
                // Only if a place is no number any more.
                values.fill(T::ZERO);
                continue;
            };
            see_other(view, next.1, self.axes, values);
            last = Some(next);
        }
    }
}

struct Sensor {
    /// That of each vehicle.
    sensors: Vec<usize>,
    fields: Vec<Field>,
}

fn sensor_fields<T: Real>(sensor: &rustaerial_model::Sensor<T>) -> Vec<Field> {
    let unit = match sensor.kind.info().unit {
        "" => "1",
        unit => unit,
    };
    let size = sensor.values.len();
    let name = |number: usize| match size {
        1 => String::new(),
        3 => ["x", "y", "z"][number].to_owned(),
        _ => number.to_string(),
    };
    (0..size).map(|number| Field::new(&name(number), unit)).collect()
}

impl<T: Real> Observe<T> for Sensor {
    fn fields(&self) -> Vec<Field> {
        self.fields.clone()
    }

    fn observe(&self, view: &View<'_, T>, values: &mut [T]) {
        let sensor = &view.setup.model.sensors()[self.sensors[view.agent]];
        values.copy_from_slice(&view.state.sensor_values[sensor.values.clone()]);
    }
}

struct RotorHealth(usize);

impl<T: Real> Observe<T> for RotorHealth {
    fn fields(&self) -> Vec<Field> {
        (0..self.0).map(|number| Field::new(&number.to_string(), "1")).collect()
    }

    fn observe(&self, view: &View<'_, T>, values: &mut [T]) {
        for (value, &rotor) in values.iter_mut().zip(&view.vehicle().rotors) {
            *value = view.state.rotors[rotor].effectiveness;
        }
    }
}
