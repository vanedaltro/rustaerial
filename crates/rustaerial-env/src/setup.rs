use std::ops::Range;
use std::sync::Arc;

use rustaerial_math::{Real, Vec3};
use rustaerial_model::{Body, JointKind, Model, SensorTarget, State, Target, TendonPart};

use crate::draw::MOST_VEHICLES;
use crate::settings::suggestion;
use crate::{EnvError, Settings};

/// One number of an array, such as one of an observation.
#[derive(Clone, Debug, PartialEq)]
pub struct Field {
    /// Its name within its term, such as `x`. In the lists of a batch, the name of the term
    /// comes first: `velocity/x`. A term with a single number can leave it empty.
    pub name: String,
    /// Its unit, `1` if it has none. It is that of the number before `scale`.
    pub unit: String,
    /// What the number is multiplied with. Terms leave it at one; a task can set it.
    pub scale: f64,
    /// The smallest and largest value, if there are some. Every number of an action needs
    /// them: others are cut to this range.
    pub range: Option<[f64; 2]>,
}

impl Field {
    /// A number without limits.
    #[must_use]
    pub fn new(name: &str, unit: &str) -> Self {
        Self { name: name.to_owned(), unit: unit.to_owned(), scale: 1.0, range: None }
    }

    /// The same with limits.
    #[must_use]
    pub fn within(self, range: [f64; 2]) -> Self {
        Self { range: Some(range), ..self }
    }

    /// The three numbers of a vector.
    #[must_use]
    pub fn vector(unit: &str) -> Vec<Self> {
        ["x", "y", "z"].map(|name| Self::new(name, unit)).into()
    }
}

/// What one agent flies: a body with a free joint, and all that hangs on it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Vehicle {
    /// The name of the body, which is also that of the agent.
    pub name: String,
    /// The number of the body, and of those that hang on it.
    pub bodies: Range<usize>,
    /// Where its 7 positions begin: 3 for the place in the world, 4 for the attitude.
    pub positions: usize,
    /// Where its 6 velocities begin: 3 in world axes, 3 of turning in body axes.
    pub velocities: usize,
    /// The numbers of its actuators.
    pub actuators: Vec<usize>,
    /// The place of the control value of each of these.
    pub controls: Vec<usize>,
    /// The numbers of its rotors.
    pub rotors: Vec<usize>,
}

/// The numbers of one command term in the row of an agent.
#[derive(Clone, Debug, PartialEq)]
pub struct CommandPlace {
    /// What the term is called in the task.
    pub name: String,
    /// Its numbers.
    pub fields: Vec<Field>,
    /// Where they are.
    pub columns: Range<usize>,
}

impl CommandPlace {
    /// Where the number with this name is in the row of an agent.
    #[must_use]
    pub fn column(&self, field: &str) -> Option<usize> {
        let place = self.fields.iter().position(|other| other.name == field)?;
        Some(self.columns.start + place)
    }

    /// Where the numbers `x`, `y` and `z` are, with something before and after the letter.
    pub(crate) fn vector(&self, before: &str, after: &str) -> Option<Range<usize>> {
        let start = self.column(&format!("{before}x{after}"))?;
        let is_next =
            |(index, axis)| self.column(&format!("{before}{axis}{after}")) == Some(start + index);
        ["x", "y", "z"].into_iter().enumerate().all(is_next).then_some(start..start + 3)
    }
}

/// A body that moves freely, and where its numbers are in a state.
#[derive(Clone, Copy, Debug)]
pub(crate) struct FreeBody {
    positions: usize,
    velocities: usize,
}

impl FreeBody {
    /// Where it is in the world.
    pub fn position<T: Real>(self, state: &State<T>) -> Vec3<T> {
        vector(&state.positions, self.positions)
    }

    /// Its velocity, in world axes.
    pub fn velocity<T: Real>(self, state: &State<T>) -> Vec3<T> {
        vector(&state.velocities, self.velocities)
    }
}

/// Three numbers from this place on.
pub(crate) fn vector<T: Real>(numbers: &[T], start: usize) -> Vec3<T> {
    Vec3::new(numbers[start], numbers[start + 1], numbers[start + 2])
}

/// What stays the same in all environments and episodes. Terms get it when they are made,
/// and whenever they work.
#[derive(Clone, Debug)]
pub struct Setup<T> {
    /// The model. A copy of it is one environment, with all its vehicles.
    pub model: Arc<Model<T>>,
    /// What each agent flies.
    pub vehicles: Vec<Vehicle>,
    /// How many engine steps an action lasts.
    pub steps_per_action: u32,
    /// How many seconds an action lasts.
    pub action_time: f64,
    /// After how many actions an episode runs out of time.
    pub action_limit: u32,
    /// The commands, which are made before all other terms.
    pub commands: Vec<CommandPlace>,
    /// How many numbers the action of one agent has. Zero while the action term is made.
    pub action_size: usize,
}

impl<T: Real> Setup<T> {
    /// The command that a setting names, whose first three numbers must be a position, with
    /// the names x, y and z. Without the setting it is the first such one. Gives the place of
    /// the three in the row.
    ///
    /// # Errors
    ///
    /// When there is none, or the setting names something else.
    pub fn position_command(
        &self,
        settings: &mut Settings,
        setting: &str,
    ) -> Result<Range<usize>, EnvError> {
        let is_position = |command: &CommandPlace| {
            let place = command.vector("", "").filter(|place| place.start == command.columns.start);
            place.filter(|_| command.fields[0].unit == "m")
        };
        self.command(settings, setting, "is a position", "position", is_position)
    }

    /// The command that a setting names, of which a term needs something that `find` gives.
    /// Without the setting it is the first that has it. `what` completes "no command ..." in
    /// messages, and `example` is a term that has it.
    ///
    /// # Errors
    ///
    /// When there is none, or the setting names another one.
    pub(crate) fn command<X>(
        &self,
        settings: &mut Settings,
        setting: &str,
        what: &str,
        example: &str,
        find: impl Fn(&CommandPlace) -> Option<X>,
    ) -> Result<X, EnvError> {
        let mut found: Vec<(&str, X)> = self
            .commands
            .iter()
            .filter_map(|command| Some((&command.name[..], find(command)?)))
            .collect();
        let Some((first, _)) = found.first() else {
            let help =
                format!("needs a command that {what}; add [[command]] with term = '{example}'");
            return Err(settings.error(help));
        };
        let name = settings.text(setting, Some(first))?;
        if let Some(place) = found.iter().position(|(other, _)| *other == name) {
            return Ok(found.swap_remove(place).1);
        }
        let names: Vec<&str> = found.iter().map(|(name, _)| *name).collect();
        let hint = suggestion(&name, &names);
        Err(settings.error(format!("'{setting}': no command '{name}' {what}{hint}")))
    }

    /// The place of the velocity of the command that the setting `target` names.
    pub(crate) fn velocity_command(
        &self,
        settings: &mut Settings,
    ) -> Result<Range<usize>, EnvError> {
        self.command(settings, "target", "has a velocity", "trajectory", |command| {
            command.vector("velocity_", "")
        })
    }

    /// The body that the setting `body` names, which all vehicles share. It needs a free joint,
    /// so that the state has its place and velocity.
    pub(crate) fn free_body(&self, settings: &mut Settings) -> Result<FreeBody, EnvError> {
        let name = settings.text("body", None)?;
        let model = &self.model;
        let free =
            || (1..model.bodies().len()).filter(|&body| is_free(model, &model.bodies()[body]));
        let found = free().find(|&body| !name.is_empty() && model.body_name(body) == name);
        let body = found.ok_or_else(|| {
            let names: Vec<&str> = free().map(|body| model.body_name(body)).collect();
            let hint = suggestion(&name, &names);
            settings.error(format!("'body': no body '{name}' has a free joint{hint}"))
        })?;
        let body = &model.bodies()[body];
        Ok(FreeBody { positions: body.positions.start, velocities: body.velocities.start })
    }

    /// For each vehicle its sensor with the name that a setting gives. In a model that attaches
    /// others, all names of a vehicle can have a prefix, which can be left out. The completed
    /// task has the whole name, unless several vehicles have to share the setting.
    pub(crate) fn sensors(
        &self,
        settings: &mut Settings,
        setting: &str,
    ) -> Result<Vec<usize>, EnvError> {
        let name = settings.text(setting, None)?;
        let model = &self.model;
        let names: Vec<&str> = (0..model.sensors().len()).map(|at| model.sensor_name(at)).collect();
        let of = |vehicle: &Vehicle| {
            let is_own = |sensor: &usize| {
                body_of_sensor(model, *sensor).is_some_and(|body| vehicle.bodies.contains(&body))
            };
            let own: Vec<usize> = (0..names.len()).filter(is_own).collect();
            if let Some(&sensor) = own.iter().find(|&&sensor| names[sensor] == name) {
                return Ok(sensor);
            }
            let prefix = common_prefix(own.iter().map(|&sensor| names[sensor]), &vehicle.name);
            let has_name = |sensor: &&usize| {
                let before = names[**sensor].strip_suffix(&name[..]);
                before.is_some_and(|before| !name.is_empty() && is_whole_prefix(before, prefix))
            };
            let found: Vec<&usize> = own.iter().filter(has_name).collect();
            let vehicle = &vehicle.name;
            match found[..] {
                [&sensor] => Ok(sensor),
                [] => {
                    let hint = if names.is_empty() {
                        "; the model has none, or the task leaves them out with 'sensors'".into()
                    } else {
                        suggestion(&name, &names)
                    };
                    Err(settings.error(format!("vehicle '{vehicle}' has no sensor '{name}'{hint}")))
                }
                _ => {
                    let found: Vec<&str> = found.iter().map(|&&sensor| names[sensor]).collect();
                    let found = found.join(", ");
                    let problem = format!("'{name}' can be each of these sensors: {found}");
                    Err(settings.error(format!("vehicle '{vehicle}': {problem}")))
                }
            }
        };
        let sensors: Vec<usize> = self.vehicles.iter().map(of).collect::<Result<_, _>>()?;
        if let [sensor] = sensors[..] {
            settings.complete(setting, names[sensor].into());
        }
        Ok(sensors)
    }
}

/// What all these names begin with.
fn common_prefix<'a>(names: impl Iterator<Item = &'a str>, first: &'a str) -> &'a str {
    names.fold(first, |prefix, name| {
        let mut letters = name.chars();
        let differs = |(_, letter): &(usize, char)| letters.next() != Some(*letter);
        prefix.char_indices().find(differs).map_or(prefix, |(end, _)| &prefix[..end])
    })
}

/// Whether `before` can be the prefix that a vehicle got when it was attached: all its names
/// begin with it, and it ends where a word does. Without the last, `yro` would be a gyro.
fn is_whole_prefix(before: &str, common: &str) -> bool {
    let ends_a_word = !before.ends_with(char::is_alphanumeric);
    !before.is_empty() && common.starts_with(before) && (ends_a_word || before == common)
}

/// The body that carries a sensor, or whose joint, rotor or actuator it measures.
fn body_of_sensor<T: Real>(model: &Model<T>, sensor: usize) -> Option<usize> {
    match model.sensors()[sensor].target {
        SensorTarget::Site { site, .. } | SensorTarget::SiteInZone { site, .. } => Some(site.body),
        SensorTarget::Body(body) => Some(body),
        SensorTarget::Joint(joint) => Some(model.joints()[joint].body),
        SensorTarget::Rotor(rotor) => Some(model.rotors()[rotor].body),
        SensorTarget::Actuator(actuator) => actuated_bodies(model)[actuator],
        _ => None,
    }
}

fn is_free<T: Real>(model: &Model<T>, body: &Body<T>) -> bool {
    let joint = model.joints().get(body.joints.start).filter(|_| !body.joints.is_empty());
    joint.is_some_and(|joint| joint.kind == JointKind::Free)
}

/// Finds the vehicles by name, or all if there are no names.
pub(crate) fn vehicles<T: Real>(
    model: &Model<T>,
    names: &[String],
) -> Result<Vec<Vehicle>, EnvError> {
    let error = |problem: String| EnvError::task("vehicles", problem);
    let free = || (1..model.bodies().len()).filter(|&body| is_free(model, &model.bodies()[body]));
    let known: Vec<&str> = free().map(|body| model.body_name(body)).collect();
    let bodies: Vec<usize> = if names.is_empty() {
        free().collect()
    } else {
        let find = |name: &String| {
            free().find(|&body| !name.is_empty() && model.body_name(body) == name).ok_or_else(
                || {
                    let hint = suggestion(name, &known);
                    error(format!("no body '{name}' has a free joint{hint}"))
                },
            )
        };
        names.iter().map(find).collect::<Result<_, _>>()?
    };
    if bodies.is_empty() {
        return Err(error("the model has no body with a free joint, so nothing can fly".into()));
    }
    if bodies.len() > MOST_VEHICLES {
        return Err(error(format!("there are {}, but at most {MOST_VEHICLES}", bodies.len())));
    }
    let owners: Vec<Option<usize>> = actuated_bodies(model);
    let mut vehicles: Vec<Vehicle> = Vec::new();
    for body in bodies {
        let name = model.body_name(body);
        if name.is_empty() {
            return Err(error(format!("body {body} has a free joint but no name; give it one")));
        }
        if vehicles.iter().any(|other| other.name == name) {
            return Err(error(format!("'{name}' is there twice")));
        }
        let own = &model.bodies()[body];
        // Those that hang on it come right after it, each after its parent.
        let hanging = model.bodies()[body + 1..].iter().take_while(|other| other.parent >= body);
        let bodies = body..body + 1 + hanging.count();
        let is_own = |owner: &Option<usize>| owner.is_some_and(|owner| bodies.contains(&owner));
        let actuators: Vec<usize> =
            (0..owners.len()).filter(|&index| is_own(&owners[index])).collect();
        let mut controls = Vec::with_capacity(actuators.len());
        for &actuator in &actuators {
            let own = &model.actuators()[actuator].controls;
            if own.len() != 1 {
                let name = model.actuator_name(actuator);
                return Err(error(format!(
                    "the actuator '{name}' of '{vehicle}' has {} control values; environments need \
                     actuators with one",
                    own.len(),
                    vehicle = model.body_name(body),
                )));
            }
            controls.push(own.start);
        }
        let rotors = 0..model.rotors().len();
        let rotors = rotors.filter(|&rotor| bodies.contains(&model.rotors()[rotor].body));
        vehicles.push(Vehicle {
            name: name.to_owned(),
            positions: own.positions.start,
            velocities: own.velocities.start,
            rotors: rotors.collect(),
            bodies,
            actuators,
            controls,
        });
    }
    Ok(vehicles)
}

/// The body on which each actuator acts, or whose rotor it commands.
fn actuated_bodies<T: Real>(model: &Model<T>) -> Vec<Option<usize>> {
    let actuators = model.actuators().iter().enumerate();
    let body = |(index, actuator): (usize, &rustaerial_model::Actuator<T>)| {
        let rotor = model.rotors().iter().find(|rotor| rotor.actuator == index);
        rotor.map(|rotor| rotor.body).or(match actuator.target {
            Target::Nothing => None,
            Target::Body(body) => Some(body),
            // That of the first part that is in a body.
            Target::Tendon(tendon) => {
                let parts = &model.tendon_parts()[model.tendons()[tendon].parts.clone()];
                parts.iter().find_map(|part| match part {
                    TendonPart::Joint { joint, .. } => Some(model.joints()[*joint].body),
                    TendonPart::Site(place) => Some(place.body),
                    TendonPart::Around { .. } | TendonPart::Pulley { .. } => None,
                })
            }
            Target::Joint { joint, .. } => Some(model.joints()[joint].body),
            Target::Site(site) | Target::SiteAgainst { site, .. } => Some(site.body),
        })
    };
    actuators.map(body).collect()
}
