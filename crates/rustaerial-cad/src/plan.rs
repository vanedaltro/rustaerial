//! Puts an assembly and the settings together into what the model consists of.

use std::collections::{BTreeMap, HashMap};
use std::sync::Arc;

use rustaerial_math::{Frame, Vec3};

use crate::names::{self, Names};
use crate::surface::around;
use crate::{
    Assembly, BatterySettings, CadError, Collision, CollisionSettings, Drag, Joint, Mass,
    MotorSettings, Note, PartSettings, Role, Rotor, Sensor, Settings, Shape, UnitSource, Watch,
    collision_watched, drag, many,
};

/// The density of parts of which nobody says one, in kg/m³: about that of the plastics
/// that are printed or cast.
const USUAL_DENSITY: f64 = 1200.0;

/// The usual size of a vehicle in m, along its longest side. Beyond it, the unit of the file
/// is probably wrong, so a note says how large it is.
const USUAL_SIZE: std::ops::RangeInclusive<f64> = 0.02..=4.0;

/// No body of a model can have a mass in kg or an inertia in kg·m² below this, neither here
/// nor in MuJoCo.
const LEAST: f64 = 1e-15;

/// What a model consists of. Lengths are in m. In the main body, x points forward, y to the
/// left and z up. The axes of all other bodies are parallel to that.
#[derive(Clone, Debug)]
pub struct Plan {
    /// What it is called.
    pub name: String,
    /// The name of the CAD file.
    pub file: String,
    /// The bodies, each behind the one that it moves on. The first flies.
    pub bodies: Vec<PlannedBody>,
    /// The confirmed rotors, seen from the main body, with their names in the model.
    pub rotors: Vec<Rotor>,
    /// The sensors, seen from the main body, with their names in the model.
    pub sensors: Vec<Sensor>,
    /// The battery of all rotors.
    pub battery: Option<BatterySettings>,
    /// The motor of all rotors.
    pub motor: Option<MotorSettings>,
    /// The mass in kg of each of [`Assembly::parts`], without those in it. Zero for those
    /// without a volume.
    pub part_masses: Vec<f64>,
    /// What was assumed or left out, with what the reader said.
    pub notes: Vec<Note>,
}

/// Parts that do not move against each other.
#[derive(Clone, Debug)]
pub struct PlannedBody {
    /// What it is called.
    pub name: String,
    /// What it moves on, as a place in `Plan::bodies`. `None` for the main body.
    pub parent: Option<usize>,
    /// How it moves on that, with the axis seen from the main body and its name in the
    /// model. `None` for the main body, which flies.
    pub joint: Option<Joint>,
    /// Its origin, seen from the main body. It is on the axis of the joint.
    pub origin: Vec3<f64>,
    /// The rotors on it, as places in `Plan::rotors`.
    pub rotors: Vec<usize>,
    /// The sensors on it, as places in `Plan::sensors`.
    pub sensors: Vec<usize>,
    /// Its mass, seen from its origin.
    pub mass: Mass,
    /// What it looks like.
    pub looks: Vec<Look>,
    /// Its drag, if somebody gave or estimated it.
    pub drag: Option<Drag>,
}

/// A part of a body.
#[derive(Clone, Debug)]
pub struct Look {
    /// What it is called in the model.
    pub name: String,
    /// Its shape. Copies share one.
    pub shape: Arc<Shape>,
    /// Where it is on the body.
    pub frame: Frame<f64>,
    /// What it touches others with, in the same frame. A propeller has nothing.
    pub collision: Collision,
}

impl Plan {
    /// The mass of everything in kg.
    #[must_use]
    pub fn mass(&self) -> f64 {
        self.bodies.iter().map(|body| body.mass.mass).sum()
    }

    /// The centre of mass of everything, seen from the main body.
    #[must_use]
    pub fn center(&self) -> Vec3<f64> {
        let whole = self.bodies.iter().fold(Mass::default(), |sum, body| {
            let place = Frame { position: body.origin, ..Frame::IDENTITY };
            sum.joined(&body.mass.placed(&place))
        });
        whole.center
    }

    /// How far the centre of mass of everything is in front of the middle of the rotors, and
    /// how far to the left of it, in m. With both at zero, equal rotors carry the same.
    #[must_use]
    pub fn balance(&self) -> Option<[f64; 2]> {
        #[allow(clippy::cast_precision_loss, reason = "there are few rotors")]
        let share = 1.0 / self.rotors.len() as f64;
        let places = self.rotors.iter().map(|rotor| Vec3::from_array(rotor.position));
        let middle = places.reduce(|sum, own| sum + own)? * share;
        let gap = self.center() - middle;
        Some([gap.x, gap.y])
    }

    /// The box around everything that is shown, seen from the main body.
    #[must_use]
    pub fn bounds(&self) -> Option<[Vec3<f64>; 2]> {
        self.bodies.iter().filter_map(PlannedBody::bounds).reduce(around)
    }

    /// A note if the vehicle is so large or small that its unit is probably wrong.
    pub(crate) fn size_note(&self) -> Option<Note> {
        let [low, high] = self.bounds()?;
        let sides = (high - low).to_array();
        let longest = sides.iter().copied().fold(0.0, f64::max);
        if USUAL_SIZE.contains(&longest) {
            return None;
        }
        Some(Note::new(format!(
            "the vehicle is {}, which is unusual; if that is wrong, set the 'unit' in the settings",
            shown(sides)
        )))
    }
}

/// A size for people, in m.
fn shown(sides: [f64; 3]) -> String {
    let [x, y, z] = sides.map(|side| crate::write::rounded(side, 3));
    format!("{x} m x {y} m x {z} m")
}

impl PlannedBody {
    /// The box around it, seen from the main body.
    #[must_use]
    pub fn bounds(&self) -> Option<[Vec3<f64>; 2]> {
        let boxes = self
            .looks
            .iter()
            .filter_map(|look| Some(look.shape.surface.as_ref()?.bounds(&look.frame)));
        Some(boxes.reduce(around)?.map(|corner| corner + self.origin))
    }
}

/// Decides what the model consists of.
///
/// # Errors
///
/// If the settings name a part that is not there, something has to be decided first, or
/// nothing is left that has a mass.
pub fn plan(assembly: &Assembly, settings: &Settings) -> Result<Plan, CadError> {
    plan_watched(assembly, settings, &Watch::default())
}

/// The same as [`plan()`], which can be stopped. The shapes for contact of large parts take
/// some seconds.
///
/// # Errors
///
/// Those of [`plan()`], and soon after [`Watch::cancel`].
pub fn plan_watched(
    assembly: &Assembly,
    settings: &Settings,
    watch: &Watch,
) -> Result<Plan, CadError> {
    decide(assembly, settings, Some(watch))
}

/// The same as [`plan()`] without shapes for contact and without an estimate of the drag.
/// This is fast enough to show the mass and the balance while somebody changes the settings.
///
/// # Errors
///
/// Those of [`plan()`].
pub fn draft(assembly: &Assembly, settings: &Settings) -> Result<Plan, CadError> {
    decide(assembly, settings, None)
}

/// Makes a plan, or a draft if nobody watches.
fn decide(
    assembly: &Assembly,
    settings: &Settings,
    watch: Option<&Watch>,
) -> Result<Plan, CadError> {
    settings.check()?;
    let fail = |problem: String| CadError::new(&assembly.file, problem);
    let agreed = settings.unit.as_ref().filter(|unit| unit.confirmed).map(|unit| unit.length);
    if let UnitSource::Assumed(unit) = assembly.unit
        && agreed != Some(unit)
    {
        return Err(fail(format!("does not say its unit of length, which could be {unit}"))
            .help("confirm or change the 'unit' in the settings"));
    }
    let to_body = settings.axes.unwrap_or_default().frame()?;
    let mut notes = assembly.notes.clone();
    let entries = entries(assembly, settings)?;
    let masses = masses(assembly, settings, &entries, &mut notes)?;
    let Moving { joints, parents, owners } = moving(assembly, settings)?;

    let stem = assembly.file.rsplit_once('.').map_or(&*assembly.file, |(stem, _)| stem);
    let name = if settings.name.is_empty() { stem } else { &settings.name };
    let name = names::in_model(name, "vehicle");
    // MuJoCo keeps this name for what does not move.
    let name = if name == "world" { "vehicle".into() } else { name };
    let mut bodies = bodies(&name, &joints, &parents, &to_body, &mut notes);
    // The first body is the main one, and the others stand in the order of their joints.
    let body_of = |part: usize| owners[part].map_or(0, |joint| joint + 1);
    for (index, mass) in masses.iter().enumerate() {
        let body = &mut bodies[body_of(index)];
        let here = Frame { position: to_body.position - body.origin, ..to_body };
        body.mass = body.mass.joined(&mass.placed(&here));
    }
    let (collisions, most) = match watch {
        Some(watch) => collisions(assembly, settings, &entries, watch, &mut notes),
        None => (HashMap::new(), 0),
    };
    if watch.is_some_and(Watch::is_cancelled) {
        return Err(fail("making the model was cancelled".into()));
    }
    notes.extend(collision_note(assembly, settings, &collisions, most));
    looks(assembly, &entries, &to_body, &collisions, |part, look| {
        let body = &mut bodies[body_of(part)];
        let frame = Frame { position: look.frame.position - body.origin, ..look.frame };
        body.looks.push(Look { frame, ..look });
    });
    for (index, body) in bodies.iter_mut().enumerate() {
        if body.mass.mass <= 0.0 {
            return Err(fail(match &body.joint {
                Some(joint) => format!("nothing with a mass moves with the joint '{}'", joint.name),
                None => "all parts with a mass move on joints, so no main body is left".into(),
            }));
        }
        let moments = body.mass.inertia.eigen().0.to_array();
        if body.mass.mass.min(moments.into_iter().fold(f64::INFINITY, f64::min)) < LEAST {
            let name = body.joint.as_ref().map_or("the vehicle".to_owned(), |joint| {
                format!("what moves with the joint '{}'", joint.name)
            });
            let size = body.bounds().map_or(String::new(), |[low, high]| {
                format!(": it is {}", shown((high - low).to_array()))
            });
            return Err(fail(format!("{name} is too small and light for a model{size}"))
                .help("if that size is wrong, set the 'unit' in the settings"));
        }
        // What somebody measured is the drag of the whole vehicle.
        body.drag = match &settings.drag {
            Some(drag) => (index == 0).then(|| drag.clone()),
            None if watch.is_some() => drag(&body.looks),
            None => None,
        };
    }

    let (mut rotors, sensors) = mounted(assembly, settings, &to_body, body_of, &mut bodies)?;
    if rotors.is_empty() {
        notes.push(Note::new("has no confirmed rotor, so the vehicle cannot fly"));
    }
    if settings.motor.is_some() {
        if settings.battery.is_none() {
            return Err(fail("the settings have a 'motor', which needs a 'battery'".into()));
        }
        let propellers = propellers(assembly, &entries, &masses, &to_body);
        notes.extend(inertias(&mut rotors, &propellers).map_err(|name| {
            fail(format!("the rotor '{name}' has no 'inertia', which its 'motor' needs"))
                .help("set it, or give the part of its propeller the role 'propeller'")
        })?);
    }
    let mut plan = Plan {
        name,
        file: assembly.file.clone(),
        bodies,
        rotors,
        sensors,
        battery: settings.battery,
        motor: settings.motor,
        part_masses: masses.iter().map(|own| own.mass).collect(),
        notes,
    };
    plan.notes.extend(plan.size_note());
    plan.notes.extend(balance_note(&plan));
    Ok(plan)
}

/// The main body and one for each joint, without anything in them.
fn bodies(
    name: &str,
    joints: &[&Joint],
    parents: &[usize],
    to_body: &Frame<f64>,
    notes: &mut Vec<Note>,
) -> Vec<PlannedBody> {
    let mut taken = Names::default();
    let main = PlannedBody {
        name: taken.once(name, "_"),
        parent: None,
        joint: None,
        origin: Vec3::ZERO,
        rotors: Vec::new(),
        sensors: Vec::new(),
        mass: Mass::default(),
        looks: Vec::new(),
        drag: None,
    };
    let mut bodies = vec![main];
    for (joint, parent) in joints.iter().zip(parents) {
        let called = names::in_model(&joint.name, "joint");
        let called = taken.once(if called == "world" { "joint" } else { &called }, "_");
        let origin = to_body.point_to_parent(Vec3::from_array(joint.position));
        let axis = turned(joint.axis, to_body);
        let joint =
            Joint { name: called.clone(), position: origin.to_array(), axis, ..(*joint).clone() };
        notes.push(Note::new(format!(
            "nothing drives the joint '{called}', so it moves freely; add an actuator to the model"
        )));
        bodies.push(PlannedBody {
            name: called,
            parent: Some(*parent),
            joint: Some(joint),
            origin,
            ..bodies[0].clone()
        });
    }
    bodies
}

/// The confirmed rotors and sensors, seen from the main body, after they were put on the
/// bodies of their parts.
fn mounted(
    assembly: &Assembly,
    settings: &Settings,
    to_body: &Frame<f64>,
    body_of: impl Fn(usize) -> usize,
    bodies: &mut [PlannedBody],
) -> Result<(Vec<Rotor>, Vec<Sensor>), CadError> {
    let find = |part: Option<&String>, what: &str, name: &str| match part {
        None => Ok(0),
        Some(path) => {
            let index = assembly.find(path);
            index.map(&body_of).ok_or_else(|| {
                CadError::new(
                    &assembly.file,
                    format!("has no part '{path}', on which the settings have the {what} '{name}'"),
                )
            })
        }
    };
    // Each of them has a site, so they share their names.
    let mut taken = Names::default();
    let mut rotors = Vec::new();
    for own in settings.rotors.iter().filter(|rotor| rotor.confirmed) {
        bodies[find(own.part.as_ref(), "rotor", &own.name)?].rotors.push(rotors.len());
        rotors.push(Rotor {
            name: taken.once(&names::in_model(&own.name, "rotor"), "_"),
            position: to_body.point_to_parent(Vec3::from_array(own.position)).to_array(),
            axis: turned(own.axis, to_body),
            ..own.clone()
        });
    }
    let mut sensors = Vec::new();
    for own in settings.sensors.iter().filter(|sensor| sensor.confirmed) {
        bodies[find(own.part.as_ref(), "sensor", &own.name)?].sensors.push(sensors.len());
        sensors.push(Sensor {
            name: taken.once(&names::in_model(&own.name, "sensor"), "_"),
            position: to_body.point_to_parent(Vec3::from_array(own.position)).to_array(),
            axis: own.axis.map(|axis| turned(axis, to_body)),
            ..own.clone()
        });
    }
    Ok((rotors, sensors))
}

/// A part with the role of a propeller, or one of several that are a propeller together.
struct Blade<'a> {
    /// Seen from the main body.
    mass: Mass,
    /// The corners of its shape, and where they are.
    points: &'a [Vec3<f64>],
    frame: Frame<f64>,
    /// The paths of it and of the parts around it that are propellers too.
    paths: Vec<&'a str>,
}

fn propellers<'a>(
    assembly: &'a Assembly,
    entries: &[Entry<'_>],
    masses: &[Mass],
    to_body: &Frame<f64>,
) -> Vec<Blade<'a>> {
    let is_blade = |index: usize| entries[index].role == Role::Propeller;
    let parts = (0..masses.len()).filter(|index| is_blade(*index) && masses[*index].mass > 0.0);
    let blades = parts.map(|index| {
        let surface = assembly.shape_of(index).and_then(|shape| shape.surface.as_ref());
        let around = std::iter::successors(Some(index), |own| assembly.parts[*own].parent);
        let around = around.take_while(|own| is_blade(*own));
        Blade {
            mass: masses[index].placed(to_body),
            points: surface.map_or(&[], |surface| &surface.points),
            frame: *to_body * assembly.parts[index].frame,
            paths: around.map(|own| &*assembly.parts[own].path).collect(),
        }
    });
    blades.collect()
}

impl Blade<'_> {
    /// How far its middle is from that of a rotor, if it can belong to it: it is on the axis,
    /// or everything of it is within the circle of the rotor.
    fn gap(&self, rotor: &Rotor) -> Option<f64> {
        let axis = Vec3::from_array(rotor.axis);
        let from = Vec3::from_array(rotor.position);
        let beside = |point: Vec3<f64>| axis.cross(point - from).norm();
        let gap = self.mass.center - from;
        let is_near = axis.dot(gap).abs() < 0.2 * rotor.diameter
            && (beside(self.mass.center) < 0.1 * rotor.diameter
                || !self.points.is_empty()
                    && self
                        .points
                        .iter()
                        // A diameter is rounded, and tips are not always where it says.
                        .all(|own| {
                            beside(self.frame.point_to_parent(*own)) < 0.6 * rotor.diameter
                        }));
        is_near.then(|| gap.norm())
    }
}

/// Gives rotors without an inertia that of their propellers, all seen from the main body. Fails
/// with the name of a rotor that has none.
fn inertias(rotors: &mut [Rotor], blades: &[Blade<'_>]) -> Result<Option<Note>, String> {
    let mut sums = vec![0.0; rotors.len()];
    for own in blades {
        // It turns with one rotor only: that of its part, or else the nearest. There can be
        // another one above or below.
        let is_named = |rotor: &Rotor| {
            rotor.part.as_ref().is_some_and(|part| own.paths.contains(&part.as_str()))
        };
        let gaps = rotors.iter().enumerate().filter_map(|(index, rotor)| {
            let is_named = is_named(rotor);
            let gap = own.gap(rotor);
            (is_named || gap.is_some()).then(|| (!is_named, gap.unwrap_or(f64::INFINITY), index))
        });
        let nearest = gaps.min_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)));
        if let Some((_, _, index)) = nearest {
            let rotor = &rotors[index];
            let axis = Vec3::from_array(rotor.axis);
            let beside = axis.cross(own.mass.center - Vec3::from_array(rotor.position));
            sums[index] += axis.dot(own.mass.inertia * axis) + own.mass.mass * beside.dot(beside);
        }
    }
    let mut is_found = false;
    for (rotor, inertia) in rotors.iter_mut().zip(sums) {
        if rotor.inertia.is_some() {
            continue;
        }
        if inertia <= 0.0 {
            return Err(rotor.name.clone());
        }
        rotor.inertia = Some(crate::write::rounded(inertia, 3));
        is_found = true;
    }
    Ok(is_found.then(|| {
        Note::new(
            "rotors without an 'inertia' got that of their propeller alone; the turning part of \
             the motor belongs to it too, so they react faster than the real ones",
        )
    }))
}

/// A note if some rotors have to carry much more than others.
fn balance_note(plan: &Plan) -> Option<Note> {
    let [front, left] = plan.balance()?;
    let place = |rotor: &Rotor| Vec3::from_array([rotor.position[0], rotor.position[1], 0.0]);
    let apart = plan.rotors.iter().map(|rotor| (place(rotor) - place(&plan.rotors[0])).norm());
    let apart = apart.fold(0.0, f64::max);
    if front.hypot(left) <= 0.1 * apart {
        return None;
    }
    let ahead = if front < 0.0 { "behind" } else { "in front of" };
    let side = if left < 0.0 { "right" } else { "left" };
    let [front, left] = [front, left].map(|way| crate::write::rounded(way.abs() * 1e3, 3));
    Some(Note::new(format!(
        "the centre of mass is {front} mm {ahead} the middle of the rotors and {left} mm to the \
         {side} of it, so they have to carry unequal shares"
    )))
}

/// A direction of the file with length one, seen from the main body.
fn turned(axis: [f64; 3], to_body: &Frame<f64>) -> [f64; 3] {
    let axis = Vec3::from_array(axis);
    (to_body.rotation * axis * (1.0 / axis.norm())).to_array()
}

/// So many pieces the whole vehicle has at most. With more of them a step takes long, and from
/// about 2900 on the engine refuses the model.
const MOST_PIECES: usize = 2048;

/// The shapes for contact of each different shape that needs some, and how many each can have.
fn collisions(
    assembly: &Assembly,
    settings: &Settings,
    entries: &[Entry<'_>],
    watch: &Watch,
    notes: &mut Vec<Note>,
) -> (HashMap<usize, Collision>, usize) {
    let parts = assembly.parts.iter().enumerate();
    let needed =
        parts.filter(|(index, _)| !matches!(entries[*index].role, Role::Ignore | Role::Propeller));
    // How often each shape is there.
    let mut counts: BTreeMap<usize, usize> = BTreeMap::new();
    for number in needed.filter_map(|(_, part)| part.shape) {
        if assembly.shapes.get(number).is_some_and(|shape| shape.surface.is_some()) {
            *counts.entry(number).or_default() += 1;
        }
    }
    let all: usize = counts.values().sum();
    let pieces = (MOST_PIECES / all.max(1)).clamp(1, settings.collision.pieces);
    if pieces < settings.collision.pieces {
        notes.push(Note::new(format!(
            "{all} parts can touch something, so each has at most {pieces} shapes for that; give \
             small parts the role 'ignore' for more exact ones"
        )));
    }
    let size = |number: usize| {
        let surface = assembly.shapes[number].surface.as_ref();
        surface.map_or(0.0, |surface| {
            let [low, high] = surface.bounds(&Frame::IDENTITY);
            (high - low).norm()
        })
    };
    // Where not even one each is possible, the largest parts have one.
    let mut numbers: Vec<(usize, usize)> = counts.into_iter().collect();
    numbers.sort_by(|a, b| size(b.0).total_cmp(&size(a.0)));
    let mut sum = 0;
    let numbers: Vec<usize> = numbers
        .into_iter()
        .take_while(|(_, count)| {
            sum += count;
            sum <= MOST_PIECES
        })
        .map(|(number, _)| number)
        .collect();
    if sum > MOST_PIECES {
        notes.push(Note::new("the smallest parts touch nothing, because there are too many"));
    }
    let settings = CollisionSettings { pieces, ..settings.collision };
    let found = many::map(numbers.len(), |index| {
        let surface = assembly.shapes.get(numbers[index])?.surface.as_ref()?;
        collision_watched(surface, &settings, watch)
    });
    let found = found.into_iter().map(Option::unwrap_or_default);
    (numbers.into_iter().zip(found).collect(), pieces)
}

/// Says which part has the least exact shapes for contact, if they are not as exact as asked.
/// Each part could have `most` of them.
fn collision_note(
    assembly: &Assembly,
    settings: &Settings,
    collisions: &HashMap<usize, Collision>,
    most: usize,
) -> Option<Note> {
    let error = |part: &crate::Part| {
        let own = collisions.get(&part.shape?)?;
        Some((own.error?, own.pieces.len()))
    };
    let errors = assembly.parts.iter().filter_map(|part| Some((part, error(part)?)));
    // The first of equal ones, so that the note is always the same.
    let (part, (error, count)) = errors.reduce(|a, b| if b.1.0 > a.1.0 { b } else { a })?;
    let [error, wanted] =
        [error, settings.collision.error].map(|own| crate::write::rounded(own * 1e3, 3));
    let why = if count < most {
        "not all 'pieces' were used, so that is probably the way to the middle of a hole or gap \
         that stays filled, and more of them would change little"
    } else if most < settings.collision.pieces {
        "it can have no more of them, because the vehicle has so many parts"
    } else {
        "more 'pieces' may bring them nearer"
    };
    (error > wanted).then(|| {
        Note::new(format!(
            "the shapes for contact of '{}' are up to {error} mm off, more than the {wanted} mm \
             that 'error' in 'collision' asks for; {why}",
            part.path
        ))
    })
}

/// Makes the looks of all parts that are not left out, seen from the main body.
fn looks(
    assembly: &Assembly,
    entries: &[Entry<'_>],
    to_body: &Frame<f64>,
    collisions: &HashMap<usize, Collision>,
    mut add: impl FnMut(usize, Look),
) {
    let mut names = Names::default();
    // The model has a floor.
    names.once("floor", "_");
    for (index, part) in assembly.parts.iter().enumerate() {
        let role = entries[index].role;
        let Some((number, shape)) = part.shape.zip(assembly.shape_of(index)) else { continue };
        if role == Role::Ignore {
            continue;
        }
        let collision = match role {
            Role::Propeller => Collision::default(),
            _ => collisions.get(&number).cloned().unwrap_or_default(),
        };
        let look = Look {
            name: names.once(&names::in_model(&part.path, "part"), "_"),
            shape: Arc::clone(shape),
            frame: *to_body * part.frame,
            collision,
        };
        add(index, look);
    }
}

/// Which parts move.
struct Moving<'s> {
    /// The confirmed joints, each behind the one that it moves on.
    joints: Vec<&'s Joint>,
    /// The body that each joint moves on. The main one is 0 and that of the first joint 1.
    parents: Vec<usize>,
    /// The joint that each part moves with, counted from zero.
    owners: Vec<Option<usize>>,
}

fn moving<'s>(assembly: &Assembly, settings: &'s Settings) -> Result<Moving<'s>, CadError> {
    let fail = |problem: String| CadError::new(&assembly.file, problem);
    let count = assembly.parts.len();
    let mut sets: Vec<(&Joint, Vec<bool>)> = Vec::new();
    for joint in settings.joints.iter().filter(|joint| joint.confirmed) {
        let mut moves = vec![false; count];
        for path in &joint.parts {
            let index = assembly.find(path).ok_or_else(|| {
                fail(format!("has no part '{path}', which the joint '{}' moves", joint.name))
            })?;
            moves[index] = true;
        }
        for index in 0..count {
            // The parts around it stand before it.
            moves[index] |= assembly.parts[index].parent.is_some_and(|parent| moves[parent]);
        }
        sets.push((joint, moves));
    }
    // A joint that moves another one moves more parts, so it comes first.
    sets.sort_by_key(|(_, moves)| std::cmp::Reverse(moves.iter().filter(|own| **own).count()));

    let mut parents = Vec::new();
    for (index, (joint, moves)) in sets.iter().enumerate() {
        let mut parent = 0;
        for (other, (around, others)) in sets[..index].iter().enumerate() {
            let both = moves.iter().zip(others).filter(|(own, other)| **own && **other).count();
            if both == 0 {
                continue;
            }
            let own = moves.iter().filter(|own| **own).count();
            if both < own || moves == others {
                let what = if both < own { "some of" } else { "all" };
                return Err(fail(format!(
                    "the joints '{}' and '{}' move {what} the same parts",
                    around.name, joint.name
                ))
                .help("a joint that moves on another one must have a part of the parts of that"));
            }
            // The last one is the smallest.
            parent = other + 1;
        }
        parents.push(parent);
    }
    let owners = (0..count).map(|part| sets.iter().rposition(|(_, moves)| moves[part]));
    let owners = owners.collect();
    Ok(Moving { joints: sets.into_iter().map(|(joint, _)| joint).collect(), parents, owners })
}

/// What the settings say about a part. Whatever its own entry leaves open comes from the nearest
/// part around it that says it, so a role alone changes no mass.
#[derive(Clone, Copy)]
struct Entry<'s> {
    role: Role,
    weight: Weight<'s>,
    filling: Filling,
}

/// Where the mass of a part comes from.
#[derive(Clone, Copy)]
enum Weight<'s> {
    Unknown,
    /// In kg/m³.
    Density(f64),
    /// In kg, of all parts together that have it from the entry with this path.
    Shared(f64, &'s str),
}

/// What of a part has a mass. Numbers are bits, so that equal ones can be found.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
enum Filling {
    Solid,
    Hull,
    Wall(u64),
}

/// What counts for each part.
fn entries<'s>(assembly: &Assembly, settings: &'s Settings) -> Result<Vec<Entry<'s>>, CadError> {
    let fail = |problem: String| {
        CadError::new(&assembly.file, problem).help("the names of all parts are in the CAD file")
    };
    let mut known: Vec<Option<&PartSettings>> = vec![None; assembly.parts.len()];
    for entry in settings.parts.iter().filter(|entry| entry.confirmed) {
        let index = assembly.find(&entry.path);
        let index = index.ok_or_else(|| {
            fail(format!("has no part '{}', which the settings name", entry.path))
        })?;
        if known[index].replace(entry).is_some() {
            return Err(fail(format!("the settings name the part '{}' twice", entry.path)));
        }
    }
    let nothing = Entry { role: Role::Body, weight: Weight::Unknown, filling: Filling::Solid };
    let mut entries: Vec<Entry> = Vec::with_capacity(known.len());
    for (part, own) in assembly.parts.iter().zip(known) {
        // The parts around it stand before it.
        let mut entry = part.parent.map_or(nothing, |parent| entries[parent]);
        if let Some(own) = own {
            entry.role = own.role.unwrap_or(entry.role);
            entry.weight = match (own.mass, own.density) {
                (Some(mass), _) => Weight::Shared(mass, &own.path),
                (None, Some(density)) => Weight::Density(density),
                (None, None) => entry.weight,
            };
            entry.filling = match own.wall {
                _ if own.hull => Filling::Hull,
                Some(wall) => Filling::Wall(wall.to_bits()),
                None => entry.filling,
            };
        }
        entries.push(entry);
    }
    Ok(entries)
}

/// The volume of a part as its mass at a density of one, in its own frame.
fn volume(assembly: &Assembly, index: usize, filling: Filling) -> Result<Option<Mass>, CadError> {
    let Some(shape) = assembly.shape_of(index) else { return Ok(None) };
    let fail = |problem: &str| {
        Err(CadError::new(&assembly.file, problem).part(&assembly.parts[index].path))
    };
    match filling {
        Filling::Solid => Ok(shape.volume),
        Filling::Hull => match Mass::of_hull(shape) {
            None => fail("has no convex hull with a volume, because it is flat or cannot be shown"),
            own => Ok(own),
        },
        Filling::Wall(wall) => match Mass::of_wall(shape, f64::from_bits(wall)) {
            None => fail("has no surface for a wall"),
            Some(own) if shape.volume.is_some_and(|volume| own.mass > volume.mass) => {
                fail("has less volume than walls as thick as its 'wall' would have")
            }
            own => Ok(own),
        },
    }
}

/// The mass of each part in the axes of the file. It is zero for those without a shape and
/// those that are left out.
fn masses(
    assembly: &Assembly,
    settings: &Settings,
    entries: &[Entry<'_>],
    notes: &mut Vec<Note>,
) -> Result<Vec<Mass>, CadError> {
    let fail = |problem: String| CadError::new(&assembly.file, problem);
    let usual = settings.mass.density.unwrap_or(USUAL_DENSITY);
    let mut masses = vec![Mass::default(); assembly.parts.len()];
    let mut without_density = 0;
    // Copies of a part have the same volume.
    let mut known: HashMap<(Option<usize>, Filling), Option<Mass>> = HashMap::new();
    // The parts of each entry with a mass, which is that of all of them together.
    let mut weighed: BTreeMap<&str, (f64, Vec<usize>)> = BTreeMap::new();
    let mut guessed = Vec::new();
    for (index, part) in assembly.parts.iter().enumerate() {
        let Entry { role, weight, filling } = entries[index];
        if role == Role::Ignore || part.shape.is_none() {
            continue;
        }
        let key = (part.shape, filling);
        let volume = match known.get(&key) {
            Some(volume) => *volume,
            None => *known.entry(key).or_insert(volume(assembly, index, filling)?),
        };
        let volume = volume.map(|volume| volume.placed(&part.frame));
        if let Weight::Shared(mass, path) = weight {
            let parts = &mut weighed.entry(path).or_insert((mass, Vec::new())).1;
            if let Some(volume) = volume {
                masses[index] = volume;
                parts.push(index);
            }
        } else if let Some(volume) = volume {
            // The reader has a note about each without one.
            let density = if let Weight::Density(own) = weight { own } else { usual };
            without_density += usize::from(matches!(weight, Weight::Unknown));
            masses[index] = volume.with_mass(volume.mass * density);
            guessed.push(index);
        }
    }
    let sum = |masses: &[Mass], parts: &[usize]| -> f64 {
        parts.iter().map(|index| masses[*index].mass).sum()
    };
    let mut given = 0.0;
    for (path, (mass, parts)) in &weighed {
        let volume = sum(&masses, parts);
        if volume <= 0.0 {
            let text = "has a mass in the settings, but its volume is not known, so nobody knows \
                        where that mass is";
            let help = "set 'hull' or 'wall' for it, or weigh it with the part around it";
            return Err(fail(text.into()).part(path).help(help));
        }
        given += mass;
        for index in parts {
            masses[*index] = masses[*index].with_mass(masses[*index].mass / volume * mass);
        }
    }

    let rest = sum(&masses, &guessed);
    if let Some(whole) = settings.mass.weighed {
        let left = whole - given;
        if rest <= 0.0 {
            if left.abs() > 1e-3 * whole {
                return Err(fail(format!(
                    "all parts weigh {given} kg, but 'weighed' is {whole} kg"
                )));
            }
        } else if left <= 0.0 {
            return Err(fail(format!(
                "the parts with a mass weigh {given} kg, and 'weighed' is only {whole} kg"
            )));
        } else {
            for index in guessed {
                masses[index] = masses[index].with_mass(masses[index].mass / rest * left);
            }
        }
    } else if without_density > 0 && settings.mass.density.is_none() {
        notes.push(Note::new(format!(
            "{without_density} parts have neither a mass nor a density, so {USUAL_DENSITY} kg/m3 \
             was assumed; weigh the vehicle and set 'weighed' in 'mass'"
        )));
    }
    let whole: f64 = masses.iter().map(|own| own.mass).sum();
    if whole <= 0.0 || !whole.is_finite() {
        // Repairs and missing colours are not the reason.
        let reason = notes.iter().find(|note| note.text.contains("no known volume"));
        let why = reason.or(notes.first()).map_or(String::new(), |note| format!(": {note}"));
        return Err(fail(format!("no part has a known volume, so the vehicle has no mass{why}")));
    }
    Ok(masses)
}
