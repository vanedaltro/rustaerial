//! `sensor`: what the sensors of MuJoCo measure, and when.
//!
//! The checks, and which sensors are copied together with what they measure, are those
//! of `mjCSensor` and `mjCModel::CopyList` in MuJoCo 4.2.0, see THIRD-PARTY.md.

use std::rc::Rc;

use rustaerial_math::{Quat, Vec3};
use rustaerial_model::scene::{Aim, Camera, Shape};
use rustaerial_model::{
    BodyHandle, ContactFields, ContactReading, ContactReduction, Interpolation, Law, MountSpec,
    Range, RayFields, SensorErrors, SensorForm, SensorKind, SensorObjectSpec, SensorSpec,
    SensorTargetKind, SensorTargetSpec, SensorTiming, ZoneSpec,
};

use super::contact::{self, Meant, belong_together};
use super::{Context, JointPlace, Origin, Scope};
use crate::document::Element;
use crate::names::{Affixes, Kind};
use crate::report::Report;
use crate::value::Layers;

/// What each element measures. The attributes of `rangefinder` and `contact` say more.
const KINDS: [(&str, SensorKind); 43] = [
    ("accelerometer", SensorKind::Accelerometer),
    ("gyro", SensorKind::Gyroscope),
    ("velocimeter", SensorKind::Velocimeter),
    ("magnetometer", SensorKind::Magnetometer),
    ("force", SensorKind::Force),
    ("torque", SensorKind::Torque),
    ("touch", SensorKind::Touch),
    ("insidesite", SensorKind::InsideZone),
    ("distance", SensorKind::Distance),
    ("normal", SensorKind::DistanceDirection),
    ("fromto", SensorKind::DistancePoints),
    ("framepos", SensorKind::FramePosition),
    ("framequat", SensorKind::FrameAttitude),
    ("framexaxis", SensorKind::FrameXAxis),
    ("frameyaxis", SensorKind::FrameYAxis),
    ("framezaxis", SensorKind::FrameZAxis),
    ("framelinvel", SensorKind::FrameVelocity),
    ("frameangvel", SensorKind::FrameAngularVelocity),
    ("framelinacc", SensorKind::FrameAcceleration),
    ("frameangacc", SensorKind::FrameAngularAcceleration),
    ("subtreecom", SensorKind::SubtreeCenter),
    ("subtreelinvel", SensorKind::SubtreeVelocity),
    ("subtreeangmom", SensorKind::SubtreeAngularMomentum),
    ("jointpos", SensorKind::JointPosition),
    ("jointvel", SensorKind::JointVelocity),
    ("jointactuatorfrc", SensorKind::JointActuatorForce),
    ("jointlimitpos", SensorKind::JointLimitPosition),
    ("jointlimitvel", SensorKind::JointLimitVelocity),
    ("jointlimitfrc", SensorKind::JointLimitForce),
    ("ballquat", SensorKind::BallAttitude),
    ("ballangvel", SensorKind::BallAngularVelocity),
    ("tendonpos", SensorKind::TendonLength),
    ("tendonvel", SensorKind::TendonVelocity),
    ("tendonactuatorfrc", SensorKind::TendonActuatorForce),
    ("tendonlimitpos", SensorKind::TendonLimitPosition),
    ("tendonlimitvel", SensorKind::TendonLimitVelocity),
    ("tendonlimitfrc", SensorKind::TendonLimitForce),
    ("actuatorpos", SensorKind::ActuatorLength),
    ("actuatorvel", SensorKind::ActuatorVelocity),
    ("actuatorfrc", SensorKind::ActuatorForce),
    ("clock", SensorKind::Clock),
    ("e_potential", SensorKind::PotentialEnergy),
    ("e_kinetic", SensorKind::KineticEnergy),
];

/// What a sensor can be attached to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Object {
    /// The centre of mass of a body, along its principal axes.
    Inertia,
    Body,
    /// A body with all that hangs on it.
    Subtree,
    Geom,
    Site,
    Camera,
    Joint,
    Tendon,
    Actuator,
}

/// The values of `objtype` and `reftype`.
const OBJECTS: [(&str, Object); 5] = [
    ("body", Object::Inertia),
    ("xbody", Object::Body),
    ("geom", Object::Geom),
    ("site", Object::Site),
    ("camera", Object::Camera),
];

impl Object {
    fn kind(self) -> Kind {
        match self {
            Self::Inertia | Self::Body | Self::Subtree => Kind::Body,
            Self::Geom => Kind::Geom,
            Self::Site => Kind::Site,
            Self::Camera => Kind::Camera,
            Self::Joint => Kind::Joint,
            Self::Tendon => Kind::Tendon,
            Self::Actuator => Kind::Actuator,
        }
    }
}

/// An attribute that names something.
#[derive(Clone, Copy)]
struct Mention<'a> {
    object: Object,
    /// Whether it is the second thing of a sensor that can have two: the place from which
    /// the first is seen, or the zone that it can be in.
    is_second: bool,
    attribute: &'static str,
    name: &'a str,
}

/// Something that a sensor measures.
#[derive(Clone, Copy)]
struct Target {
    object: Object,
    is_second: bool,
    /// Its number among those of its kind.
    index: usize,
}

/// A sensor that measures one copy of its target.
struct Item<'a> {
    element: Element<'a>,
    kind: SensorKind,
    /// Its names are those of the copy.
    scope: Scope,
    targets: Vec<Target>,
}

/// Adds all sensors, in the order of MuJoCo's `sensordata`.
pub(super) fn compile(context: &mut Context<'_, '_>) {
    let handles = context.body_handles();
    let joints = context.joints();
    for item in items(context) {
        add(context, &item, &handles, &joints);
    }
}

/// All sensors in MuJoCo's order, which is that of actuators: whenever a copy of
/// something is made, those that measure it are added at the end.
fn items<'a>(context: &mut Context<'a, '_>) -> Vec<Item<'a>> {
    // With the names of the copy that decides where it stands.
    let mut items: Vec<(Rc<Affixes>, Item<'a>)> = Vec::new();
    let sources = context.sources;
    for (number, source) in sources.iter().enumerate() {
        for element in source.section("sensor") {
            // The others give a warning.
            let Some(kind) = kind_of(element, context.report) else { continue };
            if !context.count(element) {
                return Vec::new();
            }
            let Some(mentions) = mentions(element, kind, context.report) else { continue };
            if mentions.is_empty() {
                of_model(context, number, element, kind, &mut items);
                continue;
            }
            for (affixes, last, targets) in copies(context, number, element, &mentions) {
                if !context.count(element) {
                    return Vec::new();
                }
                let scope = Scope { affixes, ..Scope::new(number) };
                items.push((last, Item { element, kind, scope, targets }));
            }
        }
    }
    // Sorting keeps the order of equal ones.
    items.sort_by(|(a, _), (b, _)| a.copies.cmp(&b.copies));
    items.into_iter().map(|(_, item)| item).collect()
}

/// What an element measures, if it can be simulated.
fn kind_of(element: Element<'_>, report: &mut Report) -> Option<SensorKind> {
    const REDUCTIONS: [(&str, ContactReduction); 4] = [
        ("none", ContactReduction::First),
        ("mindist", ContactReduction::Nearest),
        ("maxforce", ContactReduction::Strongest),
        ("netforce", ContactReduction::Total),
    ];
    let layers = Layers::only(element);
    match element.name() {
        "rangefinder" => {
            const PARTS: [&str; 6] = ["dist", "dir", "origin", "point", "normal", "depth"];
            let parts = parts(element, PARTS, report)?;
            let [distance, direction, origin, point, normal, depth] = parts;
            let fields = RayFields { distance, direction, origin, point, normal, depth };
            let is_plain = fields == RayFields { distance: true, ..RayFields::default() };
            Some(if is_plain {
                SensorKind::RangeFinder
            } else {
                SensorKind::RangeFinderData(fields)
            })
        }
        "contact" => {
            const PARTS: [&str; 9] = [
                "found", "force", "torque", "dist", "pos", "normal", "tangent", "linvel", "angvel",
            ];
            let parts = parts(element, PARTS, report);
            let reduction = layers.word("reduce", &REDUCTIONS, report).unwrap_or_default();
            let count = layers.integer("num", report).unwrap_or(1);
            let count = u16::try_from(count).ok().filter(|count| *count > 0);
            if count.is_none() {
                report.error_at(element, "num", "'num' must be from 1 to 65535");
            }
            let [found, force, torque, distance, position, normal, tangent, velocity, turn] =
                parts?;
            if reduction == ContactReduction::Total && (velocity || turn) {
                let text = "'reduce' as 'netforce' has no 'linvel' and no 'angvel'";
                report.error_at(element, "reduce", text);
                return None;
            }
            let fields = ContactFields {
                found,
                force,
                torque,
                distance,
                position,
                normal,
                tangent,
                velocity,
                angular_velocity: turn,
            };
            Some(SensorKind::Contact(ContactReading { fields, count: count?, reduction }))
        }
        name => KINDS.iter().find(|(other, _)| *other == name).map(|(_, kind)| *kind),
    }
}

/// Which of these words are in `data`. Without any, the first counts.
fn parts<const N: usize>(
    element: Element<'_>,
    words: [&str; N],
    report: &mut Report,
) -> Option<[bool; N]> {
    let mut has = [false; N];
    let data = element.value("data").unwrap_or_default();
    let mut next = 0;
    for word in data.split_ascii_whitespace() {
        let Some(place) = words.iter().position(|other| *other == word) else {
            let text = format!("attribute 'data' must be some of '{}'", words.join("', '"));
            report.unknown(element, "data", word, words, text);
            return None;
        };
        if place < next {
            let text = format!(
                "attribute 'data' must have its words once and in this order: '{}'",
                words.join("', '")
            );
            report.error_at(element, "data", text);
            return None;
        }
        has[place] = true;
        next = place + 1;
    }
    has[0] |= next == 0;
    Some(has)
}

/// What the attributes of a sensor name: nothing, or one or two things. `None` if it cannot
/// be read, or cannot be simulated.
fn mentions<'a>(
    element: Element<'a>,
    kind: SensorKind,
    report: &mut Report,
) -> Option<Vec<Mention<'a>>> {
    const FIRST: [(&str, Object); 3] =
        [("geom1", Object::Geom), ("body1", Object::Body), ("site1", Object::Site)];
    const SECOND: [(&str, Object); 3] =
        [("geom2", Object::Geom), ("body2", Object::Body), ("site2", Object::Site)];
    const TOUCHING: [(&str, Object); 4] = [
        ("geom1", Object::Geom),
        ("body1", Object::Body),
        ("subtree1", Object::Subtree),
        ("site", Object::Site),
    ];
    const TOUCHED: [(&str, Object); 3] =
        [("geom2", Object::Geom), ("body2", Object::Body), ("subtree2", Object::Subtree)];
    let one = |choices, report: &mut Report| {
        Some(vec![one_of(element, choices, false, report)?.or_else(|| {
            missing(element, choices, report);
            None
        })?])
    };
    match element.name() {
        "rangefinder" => {
            let mention = one(&[("site", Object::Site), ("camera", Object::Camera)], report)?;
            if element.attribute("camera").is_some() {
                let what = "range finders with a ray for each pixel of a camera are";
                left_out(element, "camera", what, report);
                return None;
            }
            Some(mention)
        }
        "distance" | "normal" | "fromto" => {
            let first = one(&FIRST, report);
            let second = one_of(element, &SECOND, true, report)?;
            if second.is_none() {
                missing(element, &SECOND, report);
            }
            Some(first?.into_iter().chain([second?]).collect())
        }
        "contact" => {
            let first = one_of(element, &TOUCHING, false, report);
            let second = one_of(element, &TOUCHED, true, report);
            Some(first?.into_iter().chain(second?).collect())
        }
        "insidesite" => {
            let object = typed(element, ["objtype", "objname"], false, report);
            let zone = one(&[("site", Object::Site)], report)?;
            let is_whole = Layers::only(element).boolean("enclosed", report);
            if is_whole == Some(true) {
                let what = "how far something is inside a site ('enclosed') is";
                left_out(element, "enclosed", what, report);
                return None;
            }
            let zone = zone.into_iter().map(|zone| Mention { is_second: true, ..zone });
            Some([object?].into_iter().chain(zone).collect())
        }
        name if name.starts_with("frame") => {
            let object = typed(element, ["objtype", "objname"], false, report);
            let has_reference = ["reftype", "refname"].iter().any(|n| element.value(n).is_some());
            // The two without one do not have these attributes.
            let reference =
                has_reference.then(|| typed(element, ["reftype", "refname"], true, report));
            let reference = reference.map_or(Some(None), |found| found.map(Some))?;
            Some([object?].into_iter().chain(reference).collect())
        }
        _ => match kind.info().target {
            SensorTargetKind::Model => Some(Vec::new()),
            SensorTargetKind::Body => one(&[("body", Object::Body)], report),
            SensorTargetKind::Actuator => one(&[("actuator", Object::Actuator)], report),
            SensorTargetKind::Tendon | SensorTargetKind::LimitedTendon => {
                one(&[("tendon", Object::Tendon)], report)
            }
            SensorTargetKind::SingleJoint
            | SensorTargetKind::BallJoint
            | SensorTargetKind::LimitedJoint => one(&[("joint", Object::Joint)], report),
            _ => one(&[("site", Object::Site)], report),
        },
    }
}

/// The one of these attributes that an element has, if any. `None` if it has several.
#[allow(clippy::option_option, reason = "none of them is no mistake for all elements")]
fn one_of<'a>(
    element: Element<'a>,
    choices: &[(&'static str, Object)],
    is_second: bool,
    report: &mut Report,
) -> Option<Option<Mention<'a>>> {
    let given = choices.iter().filter_map(|(attribute, object)| {
        let name = element.value(attribute).filter(|name| !name.trim().is_empty())?;
        Some(Mention { object: *object, is_second, attribute, name })
    });
    let given: Vec<_> = given.collect();
    if let [first, second, ..] = given[..] {
        let text =
            format!("only one of '{}' and '{}' can be given", first.attribute, second.attribute);
        report.error_at(element, second.attribute, text);
        return None;
    }
    Some(given.first().copied())
}

fn missing(element: Element<'_>, choices: &[(&'static str, Object)], report: &mut Report) {
    let names: Vec<_> = choices.iter().map(|(name, _)| format!("'{name}'")).collect();
    let text = match &names[..] {
        [name] => format!("attribute {name} is missing"),
        names => format!("one of the attributes {} is missing", names.join(", ")),
    };
    report.error(element, text);
}

/// Something that two attributes name: its kind and its name.
fn typed<'a>(
    element: Element<'a>,
    [of, attribute]: [&'static str; 2],
    is_second: bool,
    report: &mut Report,
) -> Option<Mention<'a>> {
    let layers = Layers::only(element);
    if !layers.require(&[of, attribute], report) {
        return None;
    }
    let object = layers.word(of, &OBJECTS, report)?;
    Some(Mention { object, is_second, attribute, name: element.value(attribute)? })
}

/// Says that a sensor is not in the model, and what this changes.
fn left_out(element: Element<'_>, attribute: &str, what: &str, report: &mut Report) {
    let text = format!(
        "{what} not supported, so this sensor is left out; the readings of those after it begin \
         earlier than in MuJoCo"
    );
    report.warn_at(element, attribute, text);
}

/// A sensor of the whole model, such as a clock. An attached model brings its own.
fn of_model<'a>(
    context: &mut Context<'a, '_>,
    source: usize,
    element: Element<'a>,
    kind: SensorKind,
    items: &mut Vec<(Rc<Affixes>, Item<'a>)>,
) {
    let mut around = Some(source);
    while let Some(number) = around {
        let Some(model) = context.sources.get(number) else { break };
        if model.copies_itself {
            let text = "MuJoCo repeats a sensor of the whole model with every copy that \
                        <replicate> or <attach> makes; here it is there once, so the readings \
                        after it begin earlier";
            context.report.warn(element, text);
            break;
        }
        around = model.parent;
    }
    let mut add = |affixes: Rc<Affixes>| {
        let scope = Scope { affixes: Rc::clone(&affixes), ..Scope::new(source) };
        items.push((affixes, Item { element, kind, scope, targets: Vec::new() }));
    };
    if source == 0 {
        add(Rc::default());
        return;
    }
    let models = context.models.iter().filter(|scope| scope.source == source);
    for scope in models.map(|scope| Rc::clone(&scope.affixes)).collect::<Vec<_>>() {
        if !context.count(element) {
            return;
        }
        // It is listed with the suffix of the first copy that brought it.
        add(Rc::new(Affixes { suffix: String::new(), ..(*scope).clone() }));
    }
}

/// The affixes of a copy, those that decide where it stands, and its targets.
type Copy = (Rc<Affixes>, Rc<Affixes>, Vec<Target>);

/// The copies of a sensor: one for each copy of what it measures. With two names, a copy
/// has both, or one of them where the other is outside of it.
fn copies(
    context: &mut Context<'_, '_>,
    source: usize,
    element: Element<'_>,
    mentions: &[Mention<'_>],
) -> Vec<Copy> {
    let mut found: Vec<_> =
        mentions.iter().map(|mention| meant(context, source, element, *mention)).collect();
    // Of a model of which only a part was attached. MuJoCo then takes what has this name
    // around that part.
    if found.iter().any(|meant| !meant.is_empty()) {
        for (found, mention) in found.iter_mut().zip(mentions) {
            if found.is_empty() {
                found.extend(whole(context, *mention));
                if found.is_empty() && source != 0 {
                    let text = "this is not in the part of the model that is attached, so the \
                                sensor is left out, as in MuJoCo";
                    context.report.warn_at(element, mention.attribute, text);
                }
            }
        }
    }
    let affixes = |one: &Meant| Rc::clone(&one.named.affixes);
    let target = |mention: &Mention<'_>, one: &Meant| Target {
        object: mention.object,
        is_second: mention.is_second,
        index: one.named.index,
    };
    match (&found[..], mentions) {
        ([one], [mention]) => {
            one.iter().map(|one| (affixes(one), affixes(one), vec![target(mention, one)])).collect()
        }
        ([first, second], [one, other]) => {
            let mut all = Vec::new();
            let mut is_apart = !first.is_empty() && !second.is_empty();
            for a in first {
                for b in second.iter().filter(|b| belong_together(a, b, source)) {
                    is_apart = false;
                    let (a_affixes, b_affixes) = (affixes(a), affixes(b));
                    let is_inner = a_affixes.letters() > b_affixes.letters();
                    let inner = Rc::clone(if is_inner { &a_affixes } else { &b_affixes });
                    let is_later = a_affixes.copies > b_affixes.copies;
                    let last = if is_later { a_affixes } else { b_affixes };
                    all.push((inner, last, vec![target(one, a), target(other, b)]));
                }
            }
            if is_apart && source == 0 {
                let text = format!(
                    "'{}' and '{}' are the names of copies that <replicate> makes at different \
                     places; use the full names of two copies",
                    one.attribute, other.attribute
                );
                context.report.error(element, text);
            }
            all
        }
        _ => Vec::new(),
    }
}

/// What a name in a file can mean. What was not attached is left out, but the main file
/// must name something that exists.
fn meant(
    context: &mut Context<'_, '_>,
    source: usize,
    element: Element<'_>,
    mention: Mention<'_>,
) -> Vec<Meant> {
    let Mention { object, attribute, name, .. } = mention;
    let names = &context.names;
    let written = names.copies(object.kind(), source, name);
    let copies: Vec<_> = written
        .iter()
        .filter_map(|copy| names.get(object.kind(), copy))
        .map(|named| Meant { named: named.clone(), is_full: false })
        .collect();
    if !copies.is_empty() || source != 0 {
        return copies;
    }
    if !written.is_empty() {
        let text = format!(
            "the {} '{name}' has no effect, see its own warning, so this sensor is left out",
            object.kind()
        );
        context.report.warn_at(element, attribute, text);
        return Vec::new();
    }
    let full = whole(context, mention);
    if full.is_none() {
        // Says what is wrong.
        context.names.find(object.kind(), name, element, attribute, context.report);
    }
    full.into_iter().collect()
}

/// What has exactly this name in the whole model.
fn whole(context: &Context<'_, '_>, mention: Mention<'_>) -> Option<Meant> {
    let (kind, name) = (mention.object.kind(), mention.name);
    if kind == Kind::Body && name == "world" {
        return Some(Meant::full(0, context.sources[0].document.root().place().clone()));
    }
    let named = context.names.get(kind, name)?;
    Some(Meant::full(named.index, named.place.clone()))
}

fn add<'a>(
    context: &mut Context<'a, '_>,
    item: &Item<'a>,
    handles: &[BodyHandle],
    joints: &[JointPlace],
) {
    let Item { element, kind, scope, .. } = item;
    let errors = context.report.errors();
    let layers = Layers::only(*element);
    let timing = timing(*element, &layers, context.report);
    let (cutoff, range) = cutoff(*element, &layers, *kind, context.report);
    let Some(mut target) = target(context, item, handles, joints) else { return };
    if let SensorTargetSpec::Between { reach, .. } = &mut target {
        *reach = cutoff;
    }
    if !context.has_sensors {
        return;
    }
    let number = context.builder.sensors().len();
    let name = context.names.add(Kind::Sensor, *element, scope, number, context.report);
    context.origins.sensors.push(Origin::new(*element, errors, context.report));
    context.builder.add_sensor(SensorSpec {
        name,
        kind: *kind,
        target,
        errors: SensorErrors { range, ..SensorErrors::default() },
        timing,
    });
}

/// What a sensor is attached to. `None` if that cannot be simulated, which was reported.
fn target(
    context: &mut Context<'_, '_>,
    item: &Item<'_>,
    handles: &[BodyHandle],
    joints: &[JointPlace],
) -> Option<SensorTargetSpec> {
    let Item { element, kind, targets, .. } = item;
    let find = |is_second| targets.iter().find(|target| target.is_second == is_second).copied();
    let (first, second) = (find(false), find(true));
    let kind = kind.info().target;
    if kind == SensorTargetKind::Model {
        return Some(SensorTargetSpec::Model);
    }
    let mut object = |target: Option<Target>| {
        let Some(target) = target else { return Some(SensorObjectSpec::Anything) };
        object(context, *element, target, handles)
    };
    match kind {
        SensorTargetKind::Contact => {
            let (first, second) = (object(first)?, object(second)?);
            return Some(SensorTargetSpec::Contact { first, second });
        }
        SensorTargetKind::Between => {
            let (first, second) = (object(first)?, object(second)?);
            return Some(SensorTargetSpec::Between { first, second, reach: 0.0 });
        }
        _ => {}
    }
    let first = first?;
    Some(match kind {
        SensorTargetKind::Body => SensorTargetSpec::Body(*handles.get(first.index)?),
        SensorTargetKind::Actuator => {
            let law = context.builder.actuators().get(first.index).map(|actuator| &actuator.law);
            if matches!(law, Some(Law::Orientation(_))) {
                let text = "an 'orientation' actuator turns about three axes. This sensor shows \
                            only one number, for the axis of the whole turn, and MuJoCo shows three";
                context.report.warn_at(*element, "actuator", text);
            }
            SensorTargetSpec::Actuator(first.index)
        }
        SensorTargetKind::Tendon | SensorTargetKind::LimitedTendon => {
            SensorTargetSpec::Tendon(first.index)
        }
        SensorTargetKind::SingleJoint
        | SensorTargetKind::BallJoint
        | SensorTargetKind::LimitedJoint => {
            let &(body, joint, _) = joints.get(first.index)?;
            SensorTargetSpec::Joint { body, joint }
        }
        SensorTargetKind::Zone => {
            SensorTargetSpec::Zone(zone(context, *element, first.index, handles)?)
        }
        _ => {
            let site = mount(context, *element, first, handles)?;
            match second {
                Some(second) if kind == SensorTargetKind::SiteInZone => {
                    let zone = zone(context, *element, second.index, handles)?;
                    SensorTargetSpec::SiteInZone { site, zone }
                }
                Some(second) => {
                    let reference = Some(mount(context, *element, second, handles)?);
                    SensorTargetSpec::Site { site, reference }
                }
                None => SensorTargetSpec::Site { site, reference: None },
            }
        }
    })
}

/// The shapes that a sensor for contacts or distances watches.
fn object(
    context: &mut Context<'_, '_>,
    element: Element<'_>,
    Target { object, index, .. }: Target,
    handles: &[BodyHandle],
) -> Option<SensorObjectSpec> {
    Some(match object {
        // Without a number it has a warning or a mistake of its own.
        Object::Geom => SensorObjectSpec::Shape((*context.solids.shapes.get(index)?)?),
        Object::Site => SensorObjectSpec::Zone(zone(context, element, index, handles)?),
        Object::Subtree => SensorObjectSpec::Subtree(*handles.get(index)?),
        _ => SensorObjectSpec::Body(*handles.get(index)?),
    })
}

/// The volume of a site.
fn zone(
    context: &mut Context<'_, '_>,
    element: Element<'_>,
    site: usize,
    handles: &[BodyHandle],
) -> Option<ZoneSpec> {
    let place = context.mount(site, handles)?;
    let kind = context.scene.sites.get(site)?.kind;
    match contact::solid(context, &kind) {
        Ok(solid) => Some(ZoneSpec { place, solid }),
        Err(problem) => {
            let text = format!("the mesh of this site has no volume: its vertices {problem}");
            context.report.error(element, text);
            None
        }
    }
}

/// Where the thing is that a sensor is attached to.
fn mount(
    context: &mut Context<'_, '_>,
    element: Element<'_>,
    Target { object, index, is_second }: Target,
    handles: &[BodyHandle],
) -> Option<MountSpec> {
    let (body, position, attitude) = match object {
        Object::Site => return context.mount(index, handles),
        Object::Geom => {
            let Shape { body, position, attitude, .. } = *context.scene.shapes.get(index)?;
            (body, position, attitude)
        }
        Object::Camera => {
            let Camera { body, position, attitude, aim, .. } = *context.scene.cameras.get(index)?;
            if aim != Aim::Fixed {
                let attribute = if is_second { "refname" } else { "objname" };
                let what = "sensors at cameras that follow something are";
                left_out(element, attribute, what, context.report);
                return None;
            }
            (body, position, attitude)
        }
        Object::Inertia => {
            let mass = context.builder.body_mut(*handles.get(index)?).map(|body| body.mass);
            // That of the world is at its origin.
            let mass = mass.unwrap_or_default();
            (index, mass.center, mass.attitude)
        }
        _ => (index, Vec3::ZERO, Quat::IDENTITY),
    };
    Some(MountSpec { body: *handles.get(body)?, position, attitude })
}

/// `interval`, `delay`, `nsample` and `interp`.
fn timing(element: Element<'_>, layers: &Layers<'_>, report: &mut Report) -> SensorTiming {
    const WORDS: [(&str, Interpolation); 3] = [
        ("zoh", Interpolation::Hold),
        ("linear", Interpolation::Linear),
        ("cubic", Interpolation::Cubic),
    ];
    const MOST: i32 = 1 << 24;
    let [period, phase] = layers.some_numbers("interval", [0.0; 2], report);
    let delay = layers.number("delay", report).unwrap_or(0.0);
    let samples = layers.integer("nsample", report).unwrap_or(0);
    let interpolation = layers.word("interp", &WORDS, report).unwrap_or_default();
    let mut mistake = |name: &str, text: &str| report.error_at(element, name, text);
    if period < 0.0 {
        mistake("interval", "the period, the first number of 'interval', must not be negative");
    } else if phase > 0.0 || (period > 0.0 && phase <= -period) {
        let text = "the phase, the second number of 'interval', must be above minus the period, \
                    and at most 0";
        mistake("interval", text);
    }
    if delay < 0.0 {
        mistake("delay", "'delay' must not be negative");
    }
    if !(0..=MOST).contains(&samples) {
        mistake("nsample", "'nsample' must be from 0 to 16777216");
    } else if samples == 0 && delay > 0.0 {
        mistake("delay", "a 'delay' also needs 'nsample', the number of readings that it keeps");
    } else if samples == 0 && period > 0.0 {
        let text = "without 'nsample', 'interval' has no effect, as in MuJoCo: the sensor \
                    measures in every step";
        report.warn_at(element, "interval", text);
    }
    if samples <= 0 {
        return SensorTiming::default();
    }
    SensorTiming {
        period,
        phase: if period > 0.0 { phase } else { 0.0 },
        delay,
        interpolation,
        history: usize::try_from(samples).ok(),
    }
}

/// `cutoff`, and the range of the readings that follows from it. Nothing else changes a
/// reading in MuJoCo.
fn cutoff(
    element: Element<'_>,
    layers: &Layers<'_>,
    kind: SensorKind,
    report: &mut Report,
) -> (f64, Option<Range<f64>>) {
    let mut number = |name: &str| {
        let value = layers.number(name, report).unwrap_or(0.0);
        if value < 0.0 {
            report.error_at(element, name, format!("'{name}' must not be negative"));
        }
        value.max(0.0)
    };
    let (noise, cutoff) = (number("noise"), number("cutoff"));
    if noise > 0.0 {
        let text = "MuJoCo only stores 'noise', and it has no effect here either; the element \
                    <sensor_errors> of the aerial block adds noise to a sensor";
        report.warn_at(element, "noise", text);
    }
    if cutoff == 0.0 {
        return (cutoff, None);
    }
    let lower = match (kind, kind.info().form) {
        // For these it is only how far the engine looks.
        (SensorKind::DistanceDirection | SensorKind::DistancePoints, _) => None,
        (SensorKind::Contact(_), _) => {
            let text = "'cutoff' has no effect on contacts, as in MuJoCo";
            report.warn_at(element, "cutoff", text);
            None
        }
        (_, SensorForm::Numbers | SensorForm::Vectors) => Some(-cutoff),
        (_, SensorForm::Distances) => Some(f64::NEG_INFINITY),
        (_, SensorForm::Direction | SensorForm::Attitude) => {
            let text = "a direction or attitude cannot have a 'cutoff'";
            report.error_at(element, "cutoff", text);
            None
        }
    };
    (cutoff, lower.map(|lower| Range { lower, upper: cutoff }))
}
