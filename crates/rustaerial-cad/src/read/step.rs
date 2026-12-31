//! STEP, by `rustscape-step`. This is the only file that knows it.
//!
//! What it cannot read is listed in `openspec/changes/add-cad-import/rustscape-step.md`.

use std::collections::HashMap;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, OnceLock};
use std::thread;

use rustaerial_math::{Frame, Mat3};
use rustscape_step as step;
use step::{Model, SiteKind, Solid};

use super::{cancelled, file_name, vector};
use crate::mass::from_rustscape as mass;
use crate::mesh::from_mesh as surface;
use crate::names::{self, Names};
use crate::{
    Assembly, CadError, Confidence, Feature, FeatureKind, Format, JointHint, JointKind, Note, Part,
    Settings, Shape, UnitSource, Watch,
};

/// How deep parts can be in each other.
const DEPTH: usize = 64;

/// The most solids that may need too much computing. Each of them takes some seconds,
/// so a file with thousands would take hours.
const TOO_HARD: usize = 50;

/// The most notes about what is not a solid. Some files have one for each line of a drawing.
const NOTES: usize = 20;

pub(super) fn read(
    name: &str,
    bytes: &[u8],
    settings: &Settings,
    watch: &Watch,
) -> Result<Assembly, CadError> {
    let chosen = settings.unit.as_ref().filter(|unit| unit.confirmed).map(|unit| unit.length);
    let limits = step::Limits {
        bytes: settings.limits.bytes,
        work: settings.limits.work,
        length_unit: chosen.map(crate::Unit::metres),
    };
    let own = |message: &str| message.replace(&format!("`{name}`: "), "");
    let model = Model::read_with(name, bytes, &limits).map_err(|error| {
        let help = if error.code.as_deref() == Some("step-incomplete") && chosen.is_none() {
            Some("give it as 'length' in the 'unit' of the settings".into())
        } else {
            error.help
        };
        CadError { help, ..CadError::new(name, own(&error.message)) }
    })?;
    let mut assembly = Assembly {
        file: file_name(name).to_owned(),
        format: Format::Step,
        unit: chosen.map_or(UnitSource::File, UnitSource::Chosen),
        parts: Vec::new(),
        shapes: Vec::new(),
        joints: Vec::new(),
        notes: Vec::new(),
    };
    let left_out = model.warnings();
    let shown = left_out.iter().take(NOTES).map(|warning| Note::new(own(&warning.message)));
    assembly.notes.extend(shown);
    if left_out.len() > NOTES {
        let text =
            format!("{} more things are no solids and were left out", left_out.len() - NOTES);
        assembly.notes.push(Note::new(text));
    }

    let bodies = tree(name, &model, settings.limits.parts, &mut assembly)?;
    let solids: Vec<&Solid> = model.parts().iter().flat_map(step::Part::solids).collect();
    let results = measure(name, &solids, settings.limits.triangles, watch)?;
    for (index, result) in results.into_iter().enumerate() {
        let user = assembly.parts.iter().find(|part| part.shape == Some(index));
        if let Some(part) = user {
            let path = part.path.clone();
            assembly.notes.extend(result.problems.iter().map(|text| Note::of(&path, text)));
        }
        assembly.shapes.push(Arc::new(result.shape));
    }
    // Only now, because all of this needs the measured solids.
    let mut known: HashMap<usize, Arc<[Feature]>> = HashMap::new();
    for Body { index, part } in &bodies {
        let own = known.entry(*part).or_insert_with(|| features(&model.parts()[*part]));
        assembly.parts[*index].features = Arc::clone(own);
    }
    joints(model, &bodies, &mut assembly);
    Ok(assembly)
}

/// A part of the file that is still to be put into the tree.
struct Open {
    part: usize,
    parent: Option<usize>,
    /// Where the names of the parts in it begin.
    prefix: String,
    name: String,
    frame: Frame<f64>,
    depth: usize,
}

/// A part with solids.
struct Body {
    /// Its place in the assembly.
    index: usize,
    /// Its place in the file.
    part: usize,
}

/// Fills the list of parts. Returns those that have solids in the file, in the order in
/// which `rustscape-step` counts its bodies.
fn tree(
    name: &str,
    model: &Model,
    most: usize,
    assembly: &mut Assembly,
) -> Result<Vec<Body>, CadError> {
    let parts = model.parts();
    // The number of the first solid of each part in the list of all solids.
    let mut first = Vec::with_capacity(parts.len());
    let mut count = 0;
    for part in parts {
        first.push(count);
        count += part.solids().len();
    }
    let mut taken = Names::default();
    let mut bodies = Vec::new();
    let mut open: Vec<Open> = Vec::new();
    let too_many = || {
        let text = format!("has more than {most} parts, or they are in each other too deep");
        CadError::new(name, text).help("raise 'parts' in the 'limits' of the settings")
    };
    for part in model.roots().into_iter().rev() {
        let name = names::of_part(parts[part].name(), "part");
        let (prefix, frame) = (String::new(), Frame::IDENTITY);
        open.push(Open { part, parent: None, prefix, name, frame, depth: 0 });
    }
    // The only part around all others says nothing in a path.
    let has_one_root = open.len() == 1;
    while let Some(own) = open.pop() {
        let part = &parts[own.part];
        let path = taken.once(&format!("{}{}", own.prefix, own.name), "#");
        let is_hidden = has_one_root && own.parent.is_none();
        let prefix = if is_hidden { String::new() } else { format!("{path}/") };
        let index = assembly.parts.len();
        let solids = part.solids();
        if !solids.is_empty() {
            bodies.push(Body { index, part: own.part });
        }
        assembly.parts.push(Part {
            name: own.name,
            path,
            parent: own.parent,
            frame: own.frame,
            shape: (solids.len() == 1).then_some(first[own.part]),
            features: Arc::default(),
        });
        // Many programs write everything as one part with many solids, which somebody may
        // want to tell apart.
        for (number, solid) in solids.iter().enumerate().filter(|_| solids.len() > 1) {
            let name = names::of_part(solid.name(), "solid");
            assembly.parts.push(Part {
                path: taken.once(&format!("{prefix}{name}"), "#"),
                name,
                parent: Some(index),
                frame: own.frame,
                shape: Some(first[own.part] + number),
                features: Arc::default(),
            });
        }
        let waiting = open.len() + part.children().len();
        if assembly.parts.len() + waiting > most || own.depth > DEPTH {
            return Err(too_many());
        }
        for child in part.children().iter().rev() {
            // Some programs make up names for the uses of a part.
            let says_nothing = !child.name.contains(char::is_alphabetic)
                || child.name.starts_with("NAUO")
                || child.name.starts_with("=>");
            let name = if says_nothing { parts[child.part].name() } else { &child.name };
            open.push(Open {
                part: child.part,
                parent: Some(index),
                prefix: prefix.clone(),
                name: names::of_part(name, "part"),
                frame: own.frame * frame(&child.frame),
                depth: own.depth + 1,
            });
        }
    }
    Ok(bodies)
}

fn frame(own: &rustscape_multibody::Frame) -> Frame<f64> {
    let [x, y, z] = own.rotation.map(vector);
    Frame { rotation: Mat3::from_rows(x, y, z), position: vector(own.position) }
}

/// None if a solid of the part cannot be used, which [`measure`] says.
fn features(part: &step::Part) -> Arc<[Feature]> {
    let sites = part.sites().unwrap_or_default();
    let known = sites.into_iter().filter_map(|site| {
        let kind = match site.kind {
            SiteKind::Hole => FeatureKind::Hole,
            SiteKind::Pin => FeatureKind::Pin,
            SiteKind::Flat => FeatureKind::Flat,
            _ => return None,
        };
        let step::Site { radius, length, area, .. } = site;
        Some(Feature { kind, frame: frame(&site.frame), radius, length, area })
    });
    known.collect()
}

/// A shape, and what is wrong with it.
struct Measured {
    shape: Shape,
    problems: Vec<String>,
    is_too_hard: bool,
}

/// Finds volume and triangles of all solids, on all processors. The result does not depend
/// on their number.
fn measure(
    name: &str,
    solids: &[&Solid],
    triangles: usize,
    watch: &Watch,
) -> Result<Vec<Measured>, CadError> {
    let results: Vec<OnceLock<Measured>> = solids.iter().map(|_| OnceLock::new()).collect();
    let (next, hard, made) = (AtomicUsize::new(0), AtomicUsize::new(0), AtomicUsize::new(0));
    let too_many =
        || hard.load(Ordering::Relaxed) > TOO_HARD || made.load(Ordering::Relaxed) > triangles;
    let work = || {
        while !watch.is_cancelled() && !too_many() {
            let index = next.fetch_add(1, Ordering::Relaxed);
            let Some(solid) = solids.get(index) else { break };
            let result = shape(solid);
            hard.fetch_add(usize::from(result.is_too_hard), Ordering::Relaxed);
            let count = result.shape.surface.as_ref().map_or(0, |own| own.triangles.len());
            made.fetch_add(count, Ordering::Relaxed);
            let _ = results[index].set(result);
            watch.advance();
        }
    };
    watch.begin(solids.len());
    let threads = thread::available_parallelism().map_or(1, usize::from).min(solids.len());
    thread::scope(|scope| {
        for _ in 1..threads {
            // Without another thread this one does it all.
            let _ = thread::Builder::new().spawn_scoped(scope, work);
        }
        work();
    });
    if watch.is_cancelled() {
        return Err(cancelled(name));
    }
    if hard.into_inner() > TOO_HARD {
        let text = format!("more than {TOO_HARD} solids need more computing than is allowed");
        return Err(CadError::new(name, text).help("leave out small parts such as screws"));
    }
    if made.into_inner() > triangles {
        let text = format!("its shapes have more than {triangles} triangles");
        return Err(
            CadError::new(name, text).help("raise 'triangles' in the 'limits' of the settings")
        );
    }
    Ok(results.into_iter().filter_map(OnceLock::into_inner).collect())
}

fn shape(solid: &Solid) -> Measured {
    let mesh = solid.mesh(None);
    let mut volume = solid.mass_properties(1.0).map(|found| mass(&found));
    let is_too_hard = [volume.as_ref().err(), mesh.as_ref().err()]
        .iter()
        .flatten()
        .any(|error| error.code.as_deref() == Some("step-limit"));
    // The message begins with the name of the solid, which the note has already.
    let own = format!("the solid `{}`: ", solid.name());
    let plain = |message: &str| message.replace(&own, "");
    let mut problems = Vec::new();
    // The triangles are closed too, and their volume is only a little less exact.
    if let (Err(error), Ok(mesh)) = (&volume, &mesh)
        && let Ok(found) = mesh.mass_properties(1.0)
    {
        let why = plain(&error.message);
        problems.push(format!("its volume is that of its triangles, because {why}"));
        volume = Ok(mass(&found));
    }
    match (&volume, &mesh) {
        (Err(first), Err(second)) if first.message == second.message => {
            let why = plain(&first.message);
            problems.push(format!("has no known volume and cannot be shown: {why}"));
        }
        _ => {
            let volume = volume.as_ref().err().map(|error| ("has no known volume", error));
            let mesh = mesh.as_ref().err().map(|error| ("cannot be shown", error));
            for (what, error) in [volume, mesh].into_iter().flatten() {
                problems.push(format!("{what}: {}", plain(&error.message)));
            }
        }
    }
    let color = solid.colour().or_else(|| {
        // Some programs colour the faces instead. The largest one decides.
        let faces = solid.faces().ok()?;
        let colored = faces.iter().filter(|face| face.colour.is_some());
        colored.max_by(|a, b| a.area.total_cmp(&b.area))?.colour
    });
    let shape = Shape {
        name: names::of_part(solid.name(), "solid"),
        color,
        surface: mesh.ok().as_ref().and_then(surface),
        volume: volume.ok(),
    };
    Measured { shape, problems, is_too_hard }
}

/// The joints that pins, holes and flat faces suggest.
fn joints(model: Model, bodies: &[Body], assembly: &mut Assembly) {
    // It counts the same parts in the same order, or gives up on very large files.
    let Ok(uses) = step::Assembly::new(model) else { return };
    if uses.bodies().len() != bodies.len() {
        return;
    }
    for own in uses.propose().proposals {
        let kind = match own.kind {
            step::JointKind::Revolute => JointKind::Hinge,
            step::JointKind::Prismatic => JointKind::Slide,
            // A sleeve is no joint of a vehicle, and a seat does not move.
            _ => continue,
        };
        let confidence = match own.confidence {
            step::Confidence::Low => Confidence::Low,
            step::Confidence::Medium => Confidence::Medium,
            step::Confidence::High => Confidence::High,
        };
        let parts = own.sides.each_ref().map(|side| bodies[side.body].index);
        // The reason uses names of its own for the bodies.
        let mut reason = own.reason;
        for (side, part) in own.sides.iter().zip(parts) {
            let called = format!("`{}`", uses.bodies()[side.body].name);
            reason = reason.replace(&called, &format!("'{}'", assembly.parts[part].path));
        }
        let frame = assembly.parts[parts[0]].frame * frame(&own.sides[0].frame);
        assembly.joints.push(JointHint { kind, parts, frame, confidence, reason });
    }
}
