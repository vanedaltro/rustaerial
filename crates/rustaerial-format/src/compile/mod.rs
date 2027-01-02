//! The second stage: from the description to the compiled model.
//!
//! Each file here has one area. They run in the order of [`compile`], so that
//! names are known before others refer to them. A mistake never stops them:
//! what is wrong is reported and replaced by its default, so that one run finds
//! everything.

mod actuators;
mod assets;
pub(crate) mod attach;
mod bodies;
mod contact;
mod copies;
mod equalities;
mod joints;
mod keyframes;
mod mass;
mod options;
mod replicate;
mod sensors;
mod shapes;
mod sites;
mod tendons;
mod tuning;
mod views;

use std::collections::HashMap;
use std::rc::Rc;

use rustaerial_model::air::AirPart;
use rustaerial_model::scene::Scene;
use rustaerial_model::scene::Site;
use rustaerial_model::{
    BodyHandle, BuildError, Element as Part, JointKind, ModelBuilder, MountSpec,
};
use rustaerial_sim::multirotor;
use tuning::Tuning;

use crate::aerial;
use crate::defaults::{ClassId, Classes};
use crate::document::{Document, Element};
use crate::files::Files;
use crate::memory::{self, reserve};
use crate::names::{Affixes, Names};
use crate::paths;
use crate::pose::Pose;
use crate::report::{Message, Place, Report};
use crate::settings::Settings;
use crate::value::Layers;

/// How many elements a compiled model may have. `replicate` can ask for any
/// number with a few letters.
const MAX_ELEMENTS: usize = 1_000_000;

/// How many default elements may act on all elements together. Each copy of an
/// element reads its defaults again.
const MAX_LAYERS: usize = 10_000_000;

/// One model file with its includes. The main file is the first, and the others
/// are those of `<asset><model>`.
pub(crate) struct Source<'a> {
    pub document: &'a Document,
    /// Its name in the source `parent`. The main file has neither.
    pub name: &'a str,
    pub parent: Option<usize>,
    /// The folder of the file, for the files that it names.
    pub folder: &'a str,
    pub settings: Settings,
    pub classes: Classes<'a>,
    /// Whether a `replicate` or `attach` copies a part of this file.
    pub copies_itself: bool,
}

impl<'a> Source<'a> {
    fn new(document: &'a Document, report: &mut Report) -> Self {
        let folder = paths::folder(&document.root().place().file);
        let settings = Settings::read(document, report);
        let classes = Classes::read(document, report);
        let copies_itself = document.elements().any(|element| match element.name() {
            "replicate" => true,
            "attach" => element.value("model").is_none(),
            _ => false,
        });
        Self { document, name: "", parent: None, folder, settings, classes, copies_itself }
    }

    /// The elements in all sections with this name.
    pub(crate) fn section<'n>(
        &self,
        name: &'n str,
    ) -> impl Iterator<Item = Element<'a>> + use<'a, 'n> {
        self.document.root().children_named(name).flat_map(|section| section.children())
    }
}

/// What is around an element and changes what it means.
#[derive(Clone, Debug)]
pub(crate) struct Scope {
    /// The number of its [`Source`].
    pub source: usize,
    /// The class of elements that name none.
    pub class: ClassId,
    /// What copying adds to names.
    pub affixes: Rc<Affixes>,
    /// Where the innermost `frame` is in the body.
    pub frame: Pose,
}

impl Scope {
    /// The outermost scope of a file.
    pub(crate) fn new(source: usize) -> Self {
        let affixes = Rc::default();
        Self { source, class: ClassId::MAIN, affixes, frame: Pose::HERE }
    }
}

/// The body of a joint, its number among those of the body, and its kind.
pub(crate) type JointPlace = (BodyHandle, usize, JointKind);

/// What all areas share.
pub(crate) struct Context<'a, 'c> {
    pub sources: &'c [Source<'a>],
    pub files: &'c dyn Files,
    pub report: &'c mut Report,
    /// Collects what the engine simulates.
    pub builder: ModelBuilder,
    /// Collects the rest. Elements get the next free number in their list.
    pub scene: Scene,
    pub names: Names,
    /// What depends on the inertia of the whole model.
    pub tuning: Tuning,
    /// Of each shape in the scene, until `contact` adds those that can touch something.
    pub candidates: Vec<contact::Candidate<'a>>,
    /// The groups of actuators that do nothing.
    pub disabled_groups: Vec<i32>,
    /// Whether there are actuators that we do not simulate. They may have other
    /// numbers of control values and activations in MuJoCo.
    pub has_other_actuators: bool,
    /// The shapes of the scene that are in the builder, for what refers to them.
    pub solids: contact::Solids,
    /// Whether there are sensors. A flag can leave them out.
    pub has_sensors: bool,
    /// The attached models: which source each is, and what it adds to names.
    pub models: Vec<Scope>,
    /// Where the parts of the builder come from.
    pub origins: Origins,
    /// How many elements were made.
    elements: usize,
    /// How many defaults act on them.
    layers: usize,
}

impl<'a> Context<'a, '_> {
    /// An element with its defaults.
    pub(crate) fn layers(&mut self, element: Element<'a>, scope: &Scope) -> Layers<'a> {
        let layers = self.sources[scope.source].classes.layers(element, scope.class, self.report);
        self.limited(layers, element)
    }

    /// Counts the defaults of an element. After too many it gets no more.
    pub(crate) fn limited(&mut self, layers: Layers<'a>, element: Element<'a>) -> Layers<'a> {
        let had_room = self.layers <= MAX_LAYERS;
        self.layers += layers.elements().len() - 1;
        if self.layers <= MAX_LAYERS {
            return layers;
        }
        if had_room {
            let text = format!("more than {MAX_LAYERS} defaults act on the elements of the model");
            self.report.error(element, text);
        }
        Layers::only(element)
    }

    /// Counts an element, and says whether there may be one more. Whatever makes
    /// elements stops when there may not.
    pub(crate) fn count(&mut self, element: Element<'_>) -> bool {
        if self.elements < MAX_ELEMENTS
            && let Err(problem) = reserve(self.files, 1, memory::of_element(element.name()))
        {
            self.report.error(element, problem);
            // As if there were too many, but that was said now.
            self.elements = MAX_ELEMENTS + 1;
            return false;
        }
        self.elements += 1;
        if self.elements == MAX_ELEMENTS + 1 {
            let text = format!("the model has more than {MAX_ELEMENTS} elements");
            self.report.error(element, text);
        }
        self.elements <= MAX_ELEMENTS
    }

    /// The handles of all bodies by their numbers, the world first.
    pub(crate) fn body_handles(&self) -> Vec<BodyHandle> {
        let bodies = self.builder.bodies().map(|(body, _)| body);
        [BodyHandle::WORLD].into_iter().chain(bodies).collect()
    }

    /// All joints by their numbers.
    pub(crate) fn joints(&self) -> Vec<JointPlace> {
        let bodies = self.builder.bodies();
        bodies
            .flat_map(|(handle, body)| {
                body.joints.iter().enumerate().map(move |(joint, spec)| (handle, joint, spec.kind))
            })
            .collect()
    }

    /// Where a site is. `handles` are those of [`body_handles`](Self::body_handles).
    pub(crate) fn mount(&self, site: usize, handles: &[BodyHandle]) -> Option<MountSpec> {
        let Site { body, position, attitude, .. } = *self.scene.sites.get(site)?;
        Some(MountSpec { body: *handles.get(body)?, position, attitude })
    }
}

/// The places of the parts of a [`ModelBuilder`], for its mistakes.
#[derive(Default)]
pub(crate) struct Origins {
    options: Option<Origin>,
    /// Without the world.
    bodies: Vec<BodyOrigin>,
    pub actuators: Vec<Origin>,
    pub rotors: Vec<Origin>,
    pub batteries: Vec<Origin>,
    pub drags: Vec<Origin>,
    pub aircraft: Vec<Origin>,
    pub controllers: Vec<Origin>,
    pub shapes: Vec<Origin>,
    pub pairs: Vec<Origin>,
    pub sensors: Vec<Origin>,
    pub equalities: Vec<Origin>,
    pub tendons: Vec<Origin>,
    pub air: HashMap<AirPart, Origin>,
}

#[derive(Clone)]
pub(crate) struct Origin {
    place: Place,
    element: String,
    /// Whether it has mistakes that are reported already. More would only follow
    /// from them.
    pub has_errors: bool,
}

struct BodyOrigin {
    body: Origin,
    joints: Vec<Origin>,
}

impl Origin {
    /// `errors` is how many there were before the element was read.
    pub(crate) fn new(element: Element<'_>, errors: usize, report: &Report) -> Self {
        Self {
            place: element.place().clone(),
            element: element.name().to_owned(),
            has_errors: report.errors() > errors,
        }
    }
}

impl Origins {
    fn of(&self, part: Part) -> Option<&Origin> {
        let body = |number: usize| self.bodies.get(number.checked_sub(1)?);
        match part {
            Part::Options => self.options.as_ref(),
            Part::Joint { body: number, joint } => body(number)?.joints.get(joint),
            Part::Actuator(number) => self.actuators.get(number),
            Part::Body(number) | Part::Ellipsoid { body: number, .. } => Some(&body(number)?.body),
            Part::Rotor(number) => self.rotors.get(number),
            Part::Battery(number) => self.batteries.get(number),
            Part::Drag(number) => self.drags.get(number),
            Part::Aircraft(number) => self.aircraft.get(number),
            Part::Controller(number) => self.controllers.get(number),
            Part::Shape(number) => self.shapes.get(number),
            Part::Pair(number) => self.pairs.get(number),
            Part::Sensor(number) => self.sensors.get(number),
            Part::Equality(number) => self.equalities.get(number),
            Part::Tendon(number) => self.tendons.get(number),
            Part::Air(part) => self.air.get(&part),
            // The reader checks all that the builder does.
            Part::Exclusion(_) | Part::HeightField(_) => None,
        }
    }

    fn report(&self, error: &BuildError, main: &Place, report: &mut Report) {
        let message = match self.of(error.element()) {
            Some(origin) if origin.has_errors => return,
            Some(origin) => {
                Message::error(origin.place.clone(), error.problem()).about(&origin.element)
            }
            None => Message::error(main.clone(), error.to_string()),
        };
        report.add(message);
    }
}

/// Compiles a description. What is returned has no meaning if there are errors
/// in the report.
pub(crate) fn compile(
    main: &Document,
    files: &dyn Files,
    report: &mut Report,
) -> (ModelBuilder, Scene) {
    let checked = |document, report: &mut Report| attach::checked(document, files, report);
    let attached = attach::read_models(main, files, checked, report);
    let mut sources = vec![Source::new(main, report)];
    for model in &attached {
        let (name, parent) = (model.name.as_str(), Some(model.parent));
        sources.push(Source { name, parent, ..Source::new(&model.document, report) });
    }
    let name = main.root().value("model").unwrap_or("MuJoCo Model");
    let mut context = Context {
        sources: &sources,
        files,
        report,
        builder: ModelBuilder::new(),
        scene: Scene { name: name.to_owned(), ..Scene::default() },
        names: Names::default(),
        tuning: Tuning::default(),
        candidates: Vec::new(),
        disabled_groups: Vec::new(),
        has_other_actuators: false,
        solids: contact::Solids::default(),
        has_sensors: true,
        models: Vec::new(),
        origins: Origins::default(),
        elements: 0,
        layers: 0,
    };
    check_defaults(&mut context);
    options::compile(&mut context);
    views::headlight(&mut context);
    bodies::compile(&mut context);
    contact::compile(&mut context);
    tendons::compile(&mut context);
    equalities::compile(&mut context);
    actuators::compile(&mut context);
    tuning::compile(&mut context);
    options::apply_flags(&mut context);
    sensors::compile(&mut context);
    aerial::compile(&mut context);
    keyframes::compile(&mut context);

    let Context { builder, scene, origins, report, .. } = context;
    for problem in builder.problems::<f64>() {
        origins.report(&problem, main.root().place(), report);
    }
    // Whether rotors can carry a vehicle shows only with all that the model has. That can take
    // long, so `files` can end it.
    if !builder.controllers().is_empty()
        && !report.has_errors()
        && crate::memory::reserve_build(files, &builder).is_ok()
        && let Ok(model) = builder.build::<f64>()
        && crate::memory::reserve_copy(files, &model).is_ok()
        && let Err(problem) = multirotor::check(&model, &|| reserve(files, 0, 0))
    {
        origins.report(&problem, main.root().place(), report);
    }
    (builder, scene)
}

/// Reads the values of all default elements, which also must be right if nothing
/// uses them.
fn check_defaults(context: &mut Context<'_, '_>) {
    let sources = context.sources;
    for source in sources {
        for element in source.classes.elements() {
            let layers = Layers::only(element);
            match element.name() {
                "joint" => joints::check_default(&layers, source, context.report),
                "geom" => shapes::check_default(&layers, source, context.report),
                "site" => sites::check_default(&layers, source, context.report),
                "camera" | "light" => views::check_default(&layers, source, context.report),
                "pair" => contact::check_default(&layers, context.report),
                "mesh" | "texture" | "material" => assets::check_default(&layers, context.report),
                "equality" => equalities::check_default(&layers, context.report),
                "tendon" => tendons::check_default(&layers, source, context.report),
                // They give a warning, and nothing reads them.
                "flex" => {}
                _ => actuators::check_default(&layers, context.report),
            }
        }
    }
}
