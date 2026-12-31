//! `attach`, and the models that it takes bodies from.

use std::collections::HashMap;
use std::rc::Rc;

use super::bodies::{Item, Level, Part, Tree, add_body, in_frame, tree_of};
use super::{Context, Scope};
use crate::document::{Document, Element};
use crate::files::{Files, why_missing};
use crate::known::MUJOCO;
use crate::names::{Affixes, Kind};
use crate::report::Report;
use crate::{check, include, paths, urdf};

/// How many models may be attached to each other in a chain, and how many there
/// may be. A file that names itself would never end.
const MAX_DEPTH: usize = 50;
const MAX_MODELS: usize = 1000;

/// The file of an `<asset><model>`.
pub(crate) struct Attached {
    pub document: Document,
    /// The name by which `attach` refers to it.
    pub name: String,
    /// The number of the [`Source`](super::Source) that names it.
    pub parent: usize,
}

/// Reads the files of `<asset><model>`, also those that these files name. The
/// main file is source 0, and these are the ones after it. `prepare` can change or
/// refuse each of them.
pub(crate) fn read_models(
    main: &Document,
    files: &dyn Files,
    prepare: impl Fn(Document, &mut Report) -> Option<Document>,
    report: &mut Report,
) -> Vec<Attached> {
    let mut models: Vec<Attached> = Vec::new();
    let mut depths = vec![0];
    let mut next = 0;
    while next < depths.len() {
        let document = if next == 0 { main } else { &models[next - 1].document };
        let sections = document.root().children_named("asset");
        let elements = sections.flat_map(|section| section.children_named("model"));
        let mut found = Vec::new();
        for element in elements {
            if depths[next] >= MAX_DEPTH || depths.len() + found.len() >= MAX_MODELS {
                let text = format!(
                    "more than {MAX_MODELS} models or {MAX_DEPTH} levels of them are attached"
                );
                report.error(element, text);
                return Vec::new();
            }
            let mut files_around = Vec::new();
            let mut around = next;
            while around > 0 {
                files_around.push(&models[around - 1].document);
                around = models[around - 1].parent;
            }
            files_around.push(main);
            let document = read_model(&files_around, element, files, report);
            if let Some(document) = document.and_then(|document| prepare(document, report)) {
                let own_name = document.root().value("model").unwrap_or("MuJoCo Model");
                let name = element.value("name").unwrap_or(own_name).to_owned();
                found.push(Attached { document, name, parent: next });
            }
        }
        let depth = depths[next] + 1;
        depths.extend(found.iter().map(|_| depth));
        models.extend(found);
        next += 1;
    }
    models
}

/// `around` is the model that the element is in, and those that attach this one.
fn read_model(
    around: &[&Document],
    element: Element<'_>,
    files: &dyn Files,
    report: &mut Report,
) -> Option<Document> {
    let Some(file) = element.value("file").filter(|file| !file.is_empty()) else {
        report.error(element, "attribute 'file' is missing");
        return None;
    };
    // Beside the main file of the model, also if an included file names it.
    let path = paths::join(paths::folder(&around.first()?.root().place().file), file);
    if around.iter().any(|model| *model.root().place().file == *path) {
        let text = format!("the model '{path}' is attached to itself");
        report.error_at(element, "file", text);
        return None;
    }
    if !files.exists(&path) {
        report.error_at(element, "file", why_missing(files, &path));
        return None;
    }
    let errors = report.errors();
    include::read_file(&path, files, report).filter(|_| report.errors() == errors)
}

/// Checks an attached model for the second stage, which knows only MuJoCo's terms.
pub(super) fn checked(
    document: Document,
    files: &dyn Files,
    report: &mut Report,
) -> Option<Document> {
    match document.root().name() {
        "mujoco" => check::check(document.root(), &MUJOCO, report),
        "robot" => return urdf::to_mujoco(&document, files, report),
        _ => {
            check::wrong_root(document.root(), report);
            return None;
        }
    }
    Some(document)
}

/// What can be taken from each attached model, by the number of its source.
pub(super) type Library<'a> = HashMap<usize, Contents<'a>>;

/// The parts of a [`Tree`] that `attach` needs.
pub(super) struct Contents<'a> {
    found: HashMap<(Kind, String), Item<'a>>,
    models: Vec<Scope>,
}

pub(super) fn library<'a>(context: &mut Context<'a, '_>) -> Library<'a> {
    let mut library = Library::new();
    // A model comes after the one that names it, so those that it names are there.
    for source in (1..context.sources.len()).rev() {
        let Tree { found, models, .. } = tree_of(context, source, &library);
        library.insert(source, Contents { found, models });
    }
    library
}

/// Puts what an `attach` stands for into a body. Returns the elements whose
/// content still has to be put there, the last one first.
pub(super) fn inside<'a>(
    context: &mut Context<'a, '_>,
    tree: &mut Tree<'a>,
    item: &Item<'a>,
    body: usize,
    library: &Library<'a>,
) -> Vec<Level<'a>> {
    let Item { element, scope } = item;
    let element = *element;
    if element.value("prefix").is_none() {
        context.report.error(element, "attribute 'prefix' is missing");
    }
    let prefix = element.value("prefix").unwrap_or_default();
    let model = element.value("model");
    // If both are given, MuJoCo takes the name in `frame` and the kind of `body`.
    if element.value("body").is_some() && element.value("frame").is_some() {
        context.report.error(element, "only one of 'body' and 'frame' can be attached");
        return Vec::new();
    }
    let wanted = match (element.value("body"), element.value("frame")) {
        (Some(name), _) => Some((Kind::Body, name)),
        (None, Some(name)) => Some((Kind::Frame, name)),
        (None, None) => None,
    };

    // Where it comes from.
    let mut contents = None;
    if let Some(model) = model {
        let mut sources = context.sources.iter().enumerate();
        let is_it = |parent, name| parent == Some(scope.source) && name == model;
        let source = sources.find(|(_, source)| is_it(source.parent, source.name));
        let Some((source, _)) = source else {
            // One that cannot be read is reported already.
            let own = context.sources[scope.source].section("asset");
            let is_it = |element: Element<'_>| element.value("name").is_none_or(|own| own == model);
            if own.into_iter().any(|element| element.name() == "model" && is_it(element)) {
                return Vec::new();
            }
            let names = context.sources.iter().filter(|source| source.parent == Some(scope.source));
            let names = names.map(|source| source.name);
            let text = format!("there is no model '{model}'");
            context.report.unknown(element, "model", model, names, text);
            return Vec::new();
        };
        contents = library.get(&source);
        if scope.source == tree.source
            && let Some(contents) = contents
        {
            add_models(context, tree, item, prefix, source, contents);
        }
        if wanted.is_none_or(|(_, name)| name == "world") {
            return world_of(context, tree, item, prefix, source, body, wanted.is_some());
        }
    }
    let Some((kind, name)) = wanted else {
        let text = "without a 'model', 'body' or 'frame' must name something in this one";
        context.report.error(element, text);
        return Vec::new();
    };

    let found = match contents {
        Some(contents) => &contents.found,
        None if scope.source == tree.source => &tree.found,
        None => match library.get(&scope.source) {
            Some(contents) => &contents.found,
            None => return Vec::new(),
        },
    };
    let Some(found) = found.get(&(kind, name.to_owned())).cloned() else {
        let attribute = if kind == Kind::Body { "body" } else { "frame" };
        let names = found.keys().filter(|(other, _)| *other == kind);
        let names = names.map(|(_, name)| name.as_str());
        let within = if model.is_some() { "in the model" } else { "above this element" };
        let text = format!("there is no {kind} '{name}' {within}");
        context.report.unknown(element, attribute, name, names, text);
        return Vec::new();
    };
    if model.is_none() && is_inside(element, found.element) {
        context.report.error(element, format!("the {kind} '{name}' cannot contain itself"));
        return Vec::new();
    }
    // Copies within a model share its assets.
    let assets = if model.is_some() { prefix } else { "" };
    let affixes = attached(context, element, &scope.affixes, prefix, &found.scope.affixes, assets);
    let Some(affixes) = affixes else { return Vec::new() };
    // Its own frames stay behind, and it stands in the frames here.
    let scope = Scope { affixes, frame: scope.frame, ..found.scope };
    let item = Item { element: found.element, scope };
    vec![match kind {
        Kind::Body => {
            // Not the whole name, which the affixes complete.
            let name = found.element.value("name").unwrap_or("world");
            add_body(context, tree, item, body, name)
        }
        _ => in_frame(context, tree, item, body, Part::Attached),
    }]
}

/// Everything in the world of an attached model, in a body of its own if `body`
/// asks for the one with the name `world`.
fn world_of<'a>(
    context: &mut Context<'a, '_>,
    tree: &mut Tree<'a>,
    item: &Item<'a>,
    prefix: &str,
    source: usize,
    parent: usize,
    has_own_body: bool,
) -> Vec<Level<'a>> {
    let own = Scope::new(source);
    let around = &item.scope.affixes;
    let affixes = attached(context, item.element, around, prefix, &own.affixes, prefix);
    let Some(affixes) = affixes else { return Vec::new() };
    let mut scope = Scope { affixes, frame: item.scope.frame, ..own };
    let mut body = parent;
    let root = context.sources[source].document.root();
    if has_own_body && let Some(element) = root.children_named("worldbody").next() {
        let level = add_body(context, tree, Item { element, scope }, parent, "world");
        (scope, body) = (level.scope, level.body);
    }
    let level = |section: Element<'a>| Level {
        children: section.children(),
        scope: scope.clone(),
        body,
        part: Part::Own,
    };
    let mut levels: Vec<_> = root.children_named("worldbody").map(level).collect();
    levels.reverse();
    levels
}

/// Remembers which assets an attached model brings: its own, and those of the
/// models that are attached to it.
fn add_models(
    context: &mut Context<'_, '_>,
    tree: &mut Tree<'_>,
    item: &Item<'_>,
    prefix: &str,
    source: usize,
    own: &Contents<'_>,
) {
    let around = &item.scope.affixes;
    if !tree.attached.insert((item.element.id(), format!("{}{prefix}", around.assets))) {
        return;
    }
    for inner in std::iter::once(&Scope::new(source)).chain(&own.models) {
        // Models that attach others twice can reach any number.
        if !context.count(item.element) {
            return;
        }
        let affixes = attached(context, item.element, around, prefix, &inner.affixes, prefix);
        let Some(affixes) = affixes else { return };
        tree.models.push(Scope { affixes, ..inner.clone() });
    }
}

/// The affixes of what an `attach` brings. `around` are its own, `own` those of
/// the original, and `assets` is what it puts in front of the names of assets.
fn attached(
    context: &mut Context<'_, '_>,
    element: Element<'_>,
    around: &Affixes,
    prefix: &str,
    own: &Affixes,
    assets: &str,
) -> Option<Rc<Affixes>> {
    let own = Affixes {
        prefix: format!("{prefix}{}", own.prefix),
        suffix: own.suffix.clone(),
        assets: format!("{assets}{}", own.assets),
        copies: Vec::new(),
    };
    context.names.copy(element, around, &own, context.report)
}

fn is_inside(element: Element<'_>, other: Element<'_>) -> bool {
    let mut around = Some(element);
    while let Some(element) = around {
        if element.id() == other.id() {
            return true;
        }
        around = element.parent();
    }
    false
}
