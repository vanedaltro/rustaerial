//! Visual and collision shapes of URDF, their colours and their meshes.

use std::collections::{HashMap, HashSet};

use super::{add_pose, finite, numbers_text, only, pose, required};
use crate::document::{Document, Element, NodeId};
use crate::files::Files;
use crate::paths;
use crate::report::Report;
use crate::settings::Settings;
use crate::value::Layers;

/// How many folders above the model may hold a package. In the usual layout the
/// model is in `<package>/urdf`, and other packages are beside this one.
const LEVELS_UP: usize = 5;

/// The kinds of meshes that can be read.
const MESH_FORMATS: [&str; 3] = [".stl", ".obj", ".msh"];

/// Adds shapes, and remembers what they share.
pub(super) struct Shapes<'a, 'c> {
    files: &'c dyn Files,
    settings: &'c Settings,
    /// The folder of the model.
    folder: &'a str,
    /// The element that holds the meshes.
    assets: NodeId,
    colors: HashMap<&'a str, [f64; 4]>,
    names: HashSet<&'a str>,
    /// The names of the meshes, by file and scale.
    meshes: HashMap<(String, String), String>,
    mesh_names: HashSet<String>,
    /// How many meshes come from files of the same name.
    files_named: HashMap<String, usize>,
}

impl<'a, 'c> Shapes<'a, 'c> {
    pub(super) fn new(
        robot: Element<'a>,
        files: &'c dyn Files,
        settings: &'c Settings,
        assets: NodeId,
        report: &mut Report,
    ) -> Self {
        let mut colors = HashMap::new();
        // Links can use materials of others, also of those after them.
        let in_links = robot.children().flat_map(|element| {
            let visuals = element.children().filter(|child| child.name() == "visual");
            let inside = visuals.flat_map(|visual| visual.children());
            std::iter::once(element).chain(inside)
        });
        for material in in_links.filter(|element| element.name() == "material") {
            if let Some(name) = material.value("name")
                && !colors.contains_key(name)
                && let Some(color) = color(material, report)
            {
                colors.insert(name, color);
            }
        }
        Self {
            files,
            settings,
            folder: paths::folder(&robot.place().file),
            assets,
            colors,
            names: HashSet::new(),
            meshes: HashMap::new(),
            mesh_names: HashSet::new(),
            files_named: HashMap::new(),
        }
    }

    /// Adds the shapes of a link.
    pub(super) fn add(
        &mut self,
        link: Element<'a>,
        body: NodeId,
        result: &mut Document,
        report: &mut Report,
    ) {
        // MuJoCo keeps the colour until a visual shape gives another.
        let mut color = None;
        for element in link.children() {
            let is_visual = match element.name() {
                "visual" => true,
                "collision" => false,
                _ => continue,
            };
            if is_visual && let Some(material) = only(element, "material") {
                let named = || self.colors.get(material.value("name")?).copied();
                color = self::color(material, report).or_else(named).or(color);
            }
            let Some(geometry) = required(element, "geometry", report) else { continue };
            let Some(attributes) = self.geometry(geometry, is_visual, result, report) else {
                continue;
            };
            let id = result.add_element(body, "geom", geometry.place().clone());
            let name = element.attribute("name").filter(|name| !name.value.is_empty());
            if let Some(name) = name {
                if self.names.insert(&name.value) {
                    result.push_attribute(id, "name", name.value.clone(), name.place.clone());
                } else if !is_visual {
                    let text = "another shape has this name, so this one gets none";
                    report.warn_at(element, "name", text);
                }
            }
            for (name, value, from) in attributes {
                result.push_attribute(id, name, value, from.place().clone());
            }
            if is_visual {
                // Neither collides nor weighs anything.
                for (name, value) in
                    [("contype", "0"), ("conaffinity", "0"), ("group", "1"), ("density", "0")]
                {
                    result.push_attribute(id, name, value.into(), element.place().clone());
                }
            }
            if let Some(color) = color {
                let place = element.place().clone();
                result.push_attribute(id, "rgba", numbers_text(&color), place);
            }
            add_pose(element, pose(element, report), result, id);
        }
    }

    /// The attributes for a shape, with the elements that they come from.
    fn geometry(
        &mut self,
        geometry: Element<'a>,
        is_visual: bool,
        result: &mut Document,
        report: &mut Report,
    ) -> Option<Vec<(&'static str, String, Element<'a>)>> {
        const KINDS: [&str; 5] = ["box", "cylinder", "sphere", "capsule", "mesh"];
        let mut found = KINDS.iter().filter_map(|kind| Some((*kind, only(geometry, kind)?)));
        let Some((kind, shape)) = found.next() else {
            let text = "a geometry needs a <box>, <cylinder>, <sphere>, <capsule> or <mesh>";
            report.error(geometry, text);
            return None;
        };
        if let Some((_, second)) = found.next() {
            let text = format!("a geometry has one shape, so only the <{kind}> has an effect");
            report.warn(second, text);
        }
        if kind == "mesh" {
            let name = self.mesh(shape, is_visual, result, report)?;
            return Some(vec![("type", "mesh".into(), shape), ("mesh", name, shape)]);
        }
        let layers = Layers::only(shape);
        let names: &[&str] = match kind {
            "box" => &["size"],
            "sphere" => &["radius"],
            _ => &["radius", "length"],
        };
        layers.require(names, report);
        let mut size: Vec<f64> = Vec::new();
        for name in names {
            match kind {
                "box" => size.extend(finite::<3>(&layers, name, report).into_iter().flatten()),
                _ => size.extend(finite::<1>(&layers, name, report).into_iter().flatten()),
            }
        }
        let is_complete = size.len() == if kind == "box" { 3 } else { names.len() };
        if !is_complete {
            return None;
        }
        if size.iter().any(|&length| length <= 0.0) {
            let text = "all lengths of a shape must be above zero";
            // Some files hide a visual shape by giving it no size.
            if is_visual {
                report.warn(shape, format!("{text}, so this one is not shown"));
            } else {
                report.error(shape, text);
            }
            return None;
        }
        // MuJoCo counts from the middle.
        let halves = if kind == "box" { &mut size[..] } else { &mut size[1..] };
        for length in halves {
            *length /= 2.0;
        }
        Some(vec![("type", kind.into(), shape), ("size", numbers_text(&size), shape)])
    }

    /// The name of a mesh, which is added to the assets when it is new.
    fn mesh(
        &mut self,
        mesh: Element<'a>,
        is_visual: bool,
        result: &mut Document,
        report: &mut Report,
    ) -> Option<String> {
        let layers = Layers::only(mesh);
        let has_file = layers.require(&["filename"], report);
        let scale = if mesh.value("scale").is_some() {
            finite(&layers, "scale", report)?
        } else {
            [1.0; 3]
        };
        let file = mesh.attribute("filename").filter(|_| has_file)?;
        let path = self.path(mesh, &file.value, is_visual, report)?;
        // Without its picture a shape is only not shown, but a file that this model must not
        // name is a mistake.
        if let Some(reason) = self.files.refusal(&paths::join(self.folder, &path)) {
            let text = format!("the file '{path}' may not be read: {reason}");
            report.error_at(mesh, "filename", text);
            return None;
        }
        let lower = path.to_ascii_lowercase();
        if is_visual {
            // Many robots have visual meshes in formats that only renderers read,
            // or come without them. Everything but the picture works then.
            let problem = if !MESH_FORMATS.iter().any(|format| lower.ends_with(format)) {
                "is not in the format STL, OBJ or MSH"
            } else if !self.files.exists(&paths::join(self.folder, &path)) {
                "cannot be found"
            } else {
                ""
            };
            if !problem.is_empty() {
                let text = format!("the file '{path}' {problem}, so this shape is not shown");
                report.warn_at(mesh, "filename", text);
                return None;
            }
        }

        let scale = numbers_text(&scale);
        let key = (path, scale);
        if let Some(name) = self.meshes.get(&key) {
            return Some(name.clone());
        }
        let file_name = paths::file_name(&key.0);
        let stem = file_name.rfind('.').map_or(file_name, |dot| &file_name[..dot]);
        // The names are those of MuJoCo: the second mesh from a file `a` is `a1`.
        let count = self.files_named.entry(stem.to_owned()).or_default();
        let first_choice = if *count == 0 { stem.to_owned() } else { format!("{stem}{count}") };
        *count += 1;
        let mut name = first_choice.clone();
        let mut number = 0;
        while !self.mesh_names.insert(name.clone()) {
            number += 1;
            name = format!("{first_choice}_{number}");
        }
        let id = result.add_element(self.assets, "mesh", mesh.place().clone());
        result.push_attribute(id, "name", name.clone(), file.place.clone());
        result.push_attribute(id, "file", key.0.clone(), file.place.clone());
        result.push_attribute(id, "scale", key.1.clone(), mesh.place().clone());
        self.meshes.insert(key, name.clone());
        Some(name)
    }

    /// The path of a mesh as seen from the folder of the model.
    fn path(
        &self,
        mesh: Element<'_>,
        file: &str,
        is_visual: bool,
        report: &mut Report,
    ) -> Option<String> {
        let folder = &self.settings.mesh_folder;
        if self.settings.ignores_folders {
            return Some(paths::join(folder, paths::file_name(file)));
        }
        if let Some(path) = file.strip_prefix("file://") {
            // `file:///C:/a.stl` is a path of Windows.
            let on_drive = path.strip_prefix('/').filter(|path| path.get(1..3) == Some(":/"));
            return Some(paths::reduce(on_drive.unwrap_or(path)));
        }
        let Some(in_package) =
            file.strip_prefix("package://").or_else(|| file.strip_prefix("model://"))
        else {
            return Some(paths::join(folder, file));
        };

        let (package, inside) = in_package.split_once('/').unwrap_or(("", in_package));
        let find = |path: &str| {
            let above = |levels| format!("{}{path}", "../".repeat(levels));
            let mut candidates = (0..=LEVELS_UP).map(above);
            candidates.find(|path| self.files.exists(&paths::join(self.folder, path)))
        };
        if let Some(path) = find(in_package) {
            return Some(path);
        }
        // A copy of a package often has another name than the package.
        if let Some(path) = find(inside) {
            let path = paths::reduce(&path);
            let text =
                format!("there is no folder '{package}' around the model, so '{path}' is used");
            report.warn_at(mesh, "filename", text);
            return Some(path);
        }
        let mut text = format!(
            "the file '{inside}' of the package '{package}' is not in the {LEVELS_UP} folders \
             above the model or beside them"
        );
        let highest = format!("{}{in_package}", "../".repeat(LEVELS_UP));
        if let Some(reason) = self.files.refusal(&paths::join(self.folder, &highest)) {
            text = format!("{text}, of which not all may be read: {reason}");
        }
        if is_visual {
            report.warn_at(mesh, "filename", format!("{text}, so this shape is not shown"));
        } else {
            report.error_at(mesh, "filename", text);
        }
        None
    }
}

fn color(material: Element<'_>, report: &mut Report) -> Option<[f64; 4]> {
    let color = Layers::only(only(material, "color")?);
    color.require(&["rgba"], report);
    finite(&color, "rgba", report)
}
