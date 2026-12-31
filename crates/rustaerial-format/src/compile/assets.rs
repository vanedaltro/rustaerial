//! `asset`: meshes, textures and materials, and where their files are. The checks
//! are those of MuJoCo 4.2.0, see THIRD-PARTY.md.

mod field;
mod mesh;
mod read;
mod texture;

use rustaerial_math::{Quat, Vec3};
use rustaerial_model::scene::{Material, Mesh, TextureRole};

use super::bodies::Item;
use super::{Context, Scope, Source};
use crate::document::Element;
use crate::files::Files;
use crate::memory::{self, reserve};
use crate::names::Kind;
use crate::paths;
use crate::report::Report;
use crate::settings::Settings;
use crate::value::Layers;

pub(super) use mesh::Extent;
use mesh::{Change, Method};
use read::{Format, Triangles};

/// What the scene does not say about its assets.
#[derive(Default)]
pub(super) struct Assets {
    /// Of each mesh in the scene. `None` if the mesh is wrong or not supported,
    /// which was then reported.
    pub extents: Vec<Option<Extent>>,
    /// The material of each mesh, for shapes that name none.
    pub materials: Vec<Option<usize>>,
    /// The largest height that the size of each height field allows. Its own heights can
    /// all be zero.
    pub highest: Vec<f64>,
}

pub(super) fn check_default(layers: &Layers<'_>, report: &mut Report) {
    let is = |name: &str| layers.elements().iter().any(|element| element.name() == name);
    if is("mesh") {
        read_defaults(layers, report);
    } else if is("material") {
        surface(layers, report);
    } else if is("texture") {
        texture::check_default(layers, report);
    }
}

/// Compiles the assets of a model, for the attached models each time they are
/// attached: the scope says how the names begin.
pub(super) fn compile(context: &mut Context<'_, '_>, scope: &Scope, assets: &mut Assets) {
    let sources = context.sources;
    // Materials refer to textures and meshes to materials, wherever they stand.
    for kind in ["texture", "material", "mesh", "hfield"] {
        for element in sources[scope.source].section("asset") {
            if element.name() != kind {
                continue;
            }
            if !context.count(element) {
                return;
            }
            let item = Item { element, scope: scope.clone() };
            match kind {
                "texture" => texture::compile(context, &item),
                "material" => material(context, &item),
                "hfield" => field::compile(context, &item, assets),
                _ => mesh(context, &item, assets),
            }
        }
    }
}

/// The name of a mesh, height field or texture. Without one it is that of the file.
fn name(element: Element<'_>) -> &str {
    let given = element.value("name").unwrap_or_default();
    let file = paths::file_name(element.value("file").unwrap_or_default());
    if given.is_empty() { file.rfind('.').map_or(file, |dot| &file[..dot]) } else { given }
}

fn material<'a>(context: &mut Context<'a, '_>, item: &Item<'a>) {
    let Item { element, scope } = item;
    let layers = context.layers(*element, scope);
    if element.value("name").is_none_or(str::is_empty) {
        context.report.error(*element, "a material needs a name");
    }
    let mut textures = Vec::new();
    let color = reference(context, item, &layers, Kind::Texture, "texture");
    textures.extend(color.map(|texture| (TextureRole::Color, texture)));
    for layer in element.children_named("layer") {
        let layer = Layers::only(layer);
        layer.require(&["role", "texture"], context.report);
        let role = layer.word("role", &ROLES, context.report);
        let texture = reference(context, item, &layer, Kind::Texture, "texture");
        if let (Some(role), Some(texture)) = (role, texture) {
            // The last one of a role counts.
            textures.retain(|(other, _)| *other != role);
            textures.push((role, texture));
        }
    }
    if element.value("texture").is_some()
        && let Some(layer) = element.children_named("layer").next()
    {
        context.report.error(layer, "a material has either 'texture' or layers");
    }
    let surface = surface(&layers, context.report);
    let index = context.scene.materials.len();
    let name = context.names.add(Kind::Material, *element, scope, index, context.report);
    context.scene.materials.push(Material { name, textures, ..surface });
}

/// The values of `role`.
const ROLES: [(&str, TextureRole); 9] = [
    ("rgb", TextureRole::Color),
    ("normal", TextureRole::Normal),
    ("occlusion", TextureRole::Occlusion),
    ("roughness", TextureRole::Roughness),
    ("metallic", TextureRole::Metallic),
    ("opacity", TextureRole::Opacity),
    ("emissive", TextureRole::Emissive),
    ("orm", TextureRole::Packed),
    ("rgba", TextureRole::ColorAndOpacity),
];

/// The attributes of a material that can also stand in a default class.
fn surface(layers: &Layers<'_>, report: &mut Report) -> Material {
    let usual = Material::default();
    // A negative number means the same as none, as in MuJoCo.
    let given = |value: f64| (value >= 0.0).then_some(value);
    Material {
        color: layers.numbers("rgba", report).unwrap_or(usual.color),
        emission: layers.number("emission", report).unwrap_or(usual.emission),
        specular: layers.number("specular", report).unwrap_or(usual.specular),
        shininess: layers.number("shininess", report).unwrap_or(usual.shininess),
        metallic: layers.number("metallic", report).and_then(given),
        roughness: layers.number("roughness", report).and_then(given),
        reflectance: layers.number("reflectance", report).unwrap_or(usual.reflectance),
        texture_repeat: layers.numbers("texrepeat", report).unwrap_or(usual.texture_repeat),
        is_texture_uniform: layers.boolean("texuniform", report).unwrap_or(false),
        ..usual
    }
}

/// The number of the asset that an attribute names.
pub(super) fn reference<'a>(
    context: &mut Context<'a, '_>,
    item: &Item<'a>,
    layers: &Layers<'a>,
    kind: Kind,
    attribute: &str,
) -> Option<usize> {
    let name = layers.text(attribute).filter(|name| !name.is_empty())?;
    // The attribute can be that of a default.
    let has = |element: &&Element<'a>| element.attribute(attribute).is_some();
    let element = *layers.elements().iter().rev().find(has)?;
    let name = format!("{}{name}", item.scope.affixes.assets);
    let found = context.names.find(kind, &name, element, attribute, context.report)?;
    Some(found.index)
}

fn mesh<'a>(context: &mut Context<'a, '_>, item: &Item<'a>, assets: &mut Assets) {
    let Item { element, scope } = item;
    let layers = context.layers(*element, scope);
    let written = name(*element);
    if written.is_empty() {
        context.report.error(*element, "a mesh needs a name or a file");
    }
    let index = context.scene.meshes.len();
    let name = context.names.add_as(Kind::Mesh, written, *element, scope, index, context.report);
    let material = reference(context, item, &layers, Kind::Material, "material");
    let (mesh, extent) = match compile_mesh(context, item, &layers) {
        Ok(Some((mesh, extent))) => (Mesh { name, ..mesh }, Some(extent)),
        Ok(None) => (Mesh { name, ..Mesh::default() }, None),
        Err(problem) => {
            context.report.error(*element, format!("the mesh '{written}' {problem}"));
            (Mesh::default(), None)
        }
    };
    context.scene.meshes.push(mesh);
    assets.extents.push(extent);
    assets.materials.push(material);
}

/// The attributes that can also stand in a default class.
fn read_defaults(layers: &Layers<'_>, report: &mut Report) -> (Method, Vec3<f64>) {
    const METHODS: [(&str, Method); 4] = [
        ("legacy", Method::Legacy),
        ("exact", Method::Exact),
        ("convex", Method::Convex),
        ("shell", Method::Shell),
    ];
    let method = layers.word("inertia", &METHODS, report).unwrap_or(Method::Legacy);
    let scale = layers.numbers("scale", report).map_or(Vec3::splat(1.0), Vec3::from_array);
    let most = layers.integer("maxhullvert", report).unwrap_or(-1);
    if let Some(&element) = layers.elements().last()
        && most != -1
    {
        if most < 4 {
            report.error_at(element, "maxhullvert", "a hull has at least 4 vertices");
        } else {
            let text = "'maxhullvert' has no effect: contact, and the mass with 'inertia' as \
                        'convex', take the whole hull, while MuJoCo makes a smaller one";
            report.warn_at(element, "maxhullvert", text);
        }
    }
    (method, scale)
}

/// The error completes the sentence "the mesh ...". Nothing is returned if there
/// was another message.
fn compile_mesh(
    context: &mut Context<'_, '_>,
    item: &Item<'_>,
    layers: &Layers<'_>,
) -> Result<Option<(Mesh, Extent)>, String> {
    let element = item.element;
    let (method, scale) = read_defaults(layers, context.report);
    let own = Layers::only(element);
    let errors = context.report.errors();
    let origin = own.numbers("refpos", context.report).map_or(Vec3::ZERO, Vec3::from_array);
    let axes = own.numbers("refquat", context.report).map_or(Quat::IDENTITY, Quat::from_array);
    if !(axes.norm() >= 1e-14 && axes.is_finite()) {
        context.report.error_at(element, "refquat", "a quaternion must be finite and not zero");
    }
    let given = in_xml(element, context.report);
    // Those with a plugin or `builtin` have a warning.
    let has_plugin = element.children_named("plugin").next().is_some();
    if context.report.errors() > errors || has_plugin || element.value("builtin").is_some() {
        return Ok(None);
    }
    let surface = match element.value("file").filter(|file| !file.is_empty()) {
        Some(file) => {
            let read = read_file(context, item, file)?;
            if !read.faces.is_empty() && !given.faces.is_empty() {
                return Err("has triangles both in its file and in 'face'".into());
            }
            if !read.vertices.is_empty() && !given.vertices.is_empty() {
                return Err("has vertices both in its file and in 'vertex'".into());
            }
            if !read.texture_points.is_empty() && !given.texture_points.is_empty() {
                return Err("has places in a texture both in its file and in 'texcoord'".into());
            }
            Triangles {
                vertices: either(read.vertices, given.vertices),
                faces: either(read.faces, given.faces),
                texture_points: either(read.texture_points, given.texture_points),
                texture_faces: either(read.texture_faces, given.texture_faces),
            }
        }
        None if given.vertices.is_empty() => return Err("needs 'file' or 'vertex'".into()),
        None => given,
    };
    let change = Change { origin, axes: axes.normalized(), scale };
    let surface = surface.joined()?;
    let needs_hull = surface.faces.is_empty() || method == Method::Convex;
    let each = memory::VERTEX + if needs_hull { memory::HULL } else { 0 };
    reserve(context.files, surface.vertices.len(), each)
        .map_err(|problem| format!("cannot be used: {problem}"))?;
    mesh::compile(surface, method, &change).map(Some)
}

fn either<T>(first: Vec<T>, otherwise: Vec<T>) -> Vec<T> {
    if first.is_empty() { otherwise } else { first }
}

/// The vertices and triangles that are written in the model itself.
fn in_xml(element: Element<'_>, report: &mut Report) -> Triangles {
    let layers = Layers::only(element);
    let mut list = |name: &str, group: usize| {
        let values = layers.list(name, report).unwrap_or_default();
        if !values.len().is_multiple_of(group) {
            let text = format!("'{name}' needs groups of {group} numbers");
            report.error_at(element, name, text);
        }
        values
    };
    let vertices = list("vertex", 3);
    list("normal", 3);
    let texture_points = list("texcoord", 2);
    let texture = texture_points.len() / 2;
    let (corners, texture_corners) = (list("face", 3), list("facetexcoord", 3));
    let mut whole = |name: &str, corners: &[f64]| {
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "it is checked")]
        let number = |corner: &f64| {
            let is_number = corner.fract() == 0.0 && (0.0..=f64::from(u32::MAX)).contains(corner);
            is_number.then_some(*corner as u32)
        };
        let numbers: Option<Vec<u32>> = corners.iter().map(number).collect();
        if numbers.is_none() {
            report.error_at(element, name, format!("'{name}' needs whole numbers from zero"));
        }
        numbers.unwrap_or_default()
    };
    let faces = whole("face", &corners);
    let texture_faces = whole("facetexcoord", &texture_corners);
    let exists = |corner: &u32| (*corner as usize) < texture;
    if !texture_faces.is_empty()
        && (texture_faces.len() != faces.len() || !texture_faces.iter().all(exists))
        && element.value("file").is_none()
    {
        let text = "'facetexcoord' needs the number of a 'texcoord' for each number of 'face'";
        report.error_at(element, "facetexcoord", text);
    }
    if texture_faces.is_empty()
        && !vertices.is_empty()
        && ![0, vertices.len() / 3].contains(&texture)
    {
        let text = "without 'facetexcoord', 'texcoord' needs two numbers for each vertex";
        report.error_at(element, "texcoord", text);
    }
    #[allow(clippy::cast_possible_truncation, reason = "MuJoCo keeps 32 bits too")]
    let short = |values: Vec<f64>| values.into_iter().map(|value| value as f32).collect::<Vec<_>>();
    Triangles {
        vertices: short(vertices).as_chunks().0.to_vec(),
        faces: faces.as_chunks().0.to_vec(),
        texture_points: short(texture_points).as_chunks().0.to_vec(),
        texture_faces: texture_faces.as_chunks().0.to_vec(),
    }
}

fn read_file(context: &Context<'_, '_>, item: &Item<'_>, file: &str) -> Result<Triangles, String> {
    let Item { element, scope } = item;
    let Source { settings, folder, .. } = &context.sources[scope.source];
    let content_type = element.value("content_type").unwrap_or_default();
    let Some(format) = Format::of(file, content_type) else {
        return Err("must be an STL, OBJ or MSH file".into());
    };
    let path = find(file, *element, folder, &settings.mesh_folder, settings, context.files);
    let content = context.files.read(&path);
    let content = content.map_err(|error| format!("cannot be read from '{path}': {error}"))?;
    reserve(context.files, content.len(), memory::MESH)
        .map_err(|problem| format!("cannot be used: {problem}"))?;
    format.read(&content).map_err(|problem| format!("cannot be used: the file '{path}' {problem}"))
}

/// The path of a file that an element names, such as that of a mesh.
///
/// `model` is the folder of the main file, and `folder` one of those in the
/// settings. An element of an included file may also mean a file beside it, if
/// there is none in the usual place.
fn find(
    file: &str,
    element: Element<'_>,
    model: &str,
    folder: &str,
    settings: &Settings,
    files: &dyn Files,
) -> String {
    let folder = paths::join(model, folder);
    if settings.ignores_folders {
        return paths::join(&folder, paths::file_name(file));
    }
    let usual = paths::join(&folder, file);
    let beside = element.included_from().map(|included| paths::join(included, file));
    match beside {
        Some(beside) if !files.exists(&usual) && files.exists(&beside) => beside,
        _ => usual,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::files::Memory;
    use crate::include;

    #[test]
    fn files_of_included_elements_can_be_beside_them() {
        let files = Memory::new()
            .with("m/main.xml", "<m><mesh/><include file='sub/part.xml'/></m>")
            .with("m/sub/part.xml", "<m><mesh/></m>")
            .with("m/meshes/a.obj", "")
            .with("m/sub/a.obj", "")
            .with("m/sub/b.obj", "");
        let mut report = Report::default();
        let document = include::read_file("m/main.xml", &files, &mut report).unwrap();
        let elements: Vec<_> = document.root().children().collect();
        let mut settings = Settings::default();
        let find = |file, element, settings: &Settings| {
            super::find(file, element, "m/", "meshes", settings, &files)
        };
        assert_eq!(find("a.obj", elements[0], &settings), "m/meshes/a.obj");
        assert_eq!(find("b.obj", elements[0], &settings), "m/meshes/b.obj");
        assert_eq!(find("a.obj", elements[1], &settings), "m/meshes/a.obj");
        assert_eq!(find("b.obj", elements[1], &settings), "m/sub/b.obj");
        settings.ignores_folders = true;
        assert_eq!(find("x/b.obj", elements[1], &settings), "m/meshes/b.obj");
        assert!(report.is_empty(), "{report}");
    }
}
