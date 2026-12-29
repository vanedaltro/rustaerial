//! `site`: named places in bodies. The checks are those of MuJoCo 4.2.0, see
//! THIRD-PARTY.md.

use rustaerial_model::scene::{ShapeKind, Site};

use super::assets::reference;
use super::bodies::Item;
use super::shapes::{FORMS, Form, Place, kind};
use super::{Context, Source};
use crate::names::Kind;
use crate::pose::check_position;
use crate::report::Report;
use crate::value::Layers;

/// The size of sites that give none.
const SIZE: f64 = 0.005;

pub(super) fn check_default(layers: &Layers<'_>, source: &Source<'_>, report: &mut Report) {
    layers.word("type", &FORMS, report);
    Place::read(layers, SIZE, &source.settings, report);
}

/// Compiles a site. The number of its body is set at the end.
pub(super) fn compile<'a>(context: &mut Context<'a, '_>, item: &Item<'a>) -> Option<Site> {
    let Item { element, scope } = item;
    let errors = context.report.errors();
    let layers = context.layers(*element, scope);
    let settings = &context.sources[scope.source].settings;
    let form = layers.word("type", &FORMS, context.report).unwrap_or(Form::Sphere);
    let mut place = Place::read(&layers, SIZE, settings, context.report);
    let index = context.scene.sites.len();
    let name = context.names.add(Kind::Site, *element, scope, index, context.report);
    let has_mesh = layers.text("mesh").is_some_and(|mesh| !mesh.is_empty());
    let mesh = reference(context, item, &layers, Kind::Mesh, "mesh");

    if matches!(form, Form::Plane | Form::HeightField | Form::Sdf) {
        context.report.error_at(*element, "type", "a site cannot have this type");
        return None;
    }
    if has_mesh != (form == Form::Mesh) {
        let text = if has_mesh {
            "only a site of type 'mesh' can have a mesh"
        } else {
            "a site of type 'mesh' needs the name of one in 'mesh'"
        };
        context.report.error(*element, text);
        return None;
    }
    if let Err(problem) = place.resolve(form) {
        context.report.error_at(*element, "fromto", format!("'fromto' {problem}"));
        return None;
    }
    let kind = match kind(form, place.size) {
        Ok(Some(kind)) => kind,
        Ok(None) => ShapeKind::Mesh { mesh: mesh? },
        Err(problem) => {
            if context.report.errors() == errors {
                context.report.error_at(*element, "size", format!("'size' {problem}"));
            }
            return None;
        }
    };
    let pose = scope.frame.then(place.pose);
    check_position(pose.position, *element, context.report);
    Some(Site { name, body: 0, position: pose.position, attitude: pose.attitude, kind })
}
