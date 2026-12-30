//! `camera` and `light`. The checks are those of MuJoCo 4.2.0, see THIRD-PARTY.md.

use rustaerial_math::Vec3;
use rustaerial_model::scene::{Aim, Camera, Light, LightKind};

use super::assets::reference;
use super::bodies::Item;
use super::{Context, Source};
use crate::names::Kind;
use crate::pose::{Pose, check_position};
use crate::report::Report;
use crate::settings::Settings;
use crate::value::Layers;

/// The values of `mode`. The number of the body is set when all bodies are known.
const MODES: [(&str, Aim); 5] = [
    ("fixed", Aim::Fixed),
    ("track", Aim::Track),
    ("trackcom", Aim::TrackCenter),
    ("targetbody", Aim::Body(0)),
    ("targetbodycom", Aim::BodyCenter(0)),
];

const LIGHTS: [(&str, LightKind); 4] = [
    ("spot", LightKind::Spot),
    ("directional", LightKind::Directional),
    ("point", LightKind::Point),
    ("image", LightKind::Image),
];

/// Something that looks or shines, with the element that says at what.
#[derive(Clone, Debug)]
pub(super) struct View<'a, T> {
    pub item: Item<'a>,
    pub it: T,
}

pub(super) fn check_default(layers: &Layers<'_>, source: &Source<'_>, report: &mut Report) {
    layers.word("mode", &MODES, report);
    if layers.elements().iter().any(|element| element.name() == "light") {
        read_light(layers, report);
    } else {
        Pose::read(layers, &source.settings, report);
        field_of_view(layers, report);
    }
}

/// Compiles a camera. The number of its body is set at the end.
pub(super) fn camera<'a>(context: &mut Context<'a, '_>, item: &Item<'a>) -> View<'a, Camera> {
    let Item { element, scope } = item;
    let layers = context.layers(*element, scope);
    let settings: &Settings = &context.sources[scope.source].settings;
    let pose = scope.frame.then(Pose::read(&layers, settings, context.report));
    check_position(pose.position, *element, context.report);
    let index = context.scene.cameras.len();
    let name = context.names.add(Kind::Camera, *element, scope, index, context.report);
    let field_of_view = field_of_view(&layers, context.report);
    if field_of_view >= std::f64::consts::PI {
        context.report.error(*element, "the field of view must be below 180 degrees");
    }
    let (position, attitude) = (pose.position, pose.attitude);
    let aim = layers.word("mode", &MODES, context.report).unwrap_or_default();
    let it = Camera { name, body: 0, position, attitude, field_of_view, aim };
    View { item: item.clone(), it }
}

/// The angle in radians, from `fovy` or from the size of the sensor.
fn field_of_view(layers: &Layers<'_>, report: &mut Report) -> f64 {
    let Some(&element) = layers.elements().last() else { return 0.0 };
    let mut pair = |name| layers.numbers::<2>(name, report);
    let [width, height] = pair("sensorsize").unwrap_or_default();
    let [_, focal] = pair("focal").unwrap_or_default();
    let [_, focal_pixels] = pair("focalpixel").unwrap_or_default();
    let has_lens = ["focal", "focalpixel", "principal", "principalpixel"]
        .into_iter()
        .any(|name| pair(name).is_some_and(|pair| pair != [0.0; 2]));
    let resolution: Option<[i32; 2]> = layers.integers("resolution", report);
    // In degrees, also if the other angles of the file are not.
    let angle = layers.number("fovy", report).unwrap_or(45.0).to_radians();
    let is_default = element.parent().is_some_and(|around| around.name() == "default");
    if !(width > 0.0 && height > 0.0) {
        // A default can leave the rest to the elements.
        if has_lens && !is_default {
            report.error(element, "a focal length or principal point also needs 'sensorsize'");
        }
        return angle;
    }
    let [columns, rows] = resolution.unwrap_or([1, 1]);
    if columns <= 0 || rows <= 0 {
        report.error(element, "'sensorsize' needs a 'resolution' above zero");
        return angle;
    }
    // MuJoCo calculates this with 32 bits.
    #[allow(clippy::cast_possible_truncation, reason = "as in MuJoCo")]
    let (height, focal, focal_pixels) = (height as f32, focal as f32, focal_pixels as f32);
    #[allow(clippy::cast_precision_loss, reason = "as in MuJoCo")]
    let pixels_per_length = rows as f32 / height;
    let focal = if focal_pixels == 0.0 { focal } else { focal_pixels / pixels_per_length };
    // Only this step has 64 bits, because with 32 each platform rounds it differently.
    2.0 * f64::from(height / 2.0).atan2(f64::from(focal))
}

/// Compiles a light. The number of its body is set at the end.
pub(super) fn light<'a>(context: &mut Context<'a, '_>, item: &Item<'a>) -> View<'a, Light> {
    let Item { element, scope } = item;
    let layers = context.layers(*element, scope);
    let (position, direction, kind) = read_light(&layers, context.report);
    let index = context.scene.lights.len();
    let name = context.names.add(Kind::Light, *element, scope, index, context.report);
    reference(context, item, &layers, Kind::Texture, "texture");
    let position = scope.frame.point(position);
    check_position(position, *element, context.report);
    let length = direction.norm();
    if !(length >= 1e-14 && length.is_finite()) {
        context.report.error_at(*element, "dir", "the direction must be finite and not zero");
    }
    let direction = scope.frame.attitude.rotate(direction * (1.0 / length));
    let aim = layers.word("mode", &MODES, context.report).unwrap_or_default();
    View { item: item.clone(), it: Light { name, body: 0, position, direction, kind, aim } }
}

fn read_light(layers: &Layers<'_>, report: &mut Report) -> (Vec3<f64>, Vec3<f64>, LightKind) {
    let position = layers.numbers("pos", report).map_or(Vec3::ZERO, Vec3::from_array);
    let direction = layers.numbers("dir", report);
    let direction = direction.map_or(Vec3::new(0.0, 0.0, -1.0), Vec3::from_array);
    // `directional` is the old way to write `type`. The strongest layer that has
    // one of them decides.
    let mut kind = LightKind::Spot;
    for &element in layers.elements() {
        let layer = Layers::only(element);
        let words = [("true", LightKind::Directional), ("false", LightKind::Spot)];
        let old = layer.word("directional", &words, report);
        let new = layer.word("type", &LIGHTS, report);
        if old.is_some() && new.is_some() {
            report.error_at(
                element,
                "directional",
                "'type' and 'directional' mean the same, so only one can be given",
            );
        }
        kind = new.or(old).unwrap_or(kind);
    }
    (position, direction, kind)
}

/// Finds the body that a camera or light looks at.
pub(super) fn aim(context: &mut Context<'_, '_>, item: &Item<'_>, aim: Aim) -> Aim {
    let Item { element, scope } = item;
    // A name that does not exist is a mistake even if the mode does not need it.
    let target = element.value("target").filter(|target| !target.is_empty()).map(|target| {
        if target == "world" {
            return 0;
        }
        let name = scope.affixes.name(target);
        let found = context.names.find(Kind::Body, &name, *element, "target", context.report);
        found.map_or(0, |found| found.index)
    });
    match (aim, target) {
        (Aim::Body(_), Some(body)) => Aim::Body(body),
        (Aim::BodyCenter(_), Some(body)) => Aim::BodyCenter(body),
        (Aim::Body(_) | Aim::BodyCenter(_), None) => {
            let text = "without a body in 'target', this 'mode' has no effect";
            context.report.warn(*element, text);
            Aim::Fixed
        }
        _ => aim,
    }
}
