//! `camera` and `light`. The checks are those of MuJoCo 4.2.0, see THIRD-PARTY.md.

use rustaerial_math::Vec3;
use rustaerial_model::scene::{Aim, Camera, Headlight, Lens, Light, LightKind};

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

const LENSES: [(&str, Lens); 3] = [
    ("perspective", Lens::Perspective),
    ("orthographic", Lens::Orthographic),
    ("fisheye", Lens::Fisheye),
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
        lens(layers, report);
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
    let lens = lens(&layers, context.report);
    if lens.field_of_view >= std::f64::consts::PI {
        context.report.error(*element, "the field of view must be below 180 degrees");
    }
    let (position, attitude) = (pose.position, pose.attitude);
    let aim = layers.word("mode", &MODES, context.report).unwrap_or_default();
    let it = Camera { name, position, attitude, aim, ..lens };
    View { item: item.clone(), it }
}

/// How the camera sees. The angle is from `fovy` or from the size of the sensor.
fn lens(layers: &Layers<'_>, report: &mut Report) -> Camera {
    let Some(&element) = layers.elements().last() else { return Camera::default() };
    let kind = layers.word("projection", &LENSES, report).unwrap_or_default();
    let distortion = layers.some_numbers("distortion", [0.0; 8], report);
    let mut pair = |name| layers.numbers::<2>(name, report);
    let [width, height] = pair("sensorsize").unwrap_or_default();
    let [across, focal] = pair("focal").unwrap_or_default();
    let [across_pixels, focal_pixels] = pair("focalpixel").unwrap_or_default();
    let principal = pair("principal").unwrap_or_default();
    let principal_pixels = pair("principalpixel").unwrap_or_default();
    let has_lens = ["focal", "focalpixel", "principal", "principalpixel"]
        .into_iter()
        .any(|name| pair(name).is_some_and(|pair| pair != [0.0; 2]));
    let resolution: Option<[i32; 2]> = layers.integers("resolution", report);
    // In degrees, also if the other angles of the file are not.
    let angle = layers.number("fovy", report).unwrap_or(45.0).to_radians();
    let [columns, rows] = resolution.unwrap_or([1, 1]);
    let mut camera = Camera {
        field_of_view: angle,
        lens: kind,
        distortion,
        resolution: [columns, rows].map(|size| u32::try_from(size).unwrap_or(0)),
        ..Camera::default()
    };
    let is_default = element.parent().is_some_and(|around| around.name() == "default");
    if !(width > 0.0 && height > 0.0) {
        // A default can leave the rest to the elements.
        if has_lens && !is_default {
            report.error(element, "a focal length or principal point also needs 'sensorsize'");
        }
        return camera;
    }
    if columns <= 0 || rows <= 0 {
        report.error(element, "'sensorsize' needs a 'resolution' above zero");
        return camera;
    }
    let shift = |pixels: f64, all: i32, length: f64, size: f64| {
        if pixels == 0.0 { length / size } else { pixels / f64::from(all) }
    };
    camera.lens_shift = [
        shift(principal_pixels[0], columns, principal[0], width),
        shift(principal_pixels[1], rows, principal[1], height),
    ];
    camera.stretch = {
        let density = [f64::from(columns) / width, f64::from(rows) / height];
        let length = |focal, pixels, density| if pixels == 0.0 { focal } else { pixels / density };
        let lengths =
            length(across, across_pixels, density[0]) / length(focal, focal_pixels, density[1]);
        // One pixel is no resolution. Then it is as if there were square ones.
        if [columns, rows] == [1, 1] { lengths } else { lengths * density[0] / density[1] }
    };
    // MuJoCo calculates this with 32 bits.
    #[allow(clippy::cast_possible_truncation, reason = "as in MuJoCo")]
    let (height, focal, focal_pixels) = (height as f32, focal as f32, focal_pixels as f32);
    #[allow(clippy::cast_precision_loss, reason = "as in MuJoCo")]
    let pixels_per_length = rows as f32 / height;
    let focal = if focal_pixels == 0.0 { focal } else { focal_pixels / pixels_per_length };
    // Only this step has 64 bits, because with 32 each platform rounds it differently.
    camera.field_of_view = 2.0 * f64::from(height / 2.0).atan2(f64::from(focal));
    camera
}

/// Compiles a light. The number of its body is set at the end.
pub(super) fn light<'a>(context: &mut Context<'a, '_>, item: &Item<'a>) -> View<'a, Light> {
    let Item { element, scope } = item;
    let layers = context.layers(*element, scope);
    let light = read_light(&layers, context.report);
    let index = context.scene.lights.len();
    let name = context.names.add(Kind::Light, *element, scope, index, context.report);
    let texture = reference(context, item, &layers, Kind::Texture, "texture");
    let position = scope.frame.point(light.position);
    check_position(position, *element, context.report);
    let length = light.direction.norm();
    if !(length >= 1e-14 && length.is_finite()) {
        context.report.error_at(*element, "dir", "the direction must be finite and not zero");
    }
    let direction = scope.frame.attitude.rotate(light.direction * (1.0 / length));
    let aim = layers.word("mode", &MODES, context.report).unwrap_or_default();
    View { item: item.clone(), it: Light { name, position, direction, aim, texture, ..light } }
}

/// The attributes that can also stand in a default class.
fn read_light(layers: &Layers<'_>, report: &mut Report) -> Light {
    let usual = Light::default();
    let position = layers.numbers("pos", report).map_or(usual.position, Vec3::from_array);
    let direction = layers.numbers("dir", report).map_or(usual.direction, Vec3::from_array);
    // `directional` is the old way to write `type`. The strongest layer that has
    // one of them decides.
    let mut kind = usual.kind;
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
    let [diffuse, specular, ambient] =
        colors(layers, [usual.diffuse, usual.specular, usual.ambient], report);
    let mut number = |name, usual| layers.number(name, report).unwrap_or(usual);
    Light {
        position,
        direction,
        kind,
        diffuse,
        specular,
        ambient,
        // In degrees, also if the other angles of the file are not.
        cutoff: number("cutoff", usual.cutoff.to_degrees()).to_radians(),
        exponent: number("exponent", usual.exponent),
        intensity: number("intensity", usual.intensity),
        range: number("range", usual.range),
        softness: number("softness", usual.softness),
        bulb_radius: number("bulbradius", usual.bulb_radius),
        attenuation: layers.numbers("attenuation", report).unwrap_or(usual.attenuation),
        is_active: layers.boolean("active", report).unwrap_or(usual.is_active),
        casts_shadow: layers.boolean("castshadow", report).unwrap_or(usual.casts_shadow),
        ..usual
    }
}

/// `diffuse`, `specular` and `ambient`.
fn colors(layers: &Layers<'_>, usual: [[f64; 3]; 3], report: &mut Report) -> [[f64; 3]; 3] {
    let mut color = |name, usual| layers.numbers(name, report).unwrap_or(usual);
    [color("diffuse", usual[0]), color("specular", usual[1]), color("ambient", usual[2])]
}

/// Compiles the light of whoever looks. That of attached models has no effect, as in MuJoCo.
pub(super) fn headlight(context: &mut Context<'_, '_>) {
    // MuJoCo takes numbers too.
    const SWITCH: [(&str, Option<bool>); 6] = [
        ("false", Some(false)),
        ("true", Some(true)),
        ("auto", None),
        ("0", Some(false)),
        ("1", Some(true)),
        ("2", None),
    ];
    let sources = context.sources;
    let elements = sources[0].section("visual").filter(|element| element.name() == "headlight");
    for layer in elements.map(Layers::only) {
        let last = context.scene.headlight.clone();
        let report = &mut *context.report;
        let [diffuse, specular, ambient] =
            colors(&layer, [last.diffuse, last.specular, last.ambient], report);
        let is_active = layer.word("active", &SWITCH, report).unwrap_or(last.is_active);
        context.scene.headlight = Headlight { is_active, diffuse, specular, ambient };
    }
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
