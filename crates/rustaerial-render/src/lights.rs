//! What shines, as the shader wants it.
//!
//! The rules are those of OpenGL's fixed lights, with which MuJoCo draws: `diffuse` gets weaker
//! with the angle to the surface, a spot gets weaker away from its axis by a power of the
//! cosine, and `attenuation` has the parts of a divisor for the distance. As there, `range` and
//! `intensity` do nothing; they are for physically exact renderers.

use rustaerial_math::Vec3;
use rustaerial_model::scene::{Headlight, Light, LightKind};

use crate::camera::attitude_towards;
use crate::instance::{linear, narrow};
use crate::views::{Bodies, Place, View};

/// How many lights can shine at once. The shader has room for so many.
pub(crate) const MOST_LIGHTS: usize = 16;

/// An amount of red, green and blue light.
type Amount = [f32; 3];

/// A light that shines now.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Lamp {
    pub position: Vec3<f64>,
    pub direction: Vec3<f64>,
    pub kind: LightKind,
    pub diffuse: Amount,
    /// The strength of highlights. It is that of `diffuse` for the usual values.
    pub specular: Amount,
    pub ambient: Amount,
    pub attenuation: [f64; 3],
    /// Half the angle of the cone of a spot.
    pub cutoff: f64,
    pub exponent: f64,
}

/// A light of a model.
pub(crate) struct Shining {
    pub view: View,
    lamp: Lamp,
}

/// Light that does not come from a place in the world.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Around {
    /// From the camera.
    pub diffuse: Amount,
    pub specular: Amount,
    /// Everywhere the same.
    pub ambient: Amount,
    /// Straight from above and from below. Without them, everything in a shadow would look
    /// flat.
    pub sky: f32,
    pub ground: f32,
}

fn amount(color: [f64; 3]) -> Amount {
    color.map(|part| linear(narrow(part)))
}

/// How strong highlights are, if those with `usual` values are as strong as the light itself.
fn highlights(specular: [f64; 3], usual: [f64; 3], usual_diffuse: [f64; 3]) -> Amount {
    let (own, usual, diffuse) = (amount(specular), amount(usual), amount(usual_diffuse));
    std::array::from_fn(|part| own[part] / usual[part] * diffuse[part])
}

impl Lamp {
    /// The light of a scene, still in its body.
    fn new(light: &Light) -> Self {
        let usual = Light::default();
        Self {
            position: light.position,
            direction: light.direction,
            kind: light.kind,
            diffuse: amount(light.diffuse),
            specular: highlights(light.specular, usual.specular, usual.diffuse),
            ambient: amount(light.ambient),
            attenuation: light.attenuation,
            cutoff: light.cutoff.clamp(0.0, std::f64::consts::PI),
            exponent: light.exponent.max(0.0),
        }
    }

    /// The sun, for models without lights.
    pub fn sun() -> Self {
        let direction = Vec3::new(-0.4, -0.55, -1.0) * (1.0 / 1.4625_f64.sqrt());
        Self::new(&Light { direction, kind: LightKind::Directional, ..Light::default() })
    }

    /// The numbers of `Light` in the shader, with the place relative to the camera.
    pub fn numbers(&self, eye: Vec3<f64>, casts_shadow: bool) -> [f32; 24] {
        let is_spot = self.kind == LightKind::Spot;
        let is_far = self.kind == LightKind::Directional;
        // A cosine below -1 is that of no direction, so there is no edge.
        let edge = if is_spot { self.cutoff.cos() } else { -2.0 };
        let exponent = if is_spot { self.exponent } else { 0.0 };
        let [constant, distance, square] =
            if is_far { [1.0, 0.0, 0.0] } else { self.attenuation.map(|part| part.max(0.0)) };
        let place = self.position - eye;
        let [red, green, blue] = self.diffuse;
        let [shine_red, shine_green, shine_blue] = self.specular;
        let [all_red, all_green, all_blue] = self.ambient;
        let flag = |is_so: bool| f32::from(u8::from(is_so));
        [
            narrow(place.x),
            narrow(place.y),
            narrow(place.z),
            flag(!is_far),
            narrow(self.direction.x),
            narrow(self.direction.y),
            narrow(self.direction.z),
            narrow(edge),
            red,
            green,
            blue,
            narrow(exponent),
            shine_red,
            shine_green,
            shine_blue,
            flag(casts_shadow),
            narrow(constant),
            narrow(distance),
            narrow(square),
            0.0,
            all_red,
            all_green,
            all_blue,
            0.0,
        ]
    }
}

impl Shining {
    pub fn new(light: &Light, at_start: &Bodies<'_>) -> Self {
        let attitude = attitude_towards(Vec3::ZERO, light.direction);
        let place = Place { body: light.body, position: light.position, attitude };
        Self { view: View::new(at_start, &place, light.aim), lamp: Lamp::new(light) }
    }

    /// Where it is now.
    pub fn lamp(&self, bodies: &Bodies<'_>) -> Lamp {
        let pose = self.view.pose(bodies);
        let direction = pose.attitude.rotate(Vec3::new(0.0, 0.0, -1.0));
        Lamp { position: pose.position, direction, ..self.lamp }
    }
}

impl Around {
    pub fn new(headlight: &Headlight) -> Self {
        // `auto` leaves it to the program, and MuJoCo's own switches it on.
        if headlight.is_active == Some(false) {
            let none = [0.0; 3];
            return Self { diffuse: none, specular: none, ambient: none, sky: 0.0, ground: 0.0 };
        }
        let usual = Headlight::default();
        Self {
            diffuse: amount(headlight.diffuse),
            specular: highlights(headlight.specular, usual.specular, usual.diffuse),
            ambient: amount(headlight.ambient),
            sky: 0.22,
            ground: 0.12,
        }
    }
}
