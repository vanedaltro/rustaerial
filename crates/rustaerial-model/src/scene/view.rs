use rustaerial_math::{Quat, Vec3};

/// A place to look from.
#[derive(Clone, Debug, PartialEq)]
pub struct Camera {
    /// Empty, or a name that no other camera has.
    pub name: String,
    /// The number of the body. 0 is the world.
    pub body: usize,
    /// Its position in the body.
    pub position: Vec3<f64>,
    /// Its attitude in the body. It looks along -z, with y up. Length one.
    pub attitude: Quat<f64>,
    /// The angle between the top and the bottom of its picture, in radians.
    pub field_of_view: f64,
    /// How wide something square is in its picture, as a multiple of its height. 1 if it has
    /// one focal length for both directions, as nearly all have. Not above 0 if its file gives
    /// no usable one for the width.
    pub stretch: f64,
    /// How it makes a flat picture.
    pub lens: Lens,
    /// How its lens bends the picture: the numbers that `OpenCV` uses for the same lens. All
    /// zero for one without errors.
    pub distortion: [f64; 8],
    /// The columns and rows of its picture. One each if the file does not say it.
    pub resolution: [u32; 2],
    /// How far the axis of the lens is from the middle of the picture, to the right and up,
    /// as parts of its width and height.
    pub lens_shift: [f64; 2],
    /// Whether it follows a body.
    pub aim: Aim,
}

/// At the origin of the world, with square pixels and no field of view.
impl Default for Camera {
    fn default() -> Self {
        Self {
            name: String::new(),
            body: 0,
            position: Vec3::ZERO,
            attitude: Quat::IDENTITY,
            field_of_view: 0.0,
            stretch: 1.0,
            lens: Lens::Perspective,
            distortion: [0.0; 8],
            resolution: [0; 2],
            lens_shift: [0.0; 2],
            aim: Aim::Fixed,
        }
    }
}

/// How a camera makes a flat picture.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Lens {
    /// What is twice as far away has half the size.
    #[default]
    Perspective,
    /// Everything has the same size however far away it is. The field of view then means
    /// nothing.
    Orthographic,
    /// Nearly all of what is around it, bent.
    Fisheye,
}

/// How a camera or a light moves. Its position and attitude are those in the
/// reference pose of the model.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Aim {
    /// With its body.
    #[default]
    Fixed,
    /// It keeps its attitude in the world and its distance to its body.
    Track,
    /// The same, but the distance to the centre of mass of its body and of all
    /// bodies on it.
    TrackCenter,
    /// Its position moves with its body, and it looks at the origin of another.
    Body(usize),
    /// The same, but it looks at the centre of mass of the other body and of all
    /// bodies on it.
    BodyCenter(usize),
}

/// A source of light. Its colours are red, green and blue as in all files, usually from 0
/// to 1.
#[derive(Clone, Debug, PartialEq)]
pub struct Light {
    /// Empty, or a name that no other light has.
    pub name: String,
    /// The number of the body. 0 is the world.
    pub body: usize,
    /// Its position in the body.
    pub position: Vec3<f64>,
    /// Where it shines to, in body axes. Length one.
    pub direction: Vec3<f64>,
    /// How its light spreads.
    pub kind: LightKind,
    /// Whether it follows a body.
    pub aim: Aim,
    /// Whether it is on.
    pub is_active: bool,
    /// Whether shapes keep its light from others.
    pub casts_shadow: bool,
    /// The light that surfaces scatter to all sides.
    pub diffuse: [f64; 3],
    /// The light that makes highlights.
    pub specular: [f64; 3],
    /// What it adds to every surface in its reach, also to those that face away or lie in a
    /// shadow.
    pub ambient: [f64; 3],
    /// By how much it gets weaker with the distance d in metres: `1 / (a + b d + c d^2)`.
    pub attenuation: [f64; 3],
    /// For a spot, the angle in radians between its direction and the edge of the cone.
    pub cutoff: f64,
    /// For a spot, how fast it gets weaker towards the edge: the exponent of the cosine of
    /// the angle.
    pub exponent: f64,
    /// How strong it is in candela, for renderers that work with physical units. Zero says
    /// that the file has none.
    pub intensity: f64,
    /// How far it reaches in metres, for such renderers.
    pub range: f64,
    /// The part of the cone at its edge in which it fades out, for such renderers.
    pub softness: f64,
    /// Its own radius in metres, which makes shadows soft, for such renderers.
    pub bulb_radius: f64,
    /// For a light of the kind [`Image`](LightKind::Image), the picture in
    /// [`Scene::textures`](super::Scene::textures).
    pub texture: Option<usize>,
}

/// A spot that shines down, with the values that MuJoCo takes where a file has none.
impl Default for Light {
    fn default() -> Self {
        Self {
            name: String::new(),
            body: 0,
            position: Vec3::ZERO,
            direction: Vec3::new(0.0, 0.0, -1.0),
            kind: LightKind::Spot,
            aim: Aim::Fixed,
            is_active: true,
            casts_shadow: true,
            diffuse: [0.7; 3],
            specular: [0.3; 3],
            ambient: [0.0; 3],
            attenuation: [1.0, 0.0, 0.0],
            cutoff: std::f64::consts::FRAC_PI_4,
            exponent: 10.0,
            intensity: 0.0,
            range: 10.0,
            softness: 0.2,
            bulb_radius: 0.02,
            texture: None,
        }
    }
}

/// The light that every camera has with it. It shines where the camera looks and casts no
/// shadow.
#[derive(Clone, Debug, PartialEq)]
pub struct Headlight {
    /// Whether it is on. `None` leaves it to the program that draws.
    pub is_active: Option<bool>,
    /// The light that surfaces scatter to all sides.
    pub diffuse: [f64; 3],
    /// The light that makes highlights.
    pub specular: [f64; 3],
    /// What it adds everywhere.
    pub ambient: [f64; 3],
}

/// The values that MuJoCo takes where a file has none.
impl Default for Headlight {
    fn default() -> Self {
        Self { is_active: None, diffuse: [0.4; 3], specular: [0.5; 3], ambient: [0.1; 3] }
    }
}

/// The kinds of light.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum LightKind {
    /// In a cone.
    #[default]
    Spot,
    /// Everywhere in the same direction, like that of the sun.
    Directional,
    /// To all sides.
    Point,
    /// From all sides, as a picture shows them.
    Image,
}
