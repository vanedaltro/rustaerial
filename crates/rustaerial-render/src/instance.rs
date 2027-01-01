//! One thing to draw, in the form in which the graphics card reads it.

use rustaerial_math::{Frame, Vec3};

use crate::Rgba;

/// How many numbers an instance has. `shader.wgsl` reads them as eight vectors.
pub(crate) const INSTANCE_SIZE: usize = 32;

/// A solid with its place, size and look. Plain numbers, because these need no unsafe
/// code on their way to the card.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Instance(pub [f32; INSTANCE_SIZE]);

/// How a surface looks.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Look {
    pub color: Rgba,
    /// 0 for paint and plastic, 1 for bare metal.
    pub metallic: f32,
    /// 0 for a mirror, 1 for chalk.
    pub roughness: f32,
    /// How much of its colour it shines by itself.
    pub emission: f32,
    /// How strongly paint and plastic reflect: 0.5 is usual.
    pub specular: f32,
    /// Whether light changes its colour.
    pub is_lit: bool,
}

/// How a picture lies on a surface.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) enum Mapping {
    /// There is none.
    #[default]
    None,
    /// The place of a corner in a flat picture is multiplied by `scale`, and `offset` is added.
    Flat { scale: [f64; 2], offset: [f64; 2] },
    /// The direction from the middle of a cube is that of the place on the shape, multiplied
    /// by this.
    Cube(Vec3<f64>),
}

impl Look {
    /// The same colour in any light.
    pub fn flat(color: Rgba) -> Self {
        Self { color, metallic: 0.0, roughness: 1.0, emission: 0.0, specular: 0.0, is_lit: false }
    }
}

impl Instance {
    /// A solid at this pose relative to the camera, in axes of the world. Its corners are
    /// multiplied by `size`, and then the ends of a capsule move apart by `half_length`.
    pub fn new(pose: &Frame<f64>, size: Vec3<f64>, half_length: f64, look: &Look) -> Self {
        let Frame { rotation, position } = pose;
        let [red, green, blue] = [0, 1, 2].map(|part| linear(look.color[part]));
        let rows = [
            [rotation.x.x, rotation.x.y, rotation.x.z, position.x],
            [rotation.y.x, rotation.y.y, rotation.y.z, position.y],
            [rotation.z.x, rotation.z.y, rotation.z.z, position.z],
            [size.x, size.y, size.z, half_length],
        ];
        let mut numbers = [0.0; INSTANCE_SIZE];
        for (number, value) in numbers.iter_mut().zip(rows.into_iter().flatten()) {
            *number = narrow(value);
        }
        numbers[16..20].copy_from_slice(&[red, green, blue, look.color[3]]);
        numbers[20..24].copy_from_slice(&[
            look.metallic,
            look.roughness,
            look.emission,
            look.specular,
        ]);
        numbers[24] = f32::from(u8::from(look.is_lit));
        Self(numbers)
    }

    /// The same with a picture.
    pub fn with_picture(mut self, mapping: Mapping) -> Self {
        let (kind, numbers) = match mapping {
            Mapping::None => return self,
            Mapping::Flat { scale: [a, b], offset: [c, d] } => (1.0, [a, b, c, d]),
            Mapping::Cube(factors) => (2.0, [factors.x, factors.y, factors.z, 0.0]),
        };
        self.0[25] = kind;
        self.0[28..32].copy_from_slice(&numbers.map(narrow));
        self
    }

    /// The same with the numbers of its body and shape, for segmentation.
    pub fn with_numbers(mut self, body: usize, shape: usize) -> Self {
        // Exact up to 2^24, and no card draws so many.
        #[allow(clippy::cast_precision_loss, reason = "see above")]
        self.0[26..28].copy_from_slice(&[body as f32, shape as f32]);
        self
    }

    /// The same for something that is no shape of a body, such as a tendon.
    pub fn without_numbers(mut self) -> Self {
        self.0[26..28].fill(-1.0);
        self
    }

    pub fn opacity(&self) -> f32 {
        self.0[19]
    }
}

/// The amount of light of a value from a file or for a screen, IEC 61966-2-1.
pub(crate) fn linear(value: f32) -> f32 {
    let value = value.clamp(0.0, 1.0);
    if value <= 0.04045 { value / 12.92 } else { ((value + 0.055) / 1.055).powf(2.4) }
}

/// The card has only 32 bits. Places are relative to the camera, so what is near stays
/// exact however far both are from the origin.
#[allow(clippy::cast_possible_truncation, reason = "that is what it is for")]
pub(crate) fn narrow(value: f64) -> f32 {
    value as f32
}
