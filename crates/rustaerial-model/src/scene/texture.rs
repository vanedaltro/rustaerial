use std::fmt::{self, Debug, Formatter};
use std::sync::Arc;

/// A picture on surfaces, or around everything.
#[derive(Clone, Default, PartialEq)]
pub struct Texture {
    /// Its name.
    pub name: String,
    /// How it lies on a shape.
    pub kind: TextureKind,
    /// Its columns.
    pub width: usize,
    /// Its rows. For a cube with six sides, `6 * width`: right, left, up, down, front and
    /// back, which are +x, -x, +y, -y, +z and -z of the shape. With as many rows as columns,
    /// all sides are the same.
    pub height: usize,
    /// How many bytes a pixel has: 1 for grey, 3 for red, green and blue, and 4 with
    /// opacity.
    pub channels: usize,
    /// Whether its values are said to be sRGB. If not, the file did not say it, or says that
    /// they are amounts.
    pub is_srgb: bool,
    /// All pixels in rows from the top, each from the left. Copies share them. Empty for a
    /// KTX file, which is not read.
    pub pixels: Arc<[u8]>,
}

/// Without the pixels, which can be millions.
impl Debug for Texture {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        f.debug_struct("Texture")
            .field("name", &self.name)
            .field("kind", &self.kind)
            .field("width", &self.width)
            .field("height", &self.height)
            .field("channels", &self.channels)
            .field("is_srgb", &self.is_srgb)
            .finish_non_exhaustive()
    }
}

/// How a picture lies on a shape.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum TextureKind {
    /// Flat.
    Flat,
    /// The six sides of a cube around the shape, seen from its middle.
    #[default]
    Cube,
    /// A cube around the whole world, infinitely far away. The first one of a model is
    /// shown.
    Sky,
}

/// What a texture says about a surface.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TextureRole {
    /// Its colour.
    Color,
    /// How much light from all sides reaches it.
    Occlusion,
    /// How rough it is.
    Roughness,
    /// Whether it is metal.
    Metallic,
    /// Small bumps, as directions.
    Normal,
    /// How much it hides.
    Opacity,
    /// The light that it gives by itself.
    Emissive,
    /// Colour and opacity.
    ColorAndOpacity,
    /// Occlusion, roughness and metal in one picture.
    Packed,
}
