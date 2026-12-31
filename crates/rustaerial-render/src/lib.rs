//! Draws models of rustaerial into pictures, with or without a window or display.
//!
//! 1. [`Gpu::open`] opens a graphics card, or a driver that draws with the processor.
//! 2. A [`World`] has the shapes, cameras and lights of a model.
//!    [`World::update`] moves them to where a [`State`](rustaerial_model::State) has them.
//! 3. A [`Renderer`] draws what a [`Camera`] sees into an [`Image`], with an [`Overlay`] of
//!    arrows, trails and other things on top, or into a [`DepthImage`] or a [`SegmentImage`].
//!    [`Renderer::draw_copies`] does all of these for many cameras and copies at once.
//!
//! Drawing only reads the state, so it never changes a simulation.
//!
//! # Conventions
//!
//! | What | Rule |
//! |---|---|
//! | World | As everywhere in rustaerial: metres; x forward, y left, z up; right-handed |
//! | Camera | It looks along its own -z axis; x is to the right in the picture and y up |
//! | Field of view | The angle between the top and the bottom edge of the picture. Pixels are square |
//! | Pixels | The first one is at the top left. Places in a picture begin at its top left corner, so the middle of the first pixel is at (0.5, 0.5) |
//! | Depth | The distance in metres along the axis of the camera, not along the line of sight. Infinite where nothing is |
//! | Numbers | Those of bodies and shapes in the model, and -1 where nothing is. What light goes through counts as nothing, for depth too |
//! | Colours | Those of files, of [`Rgba`] and of pictures are sRGB values. Light is added up as amounts of light, and turned into sRGB at the end |
//! | Triangles | Seen from outside, the corners go against the clock. The back is not drawn |
//!
//! Inside, all places are relative to the camera before they become numbers with 32 bits,
//! so a drone that is 100 km away from the origin looks as good as one beside it.

mod camera;
mod error;
mod geometry;
mod gpu;
mod image;
mod instance;
mod lights;
mod looks;
mod overlay;
mod pictures;
mod pipelines;
mod plan;
mod renderer;
mod shadow;
mod target;
mod views;
mod world;

pub use camera::{Camera, Projection};
pub use error::RenderError;
#[doc(hidden)]
pub use gpu::can_test;
pub use gpu::{DeviceInfo, Driver, Gpu};
pub use image::{CameraImages, DepthImage, Image, PixelOrder, SegmentImage};
pub use overlay::{Arrow, Axes, Highlight, Line, Overlay, Point, Trail};
pub use renderer::{CameraRequest, Renderer};
pub use world::{GROUPS, World};

/// Red, green, blue and opacity, from 0 to 1, as files and screens have them (sRGB).
pub type Rgba = [f32; 4];
