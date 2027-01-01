//! What is drawn, compared with what the camera and the shapes say. Most of these tests need
//! a graphics card, or a driver that draws with the processor, and say so without one.

// The other files here use them, so they are public, but there is nobody to read about them.
#![allow(missing_docs, clippy::missing_panics_doc, clippy::must_use_candidate)]

mod colors;
mod copies;
mod errors;
mod mujoco;
mod places;
mod stored;
mod tendons;

use std::sync::Arc;

use rustaerial_math::Vec3;
use rustaerial_model::State;
use rustaerial_render::{
    Camera, DepthImage, Driver, Gpu, Image, Overlay, PixelOrder, Renderer, World,
};

pub const SIZE: [u32; 2] = [320, 240];

pub fn renderer() -> Renderer {
    let gpu = Gpu::open(Driver::Best).expect("these tests need something that draws");
    Renderer::new(gpu).unwrap()
}

/// A world with this content of `mujoco`.
pub fn world(content: &str) -> World {
    let text = format!("<mujoco>{content}</mujoco>");
    let loaded = rustaerial_format::Loader::new()
        .load_text(&text, "")
        .unwrap_or_else(|error| panic!("{error}"));
    let model = Arc::new(loaded.model);
    let mut world = World::new(Arc::clone(&model), &loaded.scene).unwrap();
    world.update(&State::new(&model)).unwrap();
    world
}

/// A world from a file in `tests/data/scenes`.
pub fn scene(name: &str) -> World {
    let path = format!("{}/tests/data/scenes/{name}.xml", env!("CARGO_MANIFEST_DIR"));
    let loaded = rustaerial_format::load_file(path).unwrap_or_else(|error| panic!("{error}"));
    World::new(Arc::new(loaded.model), &loaded.scene).unwrap()
}

/// A world with these shapes.
pub fn shapes(shapes: &str) -> World {
    world(&format!("<worldbody>{shapes}</worldbody>"))
}

pub fn draw(world: &World, camera: &Camera, overlay: &Overlay) -> Image {
    let mut image = Image::default();
    renderer().draw(world, camera, overlay, SIZE, PixelOrder::Rgba, &mut image).unwrap();
    image
}

pub fn depth(world: &World, camera: &Camera) -> DepthImage {
    let mut image = DepthImage::default();
    renderer().draw_depth(world, camera, SIZE, &mut image).unwrap();
    image
}

pub fn point(x: f64, y: f64, z: f64) -> Vec3<f64> {
    Vec3::new(x, y, z)
}
