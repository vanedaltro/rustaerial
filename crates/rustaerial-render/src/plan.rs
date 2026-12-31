//! What the card has to draw for some cameras, as plain numbers.

use std::ops::Range;

use rustaerial_math::Vec3;

use crate::instance::{INSTANCE_SIZE, narrow};
use crate::lights::MOST_LIGHTS;
use crate::shadow::ShadowView;
use crate::world::{Batch, BatchKind, Batches};
use crate::{Camera, Overlay, PixelOrder, World};

/// The numbers of `Frame` in the shader.
const FRAME_SIZE: usize = 68 + 24 * MOST_LIGHTS;
/// The numbers from one frame to the next, which cards want as a multiple of 256 bytes.
const FRAME_STEP: usize = FRAME_SIZE.next_multiple_of(64);
/// The bytes that the shader reads.
pub(crate) const FRAME_BYTES: u64 = FRAME_SIZE as u64 * 4;

/// The views of one trip to the card. Each has instances, runs and a frame of its own, so
/// they can be of different copies of a world.
#[derive(Default)]
pub(crate) struct Plan {
    pub instances: Vec<[f32; INSTANCE_SIZE]>,
    pub batches: Batches,
    pub frames: Vec<f32>,
    pub views: Vec<Planned>,
    /// The part of the shadow map for a view, and the number of the view.
    pub shadows: Vec<(Tile, usize)>,
    order: Vec<(f64, usize)>,
}

/// A view, and where it is in the picture that all share.
#[derive(Clone, Debug)]
pub(crate) struct Planned {
    pub batches: Range<usize>,
    /// Where its frame begins, in bytes.
    pub frame: u32,
    pub corner: [u32; 2],
    pub near: f32,
}

/// A square in a shadow map.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Tile {
    pub corner: [u32; 2],
    /// Its width in pixels.
    pub pixels: u32,
    /// The width of the whole map.
    pub map: u32,
}

/// What a view looks like, apart from its world.
#[derive(Clone, Copy)]
pub(crate) struct Request<'r> {
    pub camera: &'r Camera,
    pub overlay: &'r Overlay,
    pub size: [u32; 2],
    pub corner: [u32; 2],
    pub order: PixelOrder,
    pub tile: Tile,
}

impl Plan {
    pub fn clear(&mut self) {
        self.instances.clear();
        self.batches.clear();
        self.frames.clear();
        self.views.clear();
        self.shadows.clear();
    }

    /// Adds a view.
    pub fn add(&mut self, world: &World, request: &Request<'_>) {
        let Request { camera, overlay, size, corner, tile, .. } = *request;
        let start = self.batches.begin();
        let (instances, batches) = (&mut self.instances, &mut self.batches);
        let highlights = &overlay.highlights;
        world.draw(camera.position, highlights, instances, batches, &mut self.order);
        overlay.draw(camera, size[1], &mut |solid, instance| {
            let is_clear = instance.opacity() < 1.0;
            let kind = if is_clear { BatchKind::Clear } else { BatchKind::Overlay };
            batches.push(Batch::new(solid as usize, 0, instances.len(), kind));
            instances.push(instance.0);
        });

        let numbers = frame_numbers(world, request);
        if numbers.casts_shadow {
            self.shadows.push((tile, self.views.len()));
        }
        // There are far fewer views than 2^32 bytes of frames.
        let frame = u32::try_from(self.frames.len() * 4).unwrap_or(u32::MAX);
        self.frames.extend(numbers.frame);
        self.frames.resize(self.frames.len().next_multiple_of(FRAME_STEP), 0.0);
        let batches = start..self.batches.all().len();
        self.views.push(Planned { batches, frame, corner, near: narrow(camera.near) });
    }
}

/// The sphere whose shadows matter for a camera at this place.
fn shaded(world: &World, eye: Vec3<f64>) -> (Vec3<f64>, f64) {
    let (center, radius) = world.focus();
    // Seen from near, a small part of a large world has to have a sharp shadow. From far
    // away, the shadows of things around the middle matter too.
    (center, radius * 2.0 + (eye - center).norm() * 0.5)
}

struct Numbers {
    frame: [f32; FRAME_SIZE],
    casts_shadow: bool,
}

/// The numbers of `Frame` in the shader.
fn frame_numbers(world: &World, request: &Request<'_>) -> Numbers {
    let Request { camera, size: [width, height], order, tile, .. } = *request;
    let eye = camera.position;
    let mut numbers = [0.0; FRAME_SIZE];
    let mut set = |at: usize, values: &[f32]| {
        numbers[at..at + values.len()].copy_from_slice(values);
    };
    let by_columns = |matrix: [[f64; 4]; 4]| -> [f32; 16] {
        // The shader has matrices by columns.
        std::array::from_fn(|at| narrow(matrix[at % 4][at / 4]))
    };
    set(0, &by_columns(camera.clip_from_relative(width, height)));

    let (mut count, mut pixel) = (0.0, 0.0);
    let mut casts_shadow = false;
    for (place, (lamp, is_casting)) in (68..).step_by(24).zip(world.lamps()) {
        if is_casting {
            let shadow = ShadowView::new(&lamp, eye, shaded(world, eye), tile.pixels);
            set(16, &by_columns(shadow.clip_from_relative));
            pixel = narrow(shadow.pixel);
            casts_shadow = true;
        }
        set(place, &lamp.numbers(eye, is_casting));
        count += 1.0;
    }
    let part = |pixels: u32| narrow(f64::from(pixels) / f64::from(tile.map));
    set(32, &[part(tile.corner[0]), part(tile.corner[1]), part(tile.pixels), part(1)]);
    let swapped = f32::from(u8::from(order == PixelOrder::Bgra));
    set(36, &[pixel, swapped, count]);
    let around = &world.around;
    set(40, &around.diffuse);
    set(44, &around.specular);
    set(48, &around.ambient);
    set(52, &[around.sky, around.ground]);

    // Where the right and the upper edge of the picture are from its middle, 1 m ahead.
    let axes = camera.axes().transpose();
    let up = (camera.field_of_view / 2.0).tan();
    let right = up * f64::from(width) / f64::from(height) / camera.stretch;
    let vectors = [axes.x * right, axes.y * up, axes.z * -1.0];
    for (at, vector) in [56, 60, 64].into_iter().zip(vectors) {
        set(at, &vector.to_array().map(narrow));
    }
    Numbers { frame: numbers, casts_shadow }
}
