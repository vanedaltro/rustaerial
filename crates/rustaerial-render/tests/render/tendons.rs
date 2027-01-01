//! Ropes are drawn where the model says that they are.

use rustaerial_model::State;
use rustaerial_render::{Camera, Overlay, SegmentImage, World};

use crate::{SIZE, depth, draw, point, renderer, world};

/// A rope from a place at the left to a ball that hangs 1 m lower at the right.
const ROPE: &str = "
    <worldbody>
      <site name='left' pos='0 0.5 1'/>
      <body name='load' pos='0 -0.5 0'>
        <joint name='swing' type='slide' axis='0 0 1'/>
        <geom size='0.05'/><site name='eye'/>
      </body>
    </worldbody>
    <tendon><spatial width='0.02' rgba='1 0 0 1'>
      <site site='left'/><site site='eye'/>
    </spatial></tendon>";

/// It sees 2 m across and 1.5 m up, with 160 pixels for a metre, and looks along x.
fn camera() -> Camera {
    let mut camera = Camera::look_at(point(-5.0, 0.0, 0.5), point(0.0, 0.0, 0.5));
    camera.field_of_view = 2.0 * (0.75_f64 / 5.0).atan();
    camera
}

fn segments(world: &World) -> SegmentImage {
    let mut image = SegmentImage::default();
    renderer().draw_segments(world, &camera(), SIZE, &mut image).unwrap();
    image
}

#[test]
fn a_rope_goes_from_place_to_place_and_follows_them() {
    if !rustaerial_render::can_test() {
        return;
    }
    let mut world = world(ROPE);
    let middle = draw(&world, &camera(), &Overlay::new()).pixel(160, 120).unwrap();
    assert!(middle[0] > 60 && middle[1] < middle[0] / 2, "{middle:?}");
    // It is 2 cm thick to each side, so a little nearer than the plane through its middle.
    let distance = depth(&world, &camera()).distance(160, 120).unwrap();
    assert!((distance - 4.98).abs() < 2e-3, "{distance}");

    // If the ball is as high as the other end, the rope is level.
    let model = std::sync::Arc::clone(world.model());
    let mut state = State::new(&model);
    state.positions[0] = 1.0;
    world.update(&state).unwrap();
    let image = depth(&world, &camera());
    let high = image.distance(160, 40).unwrap();
    assert!((high - 4.98).abs() < 2e-3, "{high}");
    assert!(image.distance(160, 120).is_none_or(|distance| distance > 10.0));
}

/// A tendon is no shape of a body, so a picture of numbers has none for it.
#[test]
fn a_rope_has_no_number() {
    if !rustaerial_render::can_test() {
        return;
    }
    let world = world(ROPE);
    assert_eq!(world.shapes().count(), 1);
    let image = segments(&world);
    let at = 120 * SIZE[0] as usize + 160;
    assert_eq!([image.bodies()[at], image.shapes()[at]], [-1, -1]);
    // The ball in front of its end has one.
    let at = 200 * SIZE[0] as usize + 240;
    assert_eq!([image.bodies()[at], image.shapes()[at]], [1, 0]);
}

/// Around a drum there are two straight parts, and only one if the rope does not touch it.
#[test]
fn a_rope_around_a_drum_has_two_straight_parts() {
    if !rustaerial_render::can_test() {
        return;
    }
    let drum = |height: f64| {
        world(&format!(
            "<worldbody>
               <site name='left' pos='0 0.5 0'/><site name='right' pos='0 -0.5 0'/>
               <geom name='drum' type='cylinder' size='0.2 0.01' pos='0 0 {height}'
                 euler='0 90 0' rgba='0 0 0 0'/>
               <site name='over' pos='0 0 2'/>
             </worldbody>
             <tendon><spatial width='0.02'>
               <site site='left'/><geom geom='drum' sidesite='over'/><site site='right'/>
             </spatial></tendon>"
        ))
    };
    let at = |world: &World, y: f64, z: f64| {
        let pixel = camera().project(point(0.0, y, z), SIZE).unwrap();
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "in the picture"
        )]
        let found = depth(world, &camera()).distance(pixel.x as u32, pixel.y as u32);
        found.is_some_and(|distance| distance < 5.0)
    };
    // The rope leaves the drum where its direction is that of the circle: the tangent from a
    // point at the distance 0.5 touches the circle of radius 0.2 at the angle acos(0.4).
    let angle = 0.4_f64.acos();
    let [y, z] = [0.2 * angle.cos(), 0.2 * angle.sin()];
    let world = drum(0.0);
    for side in [1.0, -1.0] {
        let [y, z] = [f64::midpoint(0.5, y) * side, 0.5 * z];
        assert!(at(&world, y, z), "{side}");
    }
    assert!(!at(&world, 0.0, 0.0));
    let world = drum(-1.0);
    assert!(at(&world, 0.0, 0.0) && at(&world, 0.3, 0.0));
}
