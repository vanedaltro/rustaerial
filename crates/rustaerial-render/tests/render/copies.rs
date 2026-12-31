//! Many cameras in many copies at once.

use rustaerial_model::State;
use rustaerial_render::{
    Camera, CameraImages, CameraRequest, DepthImage, Image, Overlay, PixelOrder, RenderError,
    SegmentImage, World,
};

use crate::{point, renderer, world};

/// Two cameras on a drone that looks at a wall, and a third one that stands still.
fn hall() -> World {
    world(
        "<worldbody>
           <light pos='0 0 6' dir='.3 0 -1'/>
           <geom type='plane' size='0 0 1' rgba='.6 .7 .6 1'/>
           <geom type='box' size='.5 50 50' pos='10.5 0 0' rgba='.8 .5 .3 1'/>
           <camera name='still' pos='-3 -3 3' xyaxes='1 -1 0 .4 .4 1'/>
           <body pos='8 0 2'><freejoint/>
             <geom type='box' size='.1 .1 .02' rgba='.2 .3 .8 1'/>
             <camera name='front' xyaxes='0 -1 0 0 0 1' fovy='60'/>
             <camera name='down' pos='0 0 -.03' fovy='90'/>
           </body>
         </worldbody>",
    )
}

/// Moves the drone of a copy.
fn place(copy: usize, world: &mut World) -> Result<(), RenderError> {
    let mut state = State::new(world.model());
    let far = f64::from(u32::try_from(copy).unwrap());
    state.positions[0] = 8.0 - 0.05 * far;
    state.positions[2] = 2.0 + 0.01 * far;
    world.update(&state)
}

fn request(cameras: Vec<usize>, width: u32, height: u32) -> CameraRequest {
    CameraRequest { cameras, width, height, color: true, depth: true, segmentation: true }
}

/// The requirement: a camera faces a wall 2 m away. With 100 copies of three cameras, more than
/// one trip to the card is needed.
#[test]
fn every_copy_measures_its_own_wall() {
    if !rustaerial_render::can_test() {
        return;
    }
    let (mut world, mut images) = (hall(), CameraImages::default());
    let [width, height] = [32, 24];
    let request = request(vec![1, 0, 2], width, height);
    renderer().draw_copies(&mut world, 100, place, &request, &mut images).unwrap();
    let CameraImages { copies, cameras, colors, depths, bodies, shapes, .. } = &images;
    assert_eq!((*copies, *cameras, images.width, images.height), (100, 3, 32, 24));
    let pixels = (width * height) as usize;
    let count = 100 * 3 * pixels;
    assert_eq!([depths.len(), bodies.len(), shapes.len(), colors.len() / 3], [count; 4]);
    let views = depths.chunks(pixels).zip(shapes.chunks(pixels)).zip(bodies.chunks(pixels));
    for (number, ((depths, shapes), bodies)) in views.enumerate() {
        let (copy, camera) = (number / 3, number % 3);
        let far = f64::from(u32::try_from(copy).unwrap());
        let middle = pixels / 2 + width as usize / 2;
        let found = f64::from(depths[middle]);
        match camera {
            0 => {
                let wall = 2.0 + 0.05 * far;
                assert!((found - wall).abs() < 1e-3, "copy {copy}: {found}, not {wall}");
                assert_eq!((bodies[middle], shapes[middle]), (0, 1));
            }
            2 => {
                let floor = 1.97 + 0.01 * far;
                assert!((found - floor).abs() < 1e-3, "copy {copy}: {found}, not {floor}");
                assert_eq!((bodies[middle], shapes[middle]), (0, 0));
            }
            _ => {}
        }
    }
}

/// Whatever is beside it, a camera sees the same as alone.
#[test]
fn a_camera_among_many_sees_what_it_sees_alone() {
    if !rustaerial_render::can_test() {
        return;
    }
    let (mut world, mut images) = (hall(), CameraImages::default());
    let mut renderer = renderer();
    let size = [48, 40];
    renderer
        .draw_copies(&mut world, 5, place, &request(vec![0, 1, 2], size[0], size[1]), &mut images)
        .unwrap();
    let pixels = (size[0] * size[1]) as usize;
    for copy in 0..5 {
        place(copy, &mut world).unwrap();
        for number in 0..3 {
            let camera = world.camera(number).unwrap();
            let from = (copy * 3 + number) * pixels;
            // Cards round the place of a corner in the whole picture, which can move an edge
            // over the middle of a pixel.
            let is_nearly_none = |count: usize| {
                assert!(count * 50 < pixels, "copy {copy}, camera {number}: {count} differ");
            };
            let mut depth = DepthImage::default();
            renderer.draw_depth(&world, &camera, size, &mut depth).unwrap();
            let pairs = depth.distances().iter().zip(&images.depths[from..from + pixels]);
            let far = pairs.filter(|(alone, among)| (*alone - *among).abs() > 1e-4 * **alone);
            is_nearly_none(far.count());
            let mut segments = SegmentImage::default();
            renderer.draw_segments(&world, &camera, size, &mut segments).unwrap();
            for (alone, among) in
                [(segments.bodies(), &images.bodies), (segments.shapes(), &images.shapes)]
            {
                let pairs = alone.iter().zip(&among[from..from + pixels]);
                is_nearly_none(pairs.filter(|(alone, among)| alone != among).count());
            }
            let mut image = Image::default();
            let (order, none) = (PixelOrder::Rgba, Overlay::new());
            renderer.draw(&world, &camera, &none, size, order, &mut image).unwrap();
            let colors = &images.colors[3 * from..3 * (from + pixels)];
            let pairs = image.pixels().as_chunks::<4>().0.iter().zip(colors.as_chunks::<3>().0);
            // Only the edge of a shadow is not the same, which has fewer pixels here.
            let differ = pairs.filter(|(alone, among)| {
                alone.iter().zip(*among).any(|(alone, among)| alone.abs_diff(*among) > 3)
            });
            is_nearly_none(differ.count());
        }
    }
}

/// The shadow for a camera is as fine as its own distance asks for, also if another one of the
/// same request is far away.
#[test]
fn a_camera_far_away_changes_no_shadow_of_another() {
    if !rustaerial_render::can_test() {
        return;
    }
    let mut world = world(
        "<worldbody>
           <light directional='true' dir='.3 0 -1'/>
           <geom type='plane' size='0 0 1' rgba='.8 .8 .8 1'/>
           <camera name='near' pos='0 0 3'/>
           <camera name='far' pos='0 0 200'/>
           <body pos='0 0 .6'><freejoint/><geom type='box' size='.25 .25 .05'/></body>
         </worldbody>",
    );
    let mut renderer = renderer();
    let mut colors = |cameras: Vec<usize>| {
        let request =
            CameraRequest { depth: false, segmentation: false, ..request(cameras, 96, 96) };
        let mut images = CameraImages::default();
        renderer.draw_copies(&mut world, 1, |_, _| Ok(()), &request, &mut images).unwrap();
        images.colors
    };
    let alone = colors(vec![0]);
    // Cards round the place of a corner in the whole picture, see above.
    for (cameras, from) in [(vec![0, 1], 0), (vec![1, 0], alone.len())] {
        let among = &colors(cameras)[from..from + alone.len()];
        let pairs = alone.as_chunks::<3>().0.iter().zip(among.as_chunks::<3>().0);
        let differ = pairs.filter(|(alone, among)| {
            alone.iter().zip(*among).any(|(alone, among)| alone.abs_diff(*among) > 6)
        });
        let differ = differ.count();
        assert!(differ < 20, "{differ} of {} pixels", 96 * 96);
    }
}

#[test]
fn only_what_is_asked_for_is_filled_in() {
    if !rustaerial_render::can_test() {
        return;
    }
    let (mut world, mut images) = (hall(), CameraImages::default());
    let mut renderer = renderer();
    let mut draw =
        |world: &mut World, images: &mut CameraImages, copies, request: &CameraRequest| {
            renderer.draw_copies(world, copies, place, request, images)
        };
    let all = request(vec![0], 8, 8);
    draw(&mut world, &mut images, 2, &all).unwrap();
    let depth = CameraRequest { color: false, segmentation: false, ..all.clone() };
    draw(&mut world, &mut images, 3, &depth).unwrap();
    assert_eq!(images.depths.len(), 3 * 64);
    assert!(images.colors.is_empty() && images.bodies.is_empty() && images.shapes.is_empty());
    let segments = CameraRequest { color: false, depth: false, ..all.clone() };
    draw(&mut world, &mut images, 1, &segments).unwrap();
    assert!(images.depths.is_empty() && images.bodies.len() == 64);
    for (copies, cameras) in [(0, vec![0]), (4, vec![])] {
        draw(&mut world, &mut images, copies, &CameraRequest { cameras, ..all.clone() }).unwrap();
        assert!(images.colors.is_empty() && images.depths.is_empty());
    }
}

#[test]
fn impossible_requests_are_refused() {
    if !rustaerial_render::can_test() {
        return;
    }
    let (mut world, mut images) = (hall(), CameraImages::default());
    let mut renderer = renderer();
    let good = request(vec![0], 8, 8);
    for (copies, request, expected) in [
        (1, CameraRequest { cameras: vec![0, 3], ..good.clone() }, "there is no camera 3"),
        (1, CameraRequest { width: 0, ..good.clone() }, "a picture of 0 by 8 pixels"),
        (usize::MAX, good.clone(), "there is no memory for"),
        (usize::MAX / 1000, good.clone(), "there is no memory for"),
    ] {
        let error = renderer.draw_copies(&mut world, copies, place, &request, &mut images);
        let error = error.unwrap_err().to_string();
        assert!(error.contains(expected), "{error}");
    }
    // A copy whose simulation failed.
    let fail = |copy: usize, world: &mut World| {
        let mut state = State::new(world.model());
        state.positions[0] = if copy == 1 { f64::NAN } else { 0.0 };
        world.update(&state)
    };
    let error = renderer.draw_copies(&mut world, 2, fail, &good, &mut images).unwrap_err();
    assert!(matches!(error, RenderError::State(_)), "{error}");
    renderer.draw_copies(&mut world, 1, place, &good, &mut images).unwrap();
}

#[test]
fn shapes_that_let_light_through_have_no_number() {
    if !rustaerial_render::can_test() {
        return;
    }
    let world = crate::shapes(
        "<geom type='box' size='.1 1 1' pos='2 0 0' rgba='1 1 1 .5'/>
         <geom type='box' size='.1 .5 1' pos='3 .5 0'/>",
    );
    let camera = Camera::look_at(point(0.0, 0.0, 0.0), point(1.0, 0.0, 0.0));
    let mut segments = SegmentImage::default();
    renderer().draw_segments(&world, &camera, [40, 40], &mut segments).unwrap();
    assert_eq!((segments.width(), segments.height()), (40, 40));
    // Left is y above zero.
    assert_eq!(segments.at(18, 20), Some((0, 1)));
    assert_eq!(segments.at(30, 20), None);
    assert_eq!(segments.at(40, 0), None);
}
