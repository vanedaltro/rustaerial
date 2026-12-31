//! Colours, light and shadow.

use std::sync::Arc;

use rustaerial_math::Vec3;
use rustaerial_render::{Arrow, Camera, DepthImage, Highlight, Image, Overlay, PixelOrder, World};

use crate::{SIZE, draw, point, renderer, shapes, world};

/// From a byte of a picture to an amount of light, IEC 61966-2-1.
fn light(byte: u8) -> f64 {
    let value = f64::from(byte) / 255.0;
    if value <= 0.04045 { value / 12.92 } else { ((value + 0.055) / 1.055).powf(2.4) }
}

#[test]
fn colours_are_those_of_the_file() {
    if !rustaerial_render::can_test() {
        return;
    }
    // Nothing but its own light is left of a surface that reflects nothing and is black
    // otherwise, so an arrow, which light does not change, shows the way of a colour
    // through the card.
    let world = shapes("<geom size='.1' pos='50 0 0'/>");
    let camera = Camera::look_at(Vec3::ZERO, point(1.0, 0.0, 0.0));
    for color in [[0.2, 0.5, 0.8], [1.0, 0.0, 0.0], [0.01, 0.99, 0.5]] {
        let [red, green, blue] = color;
        let arrow = Arrow {
            from: point(3.0, 0.0, -1.0),
            to: point(3.0, 0.0, 1.0),
            width: 0.5,
            color: [red, green, blue, 1.0],
        };
        let image = draw(&world, &camera, &Overlay { arrows: vec![arrow], ..Overlay::default() });
        let [found @ .., opacity] = image.pixel(160, 160).unwrap();
        assert_eq!(opacity, 255);
        for (found, wanted) in found.into_iter().zip(color) {
            assert!((f32::from(found) - wanted * 255.0).abs() <= 1.0, "{color:?}: {found}");
        }
    }
}

/// A floor of chalk without highlights, seen from above, under light from straight above.
#[test]
fn light_adds_up_as_the_formula_says() {
    if !rustaerial_render::can_test() {
        return;
    }
    for (value, angle) in [(0.5_f64, 0.0_f64), (0.5, 60.0), (0.9, 30.0)] {
        let world = world(&format!(
            "<asset><material name='chalk' rgba='{value} {value} {value} 1' specular='0'
               roughness='1'/></asset>
             <worldbody><light directional='true' dir='{} 0 {}'/>
               <geom type='plane' size='5 5 1' material='chalk'/></worldbody>",
            angle.to_radians().sin(),
            -angle.to_radians().cos()
        ));
        let camera = Camera::look_at(point(0.0, 0.0, 3.0), Vec3::ZERO);
        let image = draw(&world, &camera, &Overlay::new());
        let found = image.pixel(160, 120).unwrap().map(light);
        let color = ((value + 0.055) / 1.055).powf(2.4);
        // Even chalk is a mirror at a low angle, C. Schlick's term: this much light is
        // reflected at once, and from chalk nearly evenly to all sides.
        let half = (angle.to_radians() / 2.0).cos();
        let mirror = |half: f64| (1.0 - half).powi(5);
        let facing = angle.to_radians().cos();
        // MuJoCo's usual lights as amounts: 0.7 for that of the model, 0.4 for that at the
        // camera, and 0.1 everywhere. Their highlights are as strong as they are.
        let [sun, front, all] = [0.7_f64, 0.4, 0.1].map(|v| ((v + 0.055) / 1.055).powf(2.4));
        let matte = sun * facing * color * (1.0 - mirror(half));
        // 1/4 is the microfacet term for roughness 1, straight ahead.
        let shine = sun * facing * mirror(half) * 0.5 / (facing + 1.0);
        let expected = matte + shine + (front + all + 0.22) * color;
        assert!((found[0] - expected).abs() < 0.006, "{value}, {angle}: {found:?}, {expected}");
        assert_eq!(found[0], found[2]);
    }
}

#[test]
fn a_shadow_is_where_the_light_does_not_reach() {
    if !rustaerial_render::can_test() {
        return;
    }
    // The sun shines at 45 degrees along x, so the ball 1 m above the floor has the middle
    // of its shadow at x = 1. It is as wide as the ball, and longer by the root of 2.
    // Chalk, because the light at the camera has a highlight in the middle otherwise.
    let world = world(
        "<asset><material name='chalk' specular='0' roughness='1'/></asset>
         <worldbody><light directional='true' dir='1 0 -1'/>
           <geom type='plane' size='5 5 1' material='chalk'/>
           <body pos='0 0 1'><freejoint/><geom size='.25'/></body></worldbody>",
    );
    let camera = Camera::look_at(point(1.0, 0.0, 4.0), point(1.0, 0.0, 0.0));
    let image = draw(&world, &camera, &Overlay::new());
    let at = |x: f64, y: f64| {
        let place = camera.project(point(x, y, 0.0), SIZE).unwrap();
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "inside")]
        light(image.pixel(place.x as u32, place.y as u32).unwrap()[0])
    };
    let lit = at(1.0, 0.8);
    let long = 0.25 * 2.0_f64.sqrt();
    // A hand's breadth inside and outside of each end.
    for (x, y) in [(1.0, 0.0), (1.0, 0.22), (1.0, -0.22), (1.0 + long - 0.03, 0.0)] {
        assert!(at(x, y) < lit * 0.6, "({x}, {y}): {}, {lit}", at(x, y));
    }
    assert!(at(1.0 - long + 0.04, 0.0) < lit * 0.6);
    for (x, y) in [(1.0, 0.28), (1.0, -0.28), (1.0 + long + 0.03, 0.0)] {
        assert!((at(x, y) / lit - 1.0).abs() < 0.03, "({x}, {y}): {}, {lit}", at(x, y));
    }
}

/// Seen through two panes, the nearer one counts more, however the file orders them.
#[test]
fn panes_are_mixed_from_the_farthest_to_the_nearest() {
    if !rustaerial_render::can_test() {
        return;
    }
    let pane = |x: f64, color: &str| {
        format!("<geom type='box' size='.01 5 5' pos='{x} 0 0' material='{color}'/>")
    };
    let (red, blue) = (pane(2.0, "red"), pane(4.0, "blue"));
    for panes in [format!("{red}{blue}"), format!("{blue}{red}")] {
        // Only their own light.
        let world = world(&format!(
            "<visual><headlight active='false'/></visual>
             <asset><material name='red' rgba='1 0 0 .5' emission='1' specular='0'/>
               <material name='blue' rgba='0 0 1 .5' emission='1' specular='0'/></asset>
             <worldbody><light active='false'/>{panes}</worldbody>"
        ));
        for (eye, near, far) in [(Vec3::ZERO, 0, 2), (point(6.0, 0.0, 0.0), 2, 0)] {
            let camera = Camera::look_at(eye, point(3.0, 0.0, 0.0));
            let image = draw(&world, &camera, &Overlay::new());
            let found = image.pixel(160, 120).unwrap().map(light);
            // Half of the near one, half of the other half from the far one, and the rest is what
            // is behind both.
            let behind = [204, 222, 240].map(|byte| light(byte) * 0.25);
            for (part, own) in [(near, 0.5), (far, 0.25), (1, 0.0)] {
                let expected = own + behind[part];
                assert!((found[part] - expected).abs() < 0.02, "from {eye:?}: {found:?}");
            }
        }
    }
}

/// The shadow map ends somewhere, and a shadow that goes on there fades away.
#[test]
fn a_long_shadow_fades_at_the_end_of_the_map() {
    if !rustaerial_render::can_test() {
        return;
    }
    // A bar along x beside the view, whose shadow lies in the middle of it.
    let world = world(
        "<asset><material name='chalk' specular='0' roughness='1'/></asset>
         <worldbody><light directional='true' dir='0 1 -1'/>
           <geom type='plane' size='0 0 1' material='chalk'/>
           <geom type='box' size='30 .1 .1' pos='0 -1 1'/>
           <body pos='0 1 .1'><freejoint/><geom size='.1'/></body></worldbody>",
    );
    let mut camera = Camera::look_at(point(0.0, 1.0, 3.0), point(0.0, 1.0, 0.0));
    camera.field_of_view = 1.6;
    let image = draw(&world, &camera, &Overlay::new());
    // The map is as wide as `shaded` in `plan.rs` says.
    let (center, radius) = world.focus();
    let end = radius * 2.0 + (camera.position - center).norm() * 0.5;
    let at = |x: f64, y: f64| {
        let place = camera.project(point(x, y, 0.0), SIZE).unwrap();
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "inside")]
        light(image.pixel(place.x as u32, place.y as u32).unwrap()[0])
    };
    // How much of the shadow is there, beside the lit floor at the same distance.
    let depth = |share: f64| 1.0 - at(end * share, 0.0) / at(end * share, 0.5);
    let whole = depth(0.7);
    assert!(whole > 0.3, "{whole}");
    let half = depth(0.92) / whole;
    assert!((0.3..0.7).contains(&half), "{half}");
    assert!(depth(0.98) / whole < 0.15 && depth(1.05).abs() < 0.03);
}

#[test]
fn a_flat_floor_has_no_shadow_of_its_own() {
    if !rustaerial_render::can_test() {
        return;
    }
    for light in ["directional='true' dir='1 2 -1'", "pos='1 1 4'", "type='point' pos='0 0 2'"] {
        let world = shapes(&format!(
            "<light {light}/><geom type='plane' size='5 5 1'/>
             <body pos='0 0 .5'><freejoint/><geom size='.1' group='4'/></body>"
        ));
        let camera = Camera::look_at(point(1.0, 1.0, 3.0), point(0.8, 0.8, 0.0));
        let image = draw(&world, &camera, &Overlay::new());
        // Neighbours are nearly equal everywhere if there are no stripes.
        for row in 1..SIZE[1] {
            for column in 1..SIZE[0] {
                let here = image.pixel(column, row).unwrap()[0];
                for other in [image.pixel(column - 1, row), image.pixel(column, row - 1)] {
                    assert!(here.abs_diff(other.unwrap()[0]) <= 4, "{light}: {column}, {row}");
                }
            }
        }
    }
}

#[test]
fn both_orders_show_the_same_and_a_picture_is_always_the_same() {
    if !rustaerial_render::can_test() {
        return;
    }
    let world = shapes(
        "<light pos='0 0 3'/><geom type='plane' size='0 0 1' rgba='.2 .5 .3 1'/>
         <geom size='.3' pos='0 0 .5' rgba='.9 .2 .1 1'/>
         <geom size='.3' pos='.3 .3 .5' rgba='.1 .2 .9 .5'/>",
    );
    let camera = world.overview();
    let mut renderer = renderer();
    let mut draw = |order| {
        let mut image = Image::default();
        renderer.draw(&world, &camera, &Overlay::new(), SIZE, order, &mut image).unwrap();
        image
    };
    let (first, other, again) =
        (draw(PixelOrder::Rgba), draw(PixelOrder::Bgra), draw(PixelOrder::Rgba));
    assert_eq!(first, again);
    for row in 0..SIZE[1] {
        for column in 0..SIZE[0] {
            assert_eq!(first.pixel(column, row), other.pixel(column, row));
            // Also behind what lets light through.
            assert_eq!(first.pixel(column, row).unwrap()[3], 255);
        }
    }
}

#[test]
fn a_highlight_changes_only_its_body() {
    if !rustaerial_render::can_test() {
        return;
    }
    let world = shapes(
        "<body pos='0 -.3 0'><freejoint/><geom size='.2'/></body>
         <body pos='0 .3 0'><freejoint/><geom size='.2'/></body>",
    );
    let camera = Camera::look_at(point(2.0, 0.0, 0.0), Vec3::ZERO);
    let plain = draw(&world, &camera, &Overlay::new());
    let highlights = vec![Highlight { body: 2, color: [1.0, 0.5, 0.0, 0.6] }];
    let marked = draw(&world, &camera, &Overlay { highlights, ..Overlay::default() });
    let at = |y| {
        let place = camera.project(point(0.2, y, 0.0), SIZE).unwrap();
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "inside")]
        (place.x as u32, place.y as u32)
    };
    let ((x, y), (other_x, other_y)) = (at(-0.3), at(0.3));
    assert_eq!(plain.pixel(x, y), marked.pixel(x, y));
    let [red, _, blue, _] = marked.pixel(other_x, other_y).unwrap();
    assert!(red > blue + 60, "{red}, {blue}");
}

/// The rules of MuJoCo's lights, without the light at the camera and that from all sides.
#[test]
fn lights_get_weaker_as_the_file_says() {
    if !rustaerial_render::can_test() {
        return;
    }
    let camera = Camera::look_at(point(0.0, 0.0, 3.0), Vec3::ZERO);
    let amount = |light: &str, x: f64| {
        let world = world(&format!(
            "<visual><headlight active='false'/></visual>
             <asset><material name='chalk' rgba='1 1 1 1' specular='0' roughness='1'/></asset>
             <worldbody><light castshadow='false' {light}/>
               <geom type='plane' size='5 5 1' material='chalk'/></worldbody>",
        ));
        let image = draw(&world, &camera, &Overlay::new());
        let place = camera.project(point(x, 0.0, 0.0), SIZE).unwrap();
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "inside")]
        let pixel = image.pixel(place.x as u32, place.y as u32).unwrap().map(self::light);
        [pixel[0], pixel[1], pixel[2]]
    };
    let linear = |value: f64| ((value + 0.055) / 1.055).powf(2.4);
    let near = |found: [f64; 3], expected: [f64; 3]| {
        // One step of a byte is up to 0.009 here, and the Fresnel term takes 0.1 %.
        let differences = found.iter().zip(expected).map(|(a, b)| (a - b).abs());
        assert!(differences.fold(0.0, f64::max) < 0.012, "{found:?}, not {expected:?}");
    };
    let down = "pos='0 0 2' dir='0 0 -1'";
    // Its colour, and a divisor of 1 + 0.25 * 2 + 0.125 * 4 = 2.
    let color = [linear(0.9), linear(0.5), linear(0.3)];
    let half = color.map(|part| part / 2.0);
    let weak = "attenuation='1 .25 .125' diffuse='.9 .5 .3'";
    near(amount(&format!("type='point' {down} {weak}"), 0.0), half);
    // The sun is everywhere as strong, and what it adds everywhere does not depend on the angle.
    near(amount(&format!("type='directional' dir='0 0 -1' {weak}"), 0.0), color);
    let level = "type='directional' dir='1 0 0' ambient='.5 .5 .5'";
    near(amount(level, 0.0), [linear(0.5); 3]);
    // Beside the axis: the cosine once for the surface, and three times for the exponent.
    let cosine = 2.0 / 0.8_f64.hypot(2.0);
    let spot = format!("{down} exponent='3' cutoff='30' diffuse='1 1 1'");
    near(amount(&spot, 0.8), [cosine.powi(4); 3]);
    // 30 degrees end at 1.15 m.
    near(amount(&spot, 1.2), [0.0; 3]);
    near(amount("active='false' pos='0 0 2'", 0.0), [0.0; 3]);
}

#[test]
fn only_some_shapes_and_lights_cast_shadows() {
    if !rustaerial_render::can_test() {
        return;
    }
    let camera = Camera::look_at(point(1.0, 0.0, 4.0), point(1.0, 0.0, 0.0));
    // The light at 45 degrees moves the shadow of the ball to the middle of the picture.
    let shade = |lights: &str, geom: &str| {
        let world = world(&format!(
            "<worldbody>{lights}<geom type='plane' size='5 5 1'/>
             <geom size='.25' pos='0 0 1' {geom}/></worldbody>"
        ));
        let image = draw(&world, &camera, &Overlay::new());
        light(image.pixel(160, 120).unwrap()[0])
    };
    let sun = "<light type='directional' dir='1 0 -1'/>";
    let without = "<light type='directional' dir='1 0 -1' castshadow='false'/>";
    let lit = shade(without, "");
    assert!(shade(sun, "") < 0.7 * lit);
    assert!((shade(sun, "castshadow='false'") / lit - 1.0).abs() < 0.02);
    assert!((shade(sun, "rgba='1 1 1 .5'") / lit - 1.0).abs() < 0.02);
    // The first one that casts any, although it is not the first.
    let other = "<light type='directional' dir='-1 0 -1' castshadow='false'/>";
    assert!(shade(&format!("{other}{sun}"), "") < 0.8 * shade(&format!("{other}{without}"), ""));
}

/// Opacity only counts in a texture with the role `rgba`.
#[test]
fn light_goes_through_a_texture() {
    if !rustaerial_render::can_test() {
        return;
    }
    let mut content = Vec::new();
    let mut encoder = png::Encoder::new(&mut content, 1, 1);
    encoder.set_color(png::ColorType::Rgba);
    let mut writer = encoder.write_header().unwrap();
    writer.write_image_data(&[0, 255, 0, 0]).unwrap();
    writer.finish().unwrap();
    let camera = Camera::look_at(Vec3::ZERO, point(1.0, 0.0, 0.0));
    for (role, is_clear) in [("rgb", false), ("rgba", true)] {
        let text = format!(
            "<mujoco><asset><texture name='t' type='2d' file='a.png' nchannel='4'/>
             <material name='m'><layer role='{role}' texture='t'/></material></asset>
             <worldbody><geom type='box' size='.1 1 1' pos='2 0 0' material='m'/>
             <geom type='box' size='.1 1 1' pos='3 0 0' rgba='1 0 0 1'/></worldbody></mujoco>"
        );
        let files =
            rustaerial_format::Memory::new().with("main.xml", text).with("a.png", content.clone());
        let loader = rustaerial_format::Loader::new();
        let loaded = loader.with_files(&files).load_file("main.xml").unwrap();
        let world = World::new(Arc::new(loaded.model), &loaded.scene).unwrap();
        let [red, green, ..] = draw(&world, &camera, &Overlay::new()).pixel(160, 120).unwrap();
        assert_eq!(red > green, is_clear, "{role}: {red}, {green}");
        let mut depth = DepthImage::default();
        renderer().draw_depth(&world, &camera, SIZE, &mut depth).unwrap();
        let wall = if is_clear { 2.9 } else { 1.9 };
        assert!((depth.distance(160, 120).unwrap() - wall).abs() < 1e-4);
    }
}
