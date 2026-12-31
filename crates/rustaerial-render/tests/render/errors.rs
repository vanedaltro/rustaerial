//! What cannot be drawn is explained.

use std::fs;
use std::sync::Arc;

use rustaerial_math::Vec3;
use rustaerial_model::scene::{
    HeightField, Material, Mesh, Shape, ShapeKind, Texture, TextureRole,
};
use rustaerial_model::{HeightFieldSpec, State};
use rustaerial_render::{Camera, Driver, Gpu, Image, Overlay, PixelOrder, RenderError, World};

use crate::{draw, renderer, shapes};

#[test]
fn impossible_sizes_and_cameras_are_refused() {
    if !rustaerial_render::can_test() {
        return;
    }
    let world = shapes("<geom size='1'/>");
    let mut renderer = renderer();
    let most = renderer.gpu().largest_side();
    let good = world.overview();
    let mut image = Image::default();
    let mut draw = |camera: &Camera, size| {
        renderer.draw(&world, camera, &Overlay::new(), size, PixelOrder::Rgba, &mut image)
    };
    for size in [[0, 10], [10, 0], [most + 1, 10], [u32::MAX, u32::MAX]] {
        let error = draw(&good, size).unwrap_err();
        assert!(matches!(error, RenderError::Size { .. }), "{error}");
    }
    for camera in [
        Camera { field_of_view: 0.0, ..good },
        Camera { field_of_view: f64::NAN, ..good },
        Camera { field_of_view: 4.0, ..good },
        Camera { near: 0.0, ..good },
        Camera { position: good.position * f64::INFINITY, ..good },
    ] {
        let error = draw(&camera, [10, 10]).unwrap_err();
        assert!(matches!(error, RenderError::Request(_)), "{error}");
    }
    // It still works afterwards.
    draw(&good, [10, 10]).unwrap();
}

#[test]
fn a_failed_simulation_leaves_everything_where_it_was() {
    let mut world = shapes("<body pos='0 0 2'><freejoint/><geom size='.1'/></body>");
    let mut state = State::new(world.model());
    state.positions[2] = f64::NAN;
    let error = world.update(&state).unwrap_err();
    assert!(error.to_string().contains("failed"), "{error}");
    assert_eq!(world.body(1).unwrap().position.z, 2.0);

    let other = shapes("<geom size='1'/>");
    let error = world.update(&State::new(other.model())).unwrap_err();
    assert!(matches!(error, RenderError::State(_)), "{error}");
    let error = world.set_model(other.model().clone()).unwrap_err();
    assert!(matches!(error, RenderError::State(_)), "{error}");
}

#[test]
fn what_is_not_drawn_is_named() {
    let world = shapes("<geom size='1'/>");
    assert_eq!(world.left_out(), [] as [String; 0]);
    let world = crate::world(
        "<asset><texture name='bumps' type='2d' builtin='flat' width='2' height='2'/>
           <material name='mirror' reflectance='.5'/><material name='unused' reflectance='.5'/>
           <material name='rough'><layer role='normal' texture='bumps'/>
             <layer role='orm' texture='bumps'/><layer role='rgb' texture='bumps'/></material>
         </asset>
         <worldbody>
           <light name='day' type='image' texture='bumps'/><light intensity='100'/><light/>
           <light active='false' castshadow='true'/>
           <camera name='flat' projection='orthographic' fovy='1'/>
           <camera sensorsize='1 1' focal='1 1' resolution='9 9' principal='.1 0'
             distortion='.1'/>
           <camera sensorsize='1 1' focal='0 1' resolution='9 9'/>
           <geom size='1' material='mirror'/><geom size='1' material='rough'/>
           <geom size='1' material='rough'/>
         </worldbody>",
    );
    assert_eq!(
        world.left_out(),
        [
            "material 'mirror' is drawn without 'reflectance': nothing is mirrored",
            "material 'rough' is drawn without its textures for normal, orm",
            "camera 'flat' sees like one without 'orthographic': straight, and to its middle",
            "camera 1 sees like one without 'distortion' and 'principal': straight, and to its middle",
            "camera 2 has no focal length for its width: that for its height counts",
            "light 'day' is not drawn: light from a picture is not possible",
            "light 1 is drawn without 'intensity': 'diffuse' is its strength",
            "only light 1 casts a shadow: there is room for one",
        ]
    );
    assert_eq!(world.camera(2).unwrap().stretch, 1.0);
    let lights = "<light castshadow='false'/>".repeat(17);
    let world = shapes(&format!("{lights}<geom size='1'/>"));
    assert_eq!(world.left_out(), ["only the first 16 lights are drawn"]);
}

/// A KTX file is kept without its pixels, and the shape has the colour of its material.
#[test]
fn a_texture_that_is_not_read_is_named() {
    let text = "<mujoco><asset><texture name='t' type='2d' file='a.ktx'/>
                <material name='m' texture='t'/></asset>
                <worldbody><geom size='1' material='m'/></worldbody></mujoco>";
    let files = rustaerial_format::Memory::new().with("main.xml", text).with("a.ktx", "nothing");
    let loaded = rustaerial_format::Loader::new().with_files(&files).load_file("main.xml").unwrap();
    let world = World::new(Arc::new(loaded.model), &loaded.scene).unwrap();
    assert_eq!(world.left_out(), ["texture 't' is not drawn: KTX files are not read"]);
}

/// A scene that no loader makes: numbers of things that do not exist, and sizes that do not
/// fit.
#[test]
fn a_scene_with_mistakes_is_drawn_as_far_as_possible() {
    let loaded = rustaerial_format::Loader::new()
        .load_text("<mujoco><worldbody><geom size='1'/></worldbody></mujoco>", "")
        .unwrap();
    let mut scene = loaded.scene;
    let ball = scene.shapes[0].clone();
    let textures = vec![(TextureRole::Color, 0), (TextureRole::ColorAndOpacity, 7)];
    scene.materials = vec![Material { textures, ..Material::default() }];
    let (width, height, pixels) = (9, 9, vec![1; 5].into());
    scene.textures = vec![Texture { width, height, channels: 3, pixels, ..Texture::default() }];
    let mesh = Mesh {
        vertices: vec![Vec3::new(1.0, 0.0, 0.0), Vec3::new(f32::NAN, 0.0, 0.0), Vec3::ZERO],
        triangles: vec![[0, 1, 2], [0, 1, 9], [2, 2, 2]],
        texture_points: vec![[0.0; 2]],
        texture_triangles: vec![[5; 3]; 3],
        ..Mesh::default()
    };
    scene.meshes = vec![mesh, Mesh::default()];
    let grid = HeightFieldSpec { rows: 3, columns: 3, ..HeightFieldSpec::default() };
    scene.height_fields =
        vec![HeightField { grid, ..HeightField::default() }, HeightField::default()];
    let kinds = [
        ShapeKind::Mesh { mesh: 0 },
        ShapeKind::Mesh { mesh: 1 },
        ShapeKind::Mesh { mesh: 2 },
        ShapeKind::HeightField { field: 0 },
        ShapeKind::HeightField { field: 1 },
        ShapeKind::HeightField { field: 2 },
        ShapeKind::Box { half_lengths: Vec3::ZERO },
    ];
    let shape = |kind| Shape { kind, material: Some(0), ..ball.clone() };
    scene.shapes.extend(kinds.map(shape));
    scene.shapes.push(Shape { material: Some(9), ..ball });
    let world = World::new(Arc::new(loaded.model), &scene).unwrap();
    let missing = |text: &&String| text.contains("does not exist");
    assert_eq!(world.left_out().iter().filter(missing).count(), 2, "{:?}", world.left_out());
    if rustaerial_render::can_test() {
        draw(&world, &Camera::look_at(Vec3::splat(3.0), Vec3::ZERO), &Overlay::new());
    }
}

#[test]
fn a_file_has_the_same_picture_and_is_not_replaced() {
    if !rustaerial_render::can_test() {
        return;
    }
    let world = shapes("<geom size='1' rgba='.9 .3 .1 1'/>");
    let image = draw(&world, &world.overview(), &Overlay::new());
    let folder = tempfile::tempdir().unwrap();
    let path = folder.path().join("ball.png");
    image.write_png(&path, false).unwrap();

    let decoder = png::Decoder::new(std::io::BufReader::new(fs::File::open(&path).unwrap()));
    let mut reader = decoder.read_info().unwrap();
    let mut pixels = vec![0; reader.output_buffer_size().unwrap()];
    let info = reader.next_frame(&mut pixels).unwrap();
    assert_eq!((info.width, info.height), (image.width(), image.height()));
    for (written, drawn) in pixels.as_chunks::<3>().0.iter().zip(image.pixels().as_chunks::<4>().0)
    {
        assert_eq!(written, &drawn[..3]);
    }

    let before = fs::read(&path).unwrap();
    let error = image.write_png(&path, false).unwrap_err();
    assert!(error.to_string().contains("exists already"), "{error}");
    assert_eq!(fs::read(&path).unwrap(), before);
    image.write_png(&path, true).unwrap();
    let error = image.write_png(&folder.path().join("no/such/folder.png"), true).unwrap_err();
    assert!(matches!(error, RenderError::File { .. }), "{error}");
}

#[test]
fn the_software_driver_is_found_or_missed_with_advice() {
    match Gpu::open(Driver::Software) {
        Ok(gpu) => assert!(gpu.info().is_software, "{:?}", gpu.info()),
        Err(RenderError::NoDevice(why)) => {
            let advice = if cfg!(target_os = "macos") { "graphics card" } else { "mesa" };
            assert!(why.contains(advice), "{why}");
        }
        Err(other) => panic!("{other}"),
    }
}
