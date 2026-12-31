//! Shapes, meshes, cameras and lights.

use rustaerial_format::Loaded;
use rustaerial_math::Vec3;
use rustaerial_model::scene::{
    Aim, Lens, Light, LightKind, Material, Mesh, ShapeKind, Texture, TextureKind, TextureRole,
};

use crate::compare::{Expected, number};

/// Compares what the scene has, apart from sites and joints.
pub fn compare(loaded: &Loaded, expected: &mut Expected<'_>) {
    shapes(loaded, expected);
    sites(loaded, expected);
    meshes(loaded, expected);
    materials(loaded, expected);
    textures(loaded, expected);
    cameras(loaded, expected);
    lights(loaded, expected);
    let guided = |body: usize| loaded.scene.guided_bodies.iter().position(|other| *other == body);
    let bodies = 0..loaded.model.bodies().len();
    expected.same("body_mocapid", bodies.map(|body| guided(body).map_or(-1.0, number)));
}

/// The number that MuJoCo has for a kind of shape, and its three sizes.
fn kind(kind: ShapeKind, loaded: &Loaded) -> (f64, [f64; 3]) {
    match kind {
        ShapeKind::Plane { shown: [x, y] } => (0.0, [x, y, 0.0]),
        ShapeKind::Sphere { radius } => (2.0, [radius, 0.0, 0.0]),
        ShapeKind::Capsule { radius, half_length } => (3.0, [radius, half_length, 0.0]),
        ShapeKind::Ellipsoid { semi_axes } => (4.0, semi_axes.to_array()),
        ShapeKind::Cylinder { radius, half_length } => (5.0, [radius, half_length, 0.0]),
        ShapeKind::Box { half_lengths } => (6.0, half_lengths.to_array()),
        ShapeKind::HeightField { field } => {
            // MuJoCo keeps a box with about the same size.
            let grid = &loaded.scene.height_fields[field].grid;
            let highest = grid.heights.iter().copied().fold(0.0, f64::max);
            let [x, y] = grid.half_lengths;
            (1.0, [x, y, 0.25 * highest + 0.5 * grid.depth])
        }
        ShapeKind::Mesh { mesh } => {
            let vertices = &loaded.scene.meshes[mesh].vertices;
            let farthest = vertices.iter().fold([0.0f64; 3], |most, vertex| {
                let vertex = vertex.to_array();
                std::array::from_fn(|axis| most[axis].max(f64::from(vertex[axis]).abs()))
            });
            (7.0, farthest)
        }
    }
}

/// The sizes of MuJoCo without those that have no meaning for the shape, and
/// ours. Those of a mesh are compared with its vertices, which have 32 bits.
fn sizes(
    array: &str,
    kinds: impl Iterator<Item = ShapeKind>,
    loaded: &Loaded,
    expected: &mut Expected<'_>,
) {
    let mut theirs = expected.vectors(array).into_iter().map(Vec3::to_array).collect::<Vec<_>>();
    let mut ours = Vec::new();
    for (index, shape) in kinds.enumerate() {
        let mut size = kind(shape, loaded).1;
        if let Some(theirs) = theirs.get_mut(index) {
            match shape {
                ShapeKind::Sphere { .. } => (theirs[1], theirs[2]) = (0.0, 0.0),
                ShapeKind::Plane { .. }
                | ShapeKind::Capsule { .. }
                | ShapeKind::Cylinder { .. } => {
                    theirs[2] = 0.0;
                }
                ShapeKind::Mesh { .. } if array == "geom_size" => {
                    for (ours, theirs) in size.iter_mut().zip(theirs) {
                        if (*ours - *theirs).abs() < 1e-6 * theirs.max(1.0) {
                            *ours = *theirs;
                        }
                    }
                }
                // Not calculated for sites.
                ShapeKind::Mesh { .. } => (size, *theirs) = ([0.0; 3], [0.0; 3]),
                _ => {}
            }
        }
        ours.push(size);
    }
    expected.close(array, theirs.as_flattened(), ours.as_flattened());
}

fn shapes(loaded: &Loaded, expected: &mut Expected<'_>) {
    let shapes = &loaded.scene.shapes;
    let kinds = || shapes.iter().map(|shape| shape.kind);
    expected.names("geom", shapes.iter().map(|shape| shape.name.as_str()));
    expected.same("geom_type", kinds().map(|shape| kind(shape, loaded).0));
    expected.same("geom_bodyid", shapes.iter().map(|shape| number(shape.body)));
    expected.same("geom_pos", shapes.iter().flat_map(|shape| shape.position.to_array()));
    expected.attitudes("geom_quat", shapes.iter().map(|shape| shape.attitude));
    sizes("geom_size", kinds(), loaded, expected);
    let or_none = |index: Option<usize>| index.map_or(-1.0, number);
    let materials = &loaded.scene.materials;
    expected.same("geom_matid", shapes.iter().map(|shape| or_none(shape.material)));
    // MuJoCo keeps the colour of the shape, and shows that of the material if the
    // shape has the usual one.
    let mut colors = expected.numbers("geom_rgba");
    for (color, shape) in colors.chunks_mut(4).zip(shapes) {
        if let Some(material) = shape.material
            && *color == [0.5, 0.5, 0.5, 1.0]
        {
            color.copy_from_slice(&short(materials[material].color));
        }
    }
    let ours: Vec<_> = shapes.iter().flat_map(|shape| short(shape.color)).collect();
    expected.close("geom_rgba", &colors, &ours);
    expected.same("geom_castshadow", shapes.iter().map(|shape| f64::from(shape.casts_shadow)));
    expected.same("geom_group", shapes.iter().map(|shape| f64::from(shape.group)));
    let bits = |bits: u32| f64::from(bits.cast_signed());
    expected.same("geom_contype", shapes.iter().map(|shape| bits(shape.collision_type)));
    expected.same("geom_conaffinity", shapes.iter().map(|shape| bits(shape.collision_affinity)));

    // MuJoCo also names the mesh that another shape was fitted to.
    let mut meshes = expected.numbers("geom_dataid");
    let mut ours = Vec::new();
    for (mesh, shape) in meshes.iter_mut().zip(shapes) {
        if let ShapeKind::Mesh { mesh } = shape.kind {
            ours.push(number(mesh));
        } else {
            *mesh = -1.0;
            ours.push(-1.0);
        }
    }
    expected.close("geom_dataid", &meshes, &ours);

    fluid(loaded, expected);
}

/// The ellipsoids of the fluid model, in the order of the shapes that have one.
fn fluid(loaded: &Loaded, expected: &mut Expected<'_>) {
    let numbers = expected.numbers("geom_fluid");
    let rows = numbers.chunks(12).filter(|row| row[0] > 0.0);
    let expected_ones: Vec<f64> = rows.flat_map(|row| row[1..6].to_vec()).collect();
    let ellipsoids = loaded.builder.build::<f64>().unwrap();
    let ours = ellipsoids.ellipsoids().iter().flat_map(|ellipsoid| {
        let c = ellipsoid.coefficients;
        [c.blunt_drag, c.slender_drag, c.angular_drag, c.kutta_lift, c.magnus_lift]
    });
    expected.close("geom_fluid", &expected_ones, &ours.collect::<Vec<_>>());

    // The function `mju_geomSemiAxes` says which ellipsoid stands for a shape.
    let (kinds, sizes) = (expected.numbers("geom_type"), expected.vectors("geom_size"));
    let all = numbers.chunks(12).zip(kinds.iter().zip(sizes)).filter(|(row, _)| row[0] > 0.0);
    let axes = all.flat_map(|(_, (kind, Vec3 { x, y, z }))| match kind {
        2.0 => [x, x, x],
        3.0 => [x, x, y + x],
        5.0 => [x, x, y],
        _ => [x, y, z],
    });
    let axes: Vec<_> = axes.collect();
    let ours = ellipsoids.ellipsoids().iter().flat_map(|e| e.semi_axes.to_array());
    expected.close("semi-axes", &axes, &ours.collect::<Vec<_>>());
}

/// MuJoCo keeps colours and vertices with 32 bits.
#[allow(clippy::cast_possible_truncation, reason = "that is the purpose")]
fn short<const N: usize>(values: [f64; N]) -> [f64; N] {
    values.map(|value| f64::from(value as f32))
}

fn sites(loaded: &Loaded, expected: &mut Expected<'_>) {
    let kinds = || loaded.scene.sites.iter().map(|site| site.kind);
    expected.same("site_type", kinds().map(|site| kind(site, loaded).0));
    sizes("site_size", kinds(), loaded, expected);
}

fn meshes(loaded: &Loaded, expected: &mut Expected<'_>) {
    let meshes = &loaded.scene.meshes;
    expected.names("mesh", meshes.iter().map(|mesh| mesh.name.as_str()));
    expected.same("mesh_pos", meshes.iter().flat_map(|mesh| mesh.position.to_array()));
    expected.attitudes("mesh_quat", meshes.iter().map(|mesh| mesh.attitude));
    expected.same("mesh_vertnum", meshes.iter().map(|mesh| number(mesh.vertices.len())));
    expected.same("mesh_facenum", meshes.iter().map(|mesh| number(mesh.triangles.len())));
    // The faces of a hull come in no special order, and begin with any corner.
    let mut theirs = expected.vectors("mesh_face").into_iter();
    for mesh in meshes {
        let sorted = |mut faces: Vec<[f64; 3]>| {
            for face in &mut faces {
                while face[0] > face[1].min(face[2]) {
                    face.rotate_left(1);
                }
            }
            faces.sort_by(|a, b| a.partial_cmp(b).unwrap());
            faces
        };
        let count = mesh.triangles.len();
        let theirs = sorted(theirs.by_ref().take(count).map(Vec3::to_array).collect());
        let ours = sorted(mesh.triangles.iter().map(|face| face.map(f64::from)).collect());
        expected.close("mesh_face", theirs.as_flattened(), ours.as_flattened());
    }
    // The last of the 32 bits depends on the order of the last operations.
    let theirs = expected.numbers("mesh_vert");
    let ours = meshes.iter().flat_map(|mesh| &mesh.vertices).flat_map(|v| v.to_array());
    let near = |(ours, theirs): (f32, &f64)| {
        let ours = f64::from(ours);
        if (ours - theirs).abs() < 3e-7 * theirs.abs().max(1.0) { *theirs } else { ours }
    };
    let ours: Vec<_> = ours.zip(&theirs).map(near).collect();
    expected.close("mesh_vert", &theirs, &ours);
    texture_places(loaded, expected);
}

fn materials(loaded: &Loaded, expected: &mut Expected<'_>) {
    let materials = &loaded.scene.materials;
    expected.names("material", materials.iter().map(|material| material.name.as_str()));
    expected.same("mat_rgba", materials.iter().flat_map(|material| short(material.color)));
    let mut same = |name: &str, value: fn(&Material) -> f64| {
        expected.same(name, materials.iter().flat_map(|material| short([value(material); 1])));
    };
    same("mat_emission", |material| material.emission);
    same("mat_specular", |material| material.specular);
    same("mat_shininess", |material| material.shininess);
    // -1 says that the file has none.
    same("mat_metallic", |material| material.metallic.unwrap_or(-1.0));
    same("mat_roughness", |material| material.roughness.unwrap_or(-1.0));
    same("mat_reflectance", |material| material.reflectance);
    same("mat_texuniform", |material| f64::from(material.is_texture_uniform));
    let repeat = materials.iter().flat_map(|material| short(material.texture_repeat));
    expected.same("mat_texrepeat", repeat);
    // One column for each role. The first one is for programs.
    let roles = [
        TextureRole::Color,
        TextureRole::Occlusion,
        TextureRole::Roughness,
        TextureRole::Metallic,
        TextureRole::Normal,
        TextureRole::Opacity,
        TextureRole::Emissive,
        TextureRole::ColorAndOpacity,
        TextureRole::Packed,
    ];
    let texture = |material: &Material, role| {
        let mut textures = material.textures.iter();
        textures.find(|(other, _)| *other == role).map_or(-1.0, |(_, texture)| number(*texture))
    };
    let row = |material| [-1.0].into_iter().chain(roles.map(|role| texture(material, role)));
    expected.same("mat_texid", materials.iter().flat_map(row));
}

fn textures(loaded: &Loaded, expected: &mut Expected<'_>) {
    let textures = &loaded.scene.textures;
    expected.names("texture", textures.iter().map(|texture| texture.name.as_str()));
    let kind = |texture: &Texture| match texture.kind {
        TextureKind::Flat => 0.0,
        TextureKind::Cube => 1.0,
        TextureKind::Sky => 2.0,
    };
    expected.same("tex_type", textures.iter().map(kind));
    expected.same("tex_width", textures.iter().map(|texture| number(texture.width)));
    expected.same("tex_height", textures.iter().map(|texture| number(texture.height)));
    expected.same("tex_nchannel", textures.iter().map(|texture| number(texture.channels)));
    let theirs = expected.numbers("tex_colorspace");
    let theirs: Vec<_> = theirs.iter().map(|space| f64::from(*space == 2.0)).collect();
    let ours: Vec<_> = textures.iter().map(|texture| f64::from(texture.is_srgb)).collect();
    expected.close("tex_colorspace", &theirs, &ours);
    // One by one, so that a difference names the texture.
    let theirs = expected.numbers("tex_data");
    let mut rest = theirs.as_slice();
    for texture in textures {
        let (theirs, others) = rest.split_at(texture.pixels.len().min(rest.len()));
        rest = others;
        let ours: Vec<_> = texture.pixels.iter().map(|&byte| f64::from(byte)).collect();
        expected.close(&format!("tex_data of '{}'", texture.name), theirs, &ours);
    }
    expected.close("the rest of tex_data", rest, &[]);
}

/// Where the corners of all triangles are in a texture, in the order of the vertices. The faces
/// of a hull come in no special order, so a corner is known by its triangle.
fn texture_places(loaded: &Loaded, expected: &mut Expected<'_>) {
    let meshes = &loaded.scene.meshes;
    let counts = expected.numbers("mesh_texcoordnum");
    let ours = meshes.iter().map(|mesh| number(mesh.texture_points.len()));
    expected.same("mesh_texcoordnum", ours);
    let (faces, places) = (expected.vectors("mesh_face"), expected.vectors("mesh_facetexcoord"));
    let points = expected.numbers("mesh_texcoord");
    let points = points.as_chunks::<2>().0;
    // The vertex numbers and the places of each corner, sorted.
    let sorted = |mut corners: Vec<[f64; 9]>| {
        for corner in &mut corners {
            while corner[0] > corner[3].min(corner[6]) {
                corner.rotate_left(3);
            }
        }
        corners.sort_by(|a, b| a.partial_cmp(b).unwrap());
        corners
    };
    let row = |face: [f64; 3], points: [[f64; 2]; 3]| {
        std::array::from_fn(|at| match at % 3 {
            0 => face[at / 3],
            part => points[at / 3][part - 1],
        })
    };
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "it is a number")]
    let index = |value: f64| value as usize;
    let (mut first_face, mut first_point) = (0, 0);
    for (mesh, count) in meshes.iter().zip(counts) {
        let Mesh { triangles, texture_triangles, texture_points, .. } = mesh;
        let mine = first_face..first_face + triangles.len();
        if count > 0.0 && mine.end <= places.len() {
            let theirs = faces[mine.clone()].iter().zip(&places[mine]).map(|(face, places)| {
                let place = |at: f64| points[first_point + index(at)];
                row(face.to_array(), places.to_array().map(place))
            });
            let theirs = sorted(theirs.collect());
            let ours = triangles.iter().zip(texture_triangles).map(|(face, places)| {
                let place = |at: u32| texture_points[at as usize].map(f64::from);
                row(face.map(f64::from), places.map(place))
            });
            let ours = sorted(ours.collect());
            let what = format!("places of '{}' in a texture", mesh.name);
            expected.close(&what, theirs.as_flattened(), ours.as_flattened());
        }
        first_face += triangles.len();
        first_point += index(count);
    }
}

fn aims(kind: &str, aims: impl Iterator<Item = Aim> + Clone, expected: &mut Expected<'_>) {
    let split = |aim| match aim {
        Aim::Fixed => (0.0, -1.0),
        Aim::Track => (1.0, -1.0),
        Aim::TrackCenter => (2.0, -1.0),
        Aim::Body(body) => (3.0, number(body)),
        Aim::BodyCenter(body) => (4.0, number(body)),
    };
    // Without a target, or with one that has no effect.
    let modes = expected.numbers(&format!("{kind}_mode"));
    let mut targets = expected.numbers(&format!("{kind}_targetbodyid"));
    for (mode, target) in modes.iter().zip(&mut targets) {
        if *mode < 3.0 {
            *target = -1.0;
        }
    }
    let ours: Vec<_> = aims.map(split).collect();
    let (ours_modes, ours_targets): (Vec<_>, Vec<_>) = ours.into_iter().unzip();
    expected.close(&format!("{kind}_mode"), &modes, &ours_modes);
    expected.close(&format!("{kind}_targetbodyid"), &targets, &ours_targets);
}

fn cameras(loaded: &Loaded, expected: &mut Expected<'_>) {
    let cameras = &loaded.scene.cameras;
    expected.names("camera", cameras.iter().map(|camera| camera.name.as_str()));
    expected.same("cam_bodyid", cameras.iter().map(|camera| number(camera.body)));
    expected.same("cam_pos", cameras.iter().flat_map(|camera| camera.position.to_array()));
    expected.attitudes("cam_quat", cameras.iter().map(|camera| camera.attitude));
    // MuJoCo calculates it from the sensor with 32 bits. The last of them, 1.2e-7,
    // depends on the platform.
    let fovy: Vec<_> = cameras.iter().map(|camera| camera.field_of_view.to_degrees()).collect();
    let stored = expected.numbers("cam_fovy");
    expected.close_within(2e-7, "cam_fovy", &stored, &fovy);
    let lens = |lens| match lens {
        Lens::Perspective => 0.0,
        Lens::Orthographic => 1.0,
        Lens::Fisheye => 2.0,
    };
    expected.same("cam_projection", cameras.iter().map(|camera| lens(camera.lens)));
    expected.same("cam_distortion", cameras.iter().flat_map(|camera| short(camera.distortion)));
    let resolution = cameras.iter().flat_map(|camera| camera.resolution.map(f64::from));
    expected.same("cam_resolution", resolution);
    // MuJoCo keeps lengths on the sensor, and we keep parts of its size.
    let lenses = expected.numbers("cam_intrinsic");
    let sizes = expected.numbers("cam_sensorsize");
    // Pixels for each part of the view from left to right, compared with those from top to
    // bottom.
    let pixels = expected.numbers("cam_resolution");
    let views = lenses.as_chunks::<4>().0.iter().zip(sizes.as_chunks::<2>().0);
    let views = views.zip(pixels.as_chunks::<2>().0).zip(cameras);
    for (((lens, size), pixels), camera) in views {
        let along = |axis: usize| lens[axis] / size[axis] * pixels[axis];
        let stretch = if size[0] > 0.0 { along(0) / along(1) } else { 1.0 };
        assert!((camera.stretch - stretch).abs() < 1e-6, "{camera:?}, not {stretch}");
    }
    let theirs = lenses.as_chunks::<4>().0.iter().zip(sizes.as_chunks::<2>().0);
    let part = |length: f64, size: f64| if size > 0.0 { length / size } else { 0.0 };
    let theirs =
        theirs.flat_map(|(length, size)| [part(length[2], size[0]), part(length[3], size[1])]);
    let ours: Vec<_> = cameras.iter().flat_map(|camera| camera.lens_shift).collect();
    expected.close_near(2e-7, "cam_intrinsic", &theirs.collect::<Vec<_>>(), &ours);
    aims("cam", cameras.iter().map(|camera| camera.aim), expected);
}

fn lights(loaded: &Loaded, expected: &mut Expected<'_>) {
    let lights = &loaded.scene.lights;
    expected.names("light", lights.iter().map(|light| light.name.as_str()));
    expected.same("light_bodyid", lights.iter().map(|light| number(light.body)));
    expected.same("light_pos", lights.iter().flat_map(|light| light.position.to_array()));
    expected.same("light_dir", lights.iter().flat_map(|light| light.direction.to_array()));
    let kind = |kind| match kind {
        LightKind::Spot => 0.0,
        LightKind::Directional => 1.0,
        LightKind::Point => 2.0,
        LightKind::Image => 3.0,
    };
    expected.same("light_type", lights.iter().map(|light| kind(light.kind)));
    let mut same = |name: &str, value: fn(&Light) -> f64| {
        let ours = lights.iter().flat_map(|light| short([value(light)]));
        expected.same(&format!("light_{name}"), ours);
    };
    same("active", |light| f64::from(light.is_active));
    same("castshadow", |light| f64::from(light.casts_shadow));
    same("cutoff", |light| light.cutoff.to_degrees());
    same("exponent", |light| light.exponent);
    same("intensity", |light| light.intensity);
    same("range", |light| light.range);
    same("softness", |light| light.softness);
    same("bulbradius", |light| light.bulb_radius);
    same("texid", |light| light.texture.map_or(-1.0, number));
    let mut same = |name: &str, value: fn(&Light) -> [f64; 3]| {
        let ours = lights.iter().flat_map(|light| short(value(light)));
        expected.same(&format!("light_{name}"), ours);
    };
    same("diffuse", |light| light.diffuse);
    same("specular", |light| light.specular);
    same("ambient", |light| light.ambient);
    same("attenuation", |light| light.attenuation);
    let headlight = &loaded.scene.headlight;
    let active = headlight.is_active.map_or(2.0, f64::from);
    expected.same("headlight_active", [active]);
    expected.same("headlight_diffuse", short(headlight.diffuse));
    expected.same("headlight_specular", short(headlight.specular));
    expected.same("headlight_ambient", short(headlight.ambient));
    aims("light", lights.iter().map(|light| light.aim), expected);
}
