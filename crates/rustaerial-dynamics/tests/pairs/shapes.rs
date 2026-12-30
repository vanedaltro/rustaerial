//! The random shapes. `tests/data/pairs.py` makes the same in the same order.

use rustaerial_math::{Quat, Real, Vec3};
use rustaerial_model::{
    ContactMode, ConvexMesh, HeightFieldSpec, ModelBuilder, PairSpec, ShapeSpec, Solid, Stages,
    State,
};

/// A point at which two shapes touch.
#[derive(Clone, Copy, Debug)]
pub struct Touch {
    pub distance: f64,
    pub position: Vec3<f64>,
    pub normal: Vec3<f64>,
}

/// The options for the search.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum How {
    /// The same as in `pairs.py`: more exact than usual, and one point for flat faces.
    Exact,
    /// The usual ones, with one point for flat faces.
    Single,
    /// The usual ones.
    Several,
}

/// `SplitMix64`, by Sebastiano Vigna, in the public domain.
pub struct Random(pub u64);

impl Random {
    pub fn bits(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let z = self.0;
        let z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        let z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    /// One of the numbers from zero to below `count`.
    pub fn below(&mut self, count: u32) -> u32 {
        u32::try_from(self.bits() % u64::from(count)).unwrap()
    }

    pub fn number(&mut self, low: f64, high: f64) -> f64 {
        // It has 53 bits, so this is exact.
        #[expect(clippy::cast_precision_loss)]
        let part = (self.bits() >> 11) as f64 / (1_u64 << 53) as f64;
        low + (high - low) * part
    }

    pub fn vector(&mut self, size: f64) -> Vec3<f64> {
        Vec3::from_array([(); 3].map(|()| self.number(-size, size)))
    }

    pub fn attitude(&mut self) -> Quat<f64> {
        loop {
            let [w, x, y, z] = [(); 4].map(|()| self.number(-1.0, 1.0));
            let square = w * w + x * x + y * y + z * z;
            if 0.1 < square && square < 1.0 {
                return Quat { w, x, y, z }.normalized();
            }
        }
    }
}

/// What the shapes have in common.
#[derive(Clone)]
pub struct World {
    pub meshes: Vec<ConvexMesh>,
    pub rows: usize,
    pub columns: usize,
    pub half_lengths: [f64; 2],
    pub depth: f64,
    /// The heights are whole numbers of these steps, up to the highest.
    pub step: f64,
    pub highest: u32,
}

#[derive(Clone, Debug)]
pub struct Placed {
    pub solid: Solid,
    /// Only of terrain.
    pub heights: Vec<f64>,
    pub position: Vec3<f64>,
    pub attitude: Quat<f64>,
}

fn solid(form: &str, [x, y, z]: [f64; 3], mesh: usize) -> Solid {
    match form {
        "plane" => Solid::Plane,
        "field" => Solid::HeightField(0),
        "sphere" => Solid::Sphere { radius: x },
        "capsule" => Solid::Capsule { radius: x, half_length: y },
        "ellipsoid" => Solid::Ellipsoid { semi_axes: Vec3::new(x, y, z) },
        "cylinder" => Solid::Cylinder { radius: x, half_length: y },
        "box" => Solid::Box { half_lengths: Vec3::new(x, y, z) },
        "mesh" => Solid::Mesh(mesh),
        _ => panic!("{form}"),
    }
}

/// How far a shape goes along an axis.
fn extent(form: &str, size: [f64; 3], axis: usize) -> f64 {
    let is_up = axis == 2;
    match form {
        "sphere" => size[0],
        "capsule" => size[0] + if is_up { size[1] } else { 0.0 },
        "cylinder" => size[usize::from(is_up)],
        "mesh" if is_up => 0.05,
        "mesh" => 0.3,
        _ => size[axis],
    }
}

impl Placed {
    /// Makes it larger or smaller, unless it is a mesh or terrain.
    pub fn scale(&mut self, scale: f64) {
        match &mut self.solid {
            Solid::Plane | Solid::HeightField(_) | Solid::Mesh(_) => {}
            Solid::Sphere { radius } => *radius *= scale,
            Solid::Capsule { radius, half_length } | Solid::Cylinder { radius, half_length } => {
                *radius *= scale;
                // Only one of the sizes, so that there are also discs and needles.
                *half_length *= scale.sqrt();
            }
            Solid::Ellipsoid { semi_axes: size } | Solid::Box { half_lengths: size } => {
                *size = Vec3::new(size.x * scale, size.y * scale.sqrt(), size.z);
            }
        }
    }
}

impl World {
    fn shape(&self, random: &mut Random, form: &str) -> Placed {
        let [x, y, z] = [(); 3].map(|()| random.number(0.05, 0.4));
        let mut heights = vec![];
        let mut mesh = 0;
        if form == "field" {
            heights = (0..self.rows * self.columns)
                .map(|_| f64::from(random.below(self.highest + 1)) * self.step)
                .collect();
            heights[0] = 0.0;
            heights[1] = f64::from(self.highest) * self.step;
        } else if form == "mesh" {
            mesh = random.below(u32::try_from(self.meshes.len()).unwrap()) as usize;
        }
        let solid = solid(form, [x, y, z], mesh);
        Placed { solid, heights, position: random.vector(0.5), attitude: random.attitude() }
    }

    pub fn random_pair(&self, random: &mut Random, forms: [&str; 2]) -> [Placed; 2] {
        let [first, mut second] = forms.map(|form| self.shape(random, form));
        let between = if forms[0] == "field" {
            let Vec3 { x, y, z } = random.vector(0.5);
            first.attitude.to_matrix() * Vec3::new(x, y, z * 0.3 + 0.45)
        } else {
            random.vector(0.55)
        };
        second.position = first.position + between;
        [first, second]
    }

    /// Two shapes whose faces, edges and axes are parallel, or whose sizes are extreme.
    pub fn special_pair(forms: [&str; 2], place: &str) -> [Placed; 2] {
        let mut sizes = [[0.2, 0.3, 0.25]; 2];
        match place {
            "thin" if forms[1] == "cylinder" => sizes[1] = [0.2, 0.0001, 0.0001],
            "thin" => sizes[1] = [0.2, 0.3, 0.0001],
            "small" => sizes[1] = [0.0002, 0.0003, 0.00025],
            "large" => sizes[0] = [200.0, 300.0, 250.0],
            _ => {}
        }
        let beside = |axis: usize, depth: f64| {
            extent(forms[0], sizes[0], axis) + extent(forms[1], sizes[1], axis) - depth
        };
        let offset = match place {
            "concentric" | "concentric and turned" => [0.0; 3],
            "almost concentric" => [1e-9, 0.0, 2e-9],
            "stacked" => [0.0, 0.0, beside(2, 0.001)],
            "side by side" => [beside(0, 0.001), 0.0, 0.0],
            "edge on edge" => [beside(0, 0.0), 0.0, beside(2, 0.001)],
            "nearly edge on edge" => [beside(0, 0.001), 0.0, beside(2, 0.001)],
            "thin" | "small" => [0.05, 0.02, beside(2, 0.00005)],
            "large" => [0.05, 0.02, beside(2, 0.001)],
            _ => panic!("{place}"),
        };
        let turned = Quat { w: 0.8, x: 0.0, y: 0.6, z: 0.0 };
        let attitude = if place == "concentric and turned" { turned } else { Quat::IDENTITY };
        [([0.0; 3], Quat::IDENTITY, 0), (offset, attitude, 1)].map(|(offset, attitude, index)| {
            let position = Vec3::from_array(offset);
            // The mesh with parallel faces.
            Placed {
                solid: solid(forms[index], sizes[index], 2),
                heights: vec![],
                position,
                attitude,
            }
        })
    }

    /// Where a pair touches, by the whole calculation of a model with nothing else.
    pub fn touches<T: Real>(&self, pair: &[Placed; 2], margin: f64, how: How) -> Vec<Touch> {
        let mut builder = ModelBuilder::new();
        let options = &mut builder.options.constraints;
        options.contact = ContactMode::Detect;
        options.several_contacts = how == How::Several;
        if how == How::Exact {
            (options.convex_iterations, options.convex_tolerance) = (200, 1e-10);
        }
        for mesh in &self.meshes {
            builder.add_convex_mesh(mesh.clone());
        }
        for placed in pair {
            if !placed.heights.is_empty() {
                builder.add_height_field(HeightFieldSpec {
                    rows: self.rows,
                    columns: self.columns,
                    half_lengths: self.half_lengths,
                    depth: self.depth,
                    heights: placed.heights.clone(),
                });
            }
            builder.add_shape(ShapeSpec {
                solid: placed.solid,
                position: placed.position,
                attitude: placed.attitude,
                collision_type: 0,
                ..ShapeSpec::default()
            });
        }
        let mut spec = PairSpec { shapes: [0, 1], ..PairSpec::default() };
        spec.parameters.margin = margin;
        builder.add_pair(spec);
        let model = builder.build::<T>().unwrap();
        let mut workspace = rustaerial_dynamics::Workspace::new(&model);
        let state = State::new(&model);
        rustaerial_dynamics::forward(&model, &Stages::new(), &state, &mut workspace).unwrap();
        let touch = |contact: &rustaerial_dynamics::Contact<T>| Touch {
            distance: contact.distance.to_f64(),
            position: contact.position.cast(),
            normal: contact.normal().cast(),
        };
        workspace.contacts().iter().map(touch).collect()
    }
}
