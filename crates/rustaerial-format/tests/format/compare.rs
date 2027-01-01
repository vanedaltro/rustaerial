//! Compares loaded models with what MuJoCo compiled from the same files.

use std::fs;
use std::path::Path;

use rustaerial_format::{Loaded, load_file};
use rustaerial_math::{Quat, SymMat3, Vec3};
use rustaerial_model::{Integrator, JointKind};
use serde_json::Value;

use crate::{actuators, sensors, shapes, ties};

/// The specification asks for 1e-9 relative. Both programs do a few dozen
/// operations with 1e-16 each. Masses are compared with themselves, and inertias
/// with the largest moment of the same body. Other values below one, such as
/// positions and axes, can come from larger ones, so there this is the absolute
/// difference.
const TOLERANCE: f64 = 1e-9;

/// Loads all models of a folder in `tests/models`, and compares them with its
/// `compiled.json`, which `tests/data/compile.py` makes.
pub fn folder(name: &str) {
    let folder = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/models").join(name);
    let stored = fs::read_to_string(folder.join("compiled.json")).unwrap();
    let Value::Object(models) = serde_json::from_str(&stored).unwrap() else {
        panic!("not an object")
    };
    let is_model = |path: &Path| {
        path.extension().is_some_and(|extension| ["xml", "urdf"].iter().any(|e| extension == *e))
    };
    let files = fs::read_dir(&folder).unwrap().filter(|e| is_model(&e.as_ref().unwrap().path()));
    assert_eq!(files.count(), models.len(), "run compile.py for new models");
    let mut differences = Vec::new();
    for (file, values) in &models {
        match load_file(folder.join(file)) {
            Ok(loaded) => compare(&loaded, &mut Expected { file, values, found: &mut differences }),
            Err(error) => differences.push(error.to_string()),
        }
    }
    assert!(differences.is_empty(), "\n{}\n", differences.join("\n"));
}

/// The values of MuJoCo for one model.
pub struct Expected<'v> {
    file: &'v str,
    values: &'v Value,
    /// Collects the differences.
    found: &'v mut Vec<String>,
}

impl Expected<'_> {
    /// The numbers of an array of MuJoCo in one row. It is empty if the model has
    /// nothing of this kind.
    pub fn numbers(&self, array: &str) -> Vec<f64> {
        fn collect(value: &Value, numbers: &mut Vec<f64>) {
            match value {
                Value::Array(values) => values.iter().for_each(|value| collect(value, numbers)),
                value => numbers.push(value.as_f64().unwrap()),
            }
        }
        let mut numbers = Vec::new();
        if let Some(value) = self.values.get(array) {
            collect(value, &mut numbers);
        }
        numbers
    }

    pub fn vectors(&self, array: &str) -> Vec<Vec3<f64>> {
        let numbers = self.numbers(array);
        numbers.as_chunks().0.iter().copied().map(Vec3::from_array).collect()
    }

    /// Compares an array of numbers.
    pub fn same(&mut self, array: &str, ours: impl IntoIterator<Item = f64>) {
        let expected = self.numbers(array);
        self.close(array, &expected, &ours.into_iter().collect::<Vec<_>>());
    }

    /// Compares two rows of numbers.
    pub fn close(&mut self, what: &str, expected: &[f64], ours: &[f64]) {
        let sizes: Vec<_> = expected.iter().map(|value| value.abs().max(1.0)).collect();
        self.close_for(what, expected, ours, &sizes);
    }

    /// Compares two rows of numbers with a relative tolerance of their own.
    pub fn close_within(&mut self, tolerance: f64, what: &str, expected: &[f64], ours: &[f64]) {
        let sizes: Vec<_> = expected.iter().map(|value| value * tolerance / TOLERANCE).collect();
        self.close_for(what, expected, ours, &sizes);
    }

    /// The same, but values below one can differ by the tolerance itself.
    pub fn close_near(&mut self, tolerance: f64, what: &str, expected: &[f64], ours: &[f64]) {
        let size = |value: &f64| value.abs().max(1.0) * tolerance / TOLERANCE;
        let sizes: Vec<_> = expected.iter().map(size).collect();
        self.close_for(what, expected, ours, &sizes);
    }

    /// The same, with differences relative to these sizes.
    fn close_for(&mut self, what: &str, expected: &[f64], ours: &[f64], sizes: &[f64]) {
        let is_close =
            |((a, b), size): ((&f64, &f64), &f64)| (a - b).abs() <= TOLERANCE * size.abs();
        let is_same = expected.iter().zip(ours).zip(sizes).all(is_close);
        if expected.len() != ours.len() || !is_same {
            let file = self.file;
            self.found.push(format!("{file}: {what}\n  MuJoCo {expected:?}\n  ours   {ours:?}"));
        }
    }

    /// Compares names, which can be empty.
    pub fn names<'n>(&mut self, kind: &str, ours: impl IntoIterator<Item = &'n str>) {
        let names = self.values.get(format!("{kind}_names")).and_then(Value::as_array);
        let expected: Vec<_> = names.into_iter().flatten().map(|v| v.as_str().unwrap()).collect();
        let ours: Vec<_> = ours.into_iter().collect();
        if expected != ours {
            let file = self.file;
            self.found.push(format!("{file}: {kind}\n  MuJoCo {expected:?}\n  ours   {ours:?}"));
        }
    }

    /// Compares attitudes, of which each has two quaternions.
    pub fn attitudes(&mut self, array: &str, ours: impl IntoIterator<Item = Quat<f64>>) {
        let expected = self.numbers(array);
        let ours = ours.into_iter().enumerate().flat_map(|(index, ours)| {
            let row = expected.get(4 * index..4 * index + 4).unwrap_or(&[0.0; 4]);
            let same: f64 = ours.to_array().iter().zip(row).map(|(a, b)| a * b).sum();
            ours.to_array().map(|value| value * same.signum())
        });
        let ours: Vec<_> = ours.collect();
        self.close(array, &expected, &ours);
    }
}

/// A number of a body and the like, for comparing it with those in the file.
pub fn number(index: usize) -> f64 {
    f64::from(u32::try_from(index).unwrap())
}

fn compare(loaded: &Loaded, expected: &mut Expected<'_>) {
    options(loaded, expected);
    bodies(loaded, expected);
    joints(loaded, expected);
    sites(loaded, expected);
    shapes::compare(loaded, expected);
    actuators::compare(loaded, expected);
    ties::compare(loaded, expected);
    sensors::compare(loaded, expected);
}

fn options(loaded: &Loaded, expected: &mut Expected<'_>) {
    let options = loaded.model.options();
    let integrator = match options.integrator {
        Integrator::Euler => 0.0,
        Integrator::RungeKutta4 => 1.0,
        Integrator::ImplicitFast => 3.0,
    };
    expected.same("opt_timestep", [options.timestep]);
    expected.same("opt_gravity", options.gravity.to_array());
    expected.same("opt_wind", options.wind.to_array());
    expected.same("opt_magnetic", options.magnetic_field.to_array());
    expected.same("opt_density", [options.density]);
    expected.same("opt_viscosity", [options.viscosity]);
    expected.same("opt_integrator", [integrator]);
}

fn bodies(loaded: &Loaded, expected: &mut Expected<'_>) {
    let model = &loaded.model;
    let bodies = model.bodies();
    expected.names("body", (0..bodies.len()).map(|body| model.body_name(body)));
    expected.same("body_parentid", bodies.iter().map(|body| number(body.parent)));
    expected.same("body_pos", bodies.iter().flat_map(|body| body.position.to_array()));
    expected.attitudes("body_quat", bodies.iter().map(|body| body.attitude));
    let masses = expected.numbers("body_mass");
    let ours: Vec<_> = bodies.iter().map(|body| body.mass.mass).collect();
    expected.close_for("body_mass", &masses, &ours, &masses);
    expected.same("body_ipos", bodies.iter().flat_map(|body| body.mass.center.to_array()));

    // The moments with their axes, and the whole tensors. The axes alone matter for
    // the air: where moments are equal, others would give the same tensor.
    let moments = expected.numbers("body_inertia");
    let largest = |moments: &[f64]| moments.iter().copied().fold(0.0, f64::max);
    let sizes = |count| {
        let of_body = move |body| std::iter::repeat_n(largest(body), count);
        moments.chunks(3).flat_map(of_body).collect::<Vec<_>>()
    };
    let ours: Vec<_> = bodies.iter().flat_map(|body| body.mass.principal.to_array()).collect();
    expected.close_for("body_inertia", &moments, &ours, &sizes(3));
    expected.attitudes("body_iquat", bodies.iter().map(|body| body.mass.attitude));
    let row = |m: SymMat3<f64>| [m.xx, m.yy, m.zz, m.xy, m.xz, m.yz];
    let vectors = expected.vectors("body_inertia");
    let attitudes = expected.numbers("body_iquat");
    let attitudes = attitudes.as_chunks().0.iter().copied().map(Quat::from_array);
    let theirs = vectors.into_iter().zip(attitudes);
    let theirs = theirs.map(|(m, q)| SymMat3::diagonal(m).rotated(q.to_matrix()));
    let theirs: Vec<_> = theirs.flat_map(row).collect();
    let ours: Vec<_> = bodies.iter().flat_map(|body| row(body.mass.tensor())).collect();
    expected.close_for("inertia tensors", &theirs, &ours, &sizes(6));
}

fn joints(loaded: &Loaded, expected: &mut Expected<'_>) {
    let model = &loaded.model;
    let joints = model.joints();
    expected.names("joint", (0..joints.len()).map(|joint| model.joint_name(joint)));
    let kind = |kind| match kind {
        JointKind::Free => 0.0,
        JointKind::Ball => 1.0,
        JointKind::Slide => 2.0,
        JointKind::Hinge => 3.0,
    };
    expected.same("jnt_type", joints.iter().map(|joint| kind(joint.kind)));
    expected.same("jnt_bodyid", joints.iter().map(|joint| number(joint.body)));
    expected.same("jnt_pos", joints.iter().flat_map(|joint| joint.anchor.to_array()));
    expected.same("jnt_stiffness", joints.iter().map(|joint| joint.stiffness));
    // Free and ball joints have no axis; MuJoCo writes z there.
    let axis = |kind, axis: Vec3<f64>| match kind {
        JointKind::Free | JointKind::Ball => [0.0, 0.0, 1.0],
        JointKind::Slide | JointKind::Hinge => axis.to_array(),
    };
    expected.same("jnt_axis", joints.iter().flat_map(|joint| axis(joint.kind, joint.axis)));
    let each = |value: fn(&rustaerial_model::Joint<f64>) -> f64| {
        joints.iter().flat_map(move |j| std::iter::repeat_n(value(j), j.kind.velocities()))
    };
    for (name, ours) in [
        ("damping", each(|joint| joint.damping).collect::<Vec<_>>()),
        ("armature", each(|joint| joint.armature).collect()),
    ] {
        let array = format!("dof_{name}");
        let added = actuators::on_joints(expected, name, joints);
        let theirs = expected.numbers(&array);
        // Only models with actuators have something to add.
        let theirs = theirs.iter().enumerate().map(|(n, v)| v + added.get(n).unwrap_or(&0.0));
        expected.close(&array, &theirs.collect::<Vec<_>>(), &ours);
    }
    expected.same("qpos0", model.reference_positions().iter().copied());
    expected.same("qpos_spring", model.spring_positions().iter().copied());

    let limits = &loaded.scene.joint_limits;
    expected.same("jnt_limited", limits.iter().map(|limits| f64::from(limits.is_some())));
    // MuJoCo also keeps ranges that have no effect.
    let mut ranges = expected.numbers("jnt_range");
    for (range, limits) in ranges.chunks_mut(2).zip(limits) {
        if limits.is_none() {
            range.fill(0.0);
        }
    }
    let ours = limits.iter().flat_map(|limits| limits.map_or([0.0; 2], |l| [l.lower, l.upper]));
    expected.close("jnt_range", &ranges, &ours.collect::<Vec<_>>());
}

fn sites(loaded: &Loaded, expected: &mut Expected<'_>) {
    let sites = &loaded.scene.sites;
    expected.names("site", sites.iter().map(|site| site.name.as_str()));
    expected.same("site_bodyid", sites.iter().map(|site| number(site.body)));
    expected.same("site_pos", sites.iter().flat_map(|site| site.position.to_array()));
    expected.attitudes("site_quat", sites.iter().map(|site| site.attitude));
}
