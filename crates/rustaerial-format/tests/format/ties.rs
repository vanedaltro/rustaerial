//! Compares equalities and tendons with what MuJoCo compiles from the same files.

use rustaerial_format::{Loaded, Loader, Memory};
use rustaerial_math::Quat;
use rustaerial_model::{Drum, Equality, EqualityKind, Mount, Range, Softness, State, TendonPart};

use crate::compare::{self, Expected, number};

pub fn compare(loaded: &Loaded, expected: &mut Expected<'_>) {
    equalities(loaded, expected);
    tendons(loaded, expected);
    parts(loaded, expected);
}

/// What an equality holds, as MuJoCo describes it: the type, whether of sites, both numbers,
/// and the numbers of `eq_data` that matter.
fn row(loaded: &Loaded, equality: &Equality<f64>, theirs: &[f64]) -> (Vec<f64>, Vec<f64>) {
    let is_of_sites = theirs[1] == 6.0;
    let mut same = theirs.to_vec();
    let place = |mount: &Mount<f64>, site: f64| {
        // Several sites can be at the same place, so ours is compared with theirs.
        if !is_of_sites {
            return number(mount.body);
        }
        let is_it = |(index, site): (usize, &rustaerial_model::scene::Site)| {
            let turn = site.attitude.conjugate() * mount.attitude;
            let is_near = (site.position - mount.frame.position).norm() < 1e-9;
            let is_same = site.body == mount.body && is_near;
            (is_same && turn.rotation_vector().norm() < 1e-9).then_some(number(index))
        };
        let mut found = loaded.scene.sites.iter().enumerate().filter_map(is_it);
        found.find(|index| *index == site).unwrap_or(-2.0)
    };
    let at = |mount: &Mount<f64>| mount.frame.position.to_array();
    let ours = match &equality.kind {
        EqualityKind::Connect(places) => {
            let mut ours = vec![0.0, theirs[1], place(&places[0], theirs[2])];
            ours.push(place(&places[1], theirs[3]));
            if is_of_sites {
                same.truncate(4);
            } else {
                ours.extend(places.iter().flat_map(at));
                same.truncate(10);
            }
            ours
        }
        EqualityKind::Weld { places: [first, second], torque_scale } => {
            let mut ours = vec![1.0, theirs[1], place(first, theirs[2]), place(second, theirs[3])];
            if is_of_sites {
                same = [&theirs[..4], &theirs[14..15]].concat();
            } else {
                ours.extend(at(second).into_iter().chain(at(first)));
                assert!(second.attitude.rotation_vector().norm() < 1e-12);
                // The same attitude has two quaternions.
                let own = first.attitude.to_array();
                let along: f64 = own.iter().zip(&theirs[10..14]).map(|(a, b)| a * b).sum();
                ours.extend(own.map(|value| value * along.signum()));
                same.truncate(15);
            }
            ours.push(*torque_scale);
            ours
        }
        EqualityKind::Joints { follower, leader, polynomial } => {
            same.truncate(9);
            let first = [2.0, 0.0, number(*follower), leader.map_or(-1.0, number)];
            first.into_iter().chain(*polynomial).collect()
        }
        EqualityKind::Tendons { follower, leader, polynomial } => {
            same.truncate(9);
            let first = [3.0, 0.0, number(*follower), leader.map_or(-1.0, number)];
            first.into_iter().chain(*polynomial).collect()
        }
    };
    (same, ours)
}

fn equalities(loaded: &Loaded, expected: &mut Expected<'_>) {
    let model = &loaded.model;
    let all = model.equalities();
    expected.names("equality", (0..all.len()).map(|number| model.equality_name(number)));
    let state = State::new(model);
    assert!(state.equalities.iter().eq(all.iter().map(|equality| &equality.is_active)));
    expected.same("eq_active0", all.iter().map(|equality| f64::from(equality.is_active)));
    softness(expected, ["eq_solref", "eq_solimp"], all.iter().map(|equality| equality.softness));
    let theirs = ["eq_type", "eq_objtype", "eq_obj1id", "eq_obj2id"];
    let theirs = theirs.map(|name| expected.numbers(name));
    let data = expected.numbers("eq_data");
    for (index, (equality, data)) in all.iter().zip(data.chunks(12)).enumerate() {
        let theirs: Vec<_> = theirs.iter().map(|own| own[index]).chain(data.to_vec()).collect();
        let (theirs, ours) = row(loaded, equality, &theirs);
        expected.close(&format!("equality {index}"), &theirs, &ours);
    }
}

fn softness(
    expected: &mut Expected<'_>,
    [reference, impedance]: [&str; 2],
    ours: impl Iterator<Item = Softness<f64>> + Clone,
) {
    expected.same(reference, ours.clone().flat_map(|own| own.reference));
    expected.same(impedance, ours.flat_map(|own| own.impedance));
}

fn tendons(loaded: &Loaded, expected: &mut Expected<'_>) {
    let model = &loaded.model;
    let all = model.tendons();
    expected.names("tendon", (0..all.len()).map(|number| model.tendon_name(number)));
    let looks = &loaded.scene.tendons;
    assert_eq!(looks.len(), all.len());
    expected.same("tendon_width", looks.iter().map(|look| look.width));
    expected.same("tendon_matid", looks.iter().map(|look| look.material.map_or(-1.0, number)));
    // MuJoCo leaves it to the viewer to take the colour of the material.
    let mut colors = expected.numbers("tendon_rgba");
    for (color, look) in colors.chunks_mut(4).zip(looks) {
        if let Some(material) = look.material
            && color == [0.5, 0.5, 0.5, 1.0]
        {
            color.copy_from_slice(&loaded.scene.materials[material].color);
        }
    }
    let ours: Vec<_> = looks.iter().flat_map(|look| look.color).collect();
    expected.close("tendon_rgba", &colors, &ours);

    expected.same("tendon_type", all.iter().map(|tendon| f64::from(tendon.is_spatial)));
    expected.same("tendon_num", all.iter().map(|tendon| number(tendon.parts.len())));
    expected.same("tendon_stiffness", all.iter().map(|tendon| tendon.stiffness));
    // We add what actuators have to that of the tendon.
    for (name, ours) in [
        ("damping", all.iter().map(|tendon| tendon.damping).collect::<Vec<_>>()),
        ("armature", all.iter().map(|tendon| tendon.armature).collect()),
    ] {
        let mut theirs = expected.numbers(&format!("tendon_{name}"));
        let kinds = expected.numbers("actuator_trntype");
        let targets = expected.numbers("actuator_trnid");
        let gears = expected.numbers("actuator_gear");
        let added = expected.numbers(&format!("actuator_{name}"));
        for (index, _) in kinds.iter().enumerate().filter(|(_, kind)| **kind == 3.0) {
            let tendon = (0..all.len()).find(|tendon| number(*tendon) == targets[2 * index]);
            theirs[tendon.unwrap()] += added[index] * gears[6 * index].powi(2);
        }
        expected.close(&format!("tendon_{name}"), &theirs, &ours);
    }
    let losses = all.iter().map(|tendon| tendon.friction_loss);
    expected.same("tendon_frictionloss", losses.clone().map(|loss| loss.force));
    let names = ["tendon_solref_fri", "tendon_solimp_fri"];
    softness(expected, names, losses.map(|loss| loss.softness));

    // Without a limit, or a length at rest, theirs has no effect or follows from the pose.
    let blank = |expected: &Expected<'_>, name: &str, has: &dyn Fn(usize) -> bool| {
        let mut values = expected.numbers(name);
        let size = values.len() / all.len().max(1);
        for (index, own) in values.chunks_mut(size.max(1)).enumerate() {
            if !has(index) {
                own.fill(0.0);
            }
        }
        values
    };
    let pair = |range: Option<Range<f64>>| range.map_or([0.0; 2], |own| [own.lower, own.upper]);
    let limits: Vec<_> = all.iter().map(|tendon| tendon.limit).collect();
    let has_limit = |index: usize| limits[index].is_some();
    expected.same("tendon_limited", limits.iter().map(|limit| f64::from(limit.is_some())));
    for (name, ours) in [
        ("range", limits.iter().flat_map(|own| pair(own.map(|own| own.range))).collect()),
        ("margin", limits.iter().map(|own| own.map_or(0.0, |own| own.margin)).collect()),
        (
            "solref_lim",
            limits
                .iter()
                .flat_map(|own| own.map_or([0.0; 2], |own| own.softness.reference))
                .collect(),
        ),
        (
            "solimp_lim",
            limits
                .iter()
                .flat_map(|own| own.map_or([0.0; 5], |own| own.softness.impedance))
                .collect::<Vec<_>>(),
        ),
    ] {
        let name = format!("tendon_{name}");
        let theirs = blank(expected, &name, &has_limit);
        expected.close(&name, &theirs, &ours);
    }
    let name = "tendon_lengthspring";
    let theirs = blank(expected, name, &|index| all[index].rest.is_some());
    let ours: Vec<_> = all.iter().flat_map(|tendon| pair(tendon.rest)).collect();
    expected.close(name, &theirs, &ours);
    let name = "tendon_actfrcrange";
    let theirs = blank(expected, name, &|index| all[index].actuator_force_range.is_some());
    let ours: Vec<_> = all.iter().flat_map(|tendon| pair(tendon.actuator_force_range)).collect();
    expected.close(name, &theirs, &ours);
    let limited = all.iter().map(|own| f64::from(own.actuator_force_range.is_some()));
    expected.same("tendon_actfrclimited", limited);
}

/// Compares what tendons go through.
fn parts(loaded: &Loaded, expected: &mut Expected<'_>) {
    let [kinds, numbers, values] =
        ["wrap_type", "wrap_objid", "wrap_prm"].map(|name| expected.numbers(name));
    let parts = loaded.model.tendon_parts();
    expected.same(
        "wrap_type",
        parts.iter().map(|part| match part {
            TendonPart::Joint { .. } => 1.0,
            TendonPart::Pulley { .. } => 2.0,
            TendonPart::Site(_) => 3.0,
            TendonPart::Around { drum: Drum::Sphere, .. } => 4.0,
            TendonPart::Around { drum: Drum::Cylinder, .. } => 5.0,
        }),
    );
    if kinds.len() != parts.len() {
        return;
    }
    let is_at = |place: &Mount<f64>, body, position, attitude: Quat<f64>| {
        let turn = attitude.conjugate() * place.attitude;
        place.body == body
            && (place.frame.position - position).norm() < 1e-9
            && turn.rotation_vector().norm() < 1e-9
    };
    let is_site = |place: &Mount<f64>, wanted: f64| {
        let sites = loaded.scene.sites.iter().enumerate();
        let mut own = sites.filter(|(index, _)| number(*index) == wanted);
        own.any(|(_, site)| is_at(place, site.body, site.position, site.attitude))
    };
    for (index, part) in parts.iter().enumerate() {
        let is_same = match part {
            TendonPart::Joint { joint, coefficient } => {
                number(*joint) == numbers[index] && *coefficient == values[index]
            }
            TendonPart::Pulley { divisor } => *divisor == values[index],
            TendonPart::Site(place) => is_site(place, numbers[index]),
            TendonPart::Around { place, radius, side, .. } => {
                let shapes = loaded.scene.shapes.iter().enumerate();
                let mut own = shapes.filter(|(shape, _)| number(*shape) == numbers[index]);
                let is_there = own.any(|(_, shape)| {
                    use rustaerial_model::scene::ShapeKind::{Cylinder, Sphere};
                    let (Sphere { radius: own } | Cylinder { radius: own, .. }) = shape.kind else {
                        return false;
                    };
                    own == *radius && is_at(place, shape.body, shape.position, shape.attitude)
                });
                let is_side = match side {
                    Some(side) => is_site(side, values[index]),
                    None => values[index] == -1.0,
                };
                is_there && is_side
            }
        };
        if !is_same {
            expected.close(&format!("part {index}: {part:?}"), &[numbers[index]], &[]);
        }
    }
}

#[test]
fn equalities_and_tendons_are_those_of_mujoco() {
    compare::folder("ties");
}

#[test]
fn flags_turn_off_the_springs_and_dampers_of_tendons() {
    let load = |flag: &str| {
        let text = format!(
            "<mujoco><option><flag {flag}/></option><worldbody><body><joint name='j'/>\
             <geom size='1'/></body></worldbody><tendon><fixed stiffness='2' damping='3'>\
             <joint joint='j' coef='1'/></fixed></tendon><equality><joint joint1='j'/></equality>\
             </mujoco>"
        );
        Loader::new().with_files(&Memory::new()).load_text(&text, "a.xml").unwrap().model
    };
    let values = |model: &rustaerial_model::Model<f64>| {
        let tendon = &model.tendons()[0];
        (tendon.stiffness, tendon.damping, model.has_equalities())
    };
    assert_eq!(values(&load("contact='enable'")), (2.0, 3.0, true));
    assert_eq!(values(&load("spring='disable'")), (0.0, 3.0, true));
    assert_eq!(values(&load("damper='disable'")), (2.0, 0.0, true));
    assert_eq!(values(&load("equality='disable'")), (2.0, 3.0, false));
    assert_eq!(values(&load("constraint='disable'")), (2.0, 3.0, false));
}
