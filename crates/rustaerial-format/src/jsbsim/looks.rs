//! A rough picture of an aircraft, because its file has none: its wing and tail, and a ball at
//! each point that can touch the ground.
//!
//! Nothing collides with it.

use rustaerial_math::{Quat, Vec3};
use rustaerial_model::aircraft::{AircraftSpec, ContactKind};
use rustaerial_model::scene::{Shape, ShapeKind};

const GROUND: [f64; 4] = [0.45, 0.5, 0.42, 1.0];
const WHITE: [f64; 4] = [0.85, 0.87, 0.9, 1.0];
const DARK: [f64; 4] = [0.15, 0.15, 0.17, 1.0];
const ORANGE: [f64; 4] = [0.9, 0.45, 0.1, 1.0];

/// The shapes of an aircraft that is body 1, and the ground.
pub(super) fn shapes(aircraft: &AircraftSpec) -> Vec<Shape> {
    let sizes = aircraft.properties.geometry();
    let wing = sizes.to_body(sizes.reference_point);
    let (chord, span) = (sizes.chord, sizes.span);
    let length = sizes.tail_arm.max(sizes.fin_arm);
    let (tail, fin) = (sizes.tail_area.sqrt(), sizes.fin_area.sqrt());
    let thickness = 0.06 * chord;
    let behind = |arm: f64, up: f64| Vec3::new(-arm, 0.0, wing.z + up);
    let shape = |name: &str, kind, position, color| Shape {
        name: name.to_owned(),
        body: 1,
        position,
        attitude: Quat::IDENTITY,
        kind,
        color,
        material: None,
        group: 0,
        collision_type: 0,
        collision_affinity: 0,
        casts_shadow: true,
    };
    let block = |x: f64, y: f64, z: f64| ShapeKind::Box { half_lengths: Vec3::new(x, y, z) };
    let mut shapes = vec![
        Shape {
            body: 0,
            ..shape("ground", ShapeKind::Plane { shown: [0.0; 2] }, Vec3::ZERO, GROUND)
        },
        shape("wing", block(chord / 2.0, span / 2.0, thickness), wing, WHITE),
        // Twice as wide as long, and as high as long.
        shape(
            "tail",
            block(tail / 2.8, tail / 1.4, thickness / 2.0),
            behind(sizes.tail_arm, 0.0),
            WHITE,
        ),
        shape(
            "fin",
            block(fin / 2.0, thickness / 2.0, fin / 2.0),
            behind(sizes.fin_arm, fin / 2.0),
            WHITE,
        ),
        shape(
            "fuselage",
            block(length / 2.0, thickness, thickness),
            behind(length / 2.0, 0.0),
            WHITE,
        ),
    ];
    for contact in &aircraft.ground.contacts {
        let color = if contact.kind == ContactKind::Wheel { DARK } else { ORANGE };
        let radius = (0.01 * span).clamp(0.05, 0.5);
        // Its lowest point is the one that touches.
        let place = sizes.to_body(contact.place) + Vec3::new(0.0, 0.0, radius);
        shapes.push(shape("", ShapeKind::Sphere { radius }, place, color));
    }
    // What the file gives no size for has none here either.
    shapes.retain(|shape| match shape.kind {
        ShapeKind::Box { half_lengths: Vec3 { x, y, z } } => x > 0.0 && y > 0.0 && z > 0.0,
        _ => true,
    });
    shapes
}
