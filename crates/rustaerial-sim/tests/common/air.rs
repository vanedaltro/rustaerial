//! A stage that keeps numbers in [`State::air`](rustaerial_model::State::air).

use std::sync::Arc;

use rustaerial_math::{Random, Real, Vec3};
use rustaerial_model::air::{
    AIR_STREAM, AtmosphereSpec, Axis, DownburstSpec, FieldSpec, Grid, ProfileSpec,
};
use rustaerial_model::{
    BodyHandle, BodySpec, DragSpec, ForceStage, Forces, Integrator, JointKind, JointSpec,
    MassProperties, Model, ModelBuilder, StageInput, StageKind, Stages,
};

/// A random walk of a force along x. The numbers are the strength, and the force now.
pub struct Walk;

impl<T: Real> ForceStage<T> for Walk {
    fn apply(&self, input: &StageInput<'_, T>, forces: &mut Forces<T>) {
        let force = input.state.air[input.model.air().own.start + 1];
        forces.bodies_mut()[1].add_force(Vec3::new(force, T::ZERO, T::ZERO), Vec3::ZERO);
    }

    fn advance_air(&self, input: &StageInput<'_, T>, step: T, next: &mut [T]) {
        let own = input.model.air().own.clone();
        let mut random: Random = input.state.random(AIR_STREAM);
        let change: T = random.normals()[0];
        let own = &mut next[own];
        own[1] += own[0] * step.sqrt() * change;
    }
}

/// The model of [`model`] in a downburst and a wind field too, and with weather.
pub fn stormy<T: Real>(integrator: Integrator) -> Arc<Model<T>> {
    let mut builder = builder(integrator);
    builder.air.atmosphere = Some(AtmosphereSpec::default());
    builder.air.downbursts.push(DownburstSpec::default());
    let axis = Axis { first: -50.0, step: 100.0, count: 2 };
    let velocities = (0..16).map(|number| Vec3::splat(f64::from(number) * 0.1)).collect();
    let grid = Grid { axes: [axis; 3], times: Axis { first: 0.0, ..axis }, velocities };
    builder.air.fields.push(FieldSpec { grid, ..FieldSpec::default() });
    Arc::new(builder.build().unwrap())
}

/// A body at a height of 5 m in a wind with a profile, and the numbers of [`Walk`].
pub fn model<T: Real>(integrator: Integrator) -> Arc<Model<T>> {
    Arc::new(builder(integrator).build().unwrap())
}

fn builder(integrator: Integrator) -> ModelBuilder {
    let mut builder = ModelBuilder::new();
    builder.options.integrator = integrator;
    builder.options.gravity = Vec3::ZERO;
    builder.options.timestep = 0.01;
    builder.options.wind = Vec3::new(1.0, 2.0, 0.0);
    builder.air.own = vec![2.0, 0.0];
    builder.air.profile = ProfileSpec::Logarithmic { height: 10.0, roughness: 0.1 };
    let mass =
        MassProperties { mass: 2.0, principal: Vec3::splat(0.01), ..MassProperties::default() };
    let joints = vec![JointSpec { kind: JointKind::Free, ..JointSpec::default() }];
    let position = Vec3::new(0.0, 0.0, 5.0);
    let spec = BodySpec { mass, joints, position, ..BodySpec::default() };
    let body = builder.add_body(BodyHandle::WORLD, spec);
    builder.add_drag(DragSpec { body, area: Vec3::splat(0.1), coefficient: 1.0 });
    builder
}

pub fn stages<T: Real>() -> Stages<T> {
    let mut stages = Stages::new();
    stages.add(StageKind::Air, Walk);
    stages
}
