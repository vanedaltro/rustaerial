//! Chains: cylinders that follow each other on the way of a tendon without a place between them.
//!
//! The engine looks at them along their axes, where they are circles in one plane. So the axes
//! must be parallel, and stay so. Adapted from `mjCTendon::CheckChainGeom` in `user_objects.cc`
//! of MuJoCo 4.2.0, see THIRD-PARTY.md.

use rustaerial_math::{Quat, Vec3};

use super::{Check, Drum, TendonPointSpec};
use crate::{BodyHandle, JointKind, ModelBuilder, MountSpec};

/// The most cylinders in a row. The time to find the way grows with the third power of their
/// number, so a file with thousands of them would never end its first step.
const MOST_IN_CHAIN: usize = 64;

/// The sine of the angle between two axes that still counts as parallel: more than what the six
/// digits of a file leave.
const PARALLEL: f64 = 1e-4;

/// How deep the place for the side can be in the cylinder, as a share of its radius.
const DEPTH: f64 = 1e-3;

fn are_parallel(a: Vec3<f64>, b: Vec3<f64>) -> bool {
    a.cross(b).norm() <= PARALLEL
}

impl ModelBuilder {
    /// Checks all chains on a path whose points are all right.
    pub(super) fn check_chains(&self, points: &[TendonPointSpec]) -> Check {
        let is_round = |point: &TendonPointSpec| matches!(point, TendonPointSpec::Around { .. });
        let runs = points.split(|point| !is_round(point)).filter(|run| run.len() > 1);
        let mut poses = None;
        for run in runs {
            if run.len() > MOST_IN_CHAIN {
                return Err("more than 64 cylinders follow each other without a site between them");
            }
            // Wrong parents are reported elsewhere.
            let mut parents = self.parents_and_bodies().enumerate();
            if parents.any(|(before, (parent, _))| parent.0 > before) {
                return Ok(());
            }
            self.check_chain(run, poses.get_or_insert_with(|| self.described_poses()))?;
        }
        Ok(())
    }

    fn check_chain(&self, run: &[TendonPointSpec], poses: &crate::DescribedPoses) -> Check {
        let z = Vec3::new(0.0, 0.0, 1.0);
        let in_world = |place: &MountSpec| {
            poses.seen_from(BodyHandle::WORLD, place).ok_or("there is no such body")
        };
        let attitude = |body: BodyHandle| {
            let origin = MountSpec { body, position: Vec3::ZERO, attitude: Quat::IDENTITY };
            in_world(&origin).map(|own| own.attitude)
        };
        let mut first = None;
        for (at, point) in run.iter().enumerate() {
            let TendonPointSpec::Around { place, radius, side: Some(side), drum: Drum::Cylinder } =
                point
            else {
                return Err("only cylinders that all have a 'sidesite' can follow each other \
                            without a site between them");
            };
            let (own, side) = (in_world(place)?, in_world(side)?);
            let Vec3 { x, y, .. } = own.attitude.conjugate().rotate(side.position - own.position);
            if x.hypot(y) < (1.0 - DEPTH) * radius {
                return Err(
                    "the 'sidesite' of a cylinder that follows another one without a site \
                            between them must be outside of it",
                );
            }
            if run[..at].contains(point) {
                return Err("a cylinder comes twice without a site between");
            }
            let axis = own.attitude.rotate(z);
            let first = *first.get_or_insert(axis);
            if !are_parallel(axis, first) {
                return Err("cylinders that follow each other without a site between them must \
                            have parallel axes");
            }
            let Some(TendonPointSpec::Around { place: next, .. }) = run.get(at + 1) else {
                continue;
            };
            // Up to the body that carries both.
            let mut ends = [place.body, next.body];
            while ends[0] != ends[1] {
                let end = if ends[0].0 > ends[1].0 { &mut ends[0] } else { &mut ends[1] };
                let Some((parent, body)) = self.parent_and_body(*end) else { break };
                let turned = attitude(*end)?;
                let keeps_parallel = body.joints.iter().all(|joint| match joint.kind {
                    JointKind::Slide => true,
                    JointKind::Hinge => {
                        let axis = joint.axis * (1.0 / joint.axis.norm());
                        are_parallel(turned.rotate(axis), first)
                    }
                    JointKind::Ball | JointKind::Free => false,
                });
                if !keeps_parallel {
                    return Err("between cylinders that follow each other without a site, only \
                                slide joints and hinges along their axes can be");
                }
                *end = parent;
            }
        }
        Ok(())
    }
}
