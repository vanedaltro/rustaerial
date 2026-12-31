//! Where a picture is taken from.

use rustaerial_math::{Mat3, Quat, Vec3};

use crate::RenderError;

/// A camera without lens errors.
///
/// It looks along its own -z axis, with x to the right and y up in the picture, as in
/// MuJoCo and OpenGL. Its attitude turns these axes into those of the world.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Camera {
    /// Its position in the world.
    pub position: Vec3<f64>,
    /// Its attitude in the world. Length one.
    pub attitude: Quat<f64>,
    /// The angle between the top and the bottom of the picture, in radians. The width
    /// follows from the shape of the picture and from [`stretch`](Self::stretch).
    pub field_of_view: f64,
    /// How wide something square is in the picture, as a multiple of its height: 1 for all
    /// usual cameras, whose pixels are square. Other numbers belong to a lens or a sensor that
    /// is not the same in both directions.
    pub stretch: f64,
    /// What is nearer than this, along the axis, is not drawn. There is no farthest
    /// distance.
    pub near: f64,
}

/// Where a point is in a picture.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Projection {
    /// Pixels from the left edge of the picture to the right. The middle of the first
    /// pixel is at 0.5.
    pub x: f64,
    /// Pixels from the top edge of the picture down.
    pub y: f64,
    /// The distance in metres along the axis of the camera, as in a
    /// [`DepthImage`](crate::DepthImage).
    pub distance: f64,
}

impl Camera {
    /// The usual angle, that of MuJoCo: 45 degrees.
    pub const FIELD_OF_VIEW: f64 = std::f64::consts::FRAC_PI_4;
    /// The usual nearest distance: 1 cm.
    pub const NEAR: f64 = 0.01;

    /// A camera at `position` that looks at `target`, with z of the world up in the
    /// picture. Right above or below the target, x of the world is to the right, as in
    /// MuJoCo.
    #[must_use]
    pub fn look_at(position: Vec3<f64>, target: Vec3<f64>) -> Self {
        let attitude = attitude_towards(position, target);
        let field_of_view = Self::FIELD_OF_VIEW;
        Self { position, attitude, field_of_view, stretch: 1.0, near: Self::NEAR }
    }

    /// Whether numbers make sense.
    pub(crate) fn check(&self) -> Result<(), RenderError> {
        let angle = self.field_of_view;
        if !(angle > 0.0 && angle < std::f64::consts::PI) {
            let problem = "the field of view of the camera must be between 0 and 180 degrees";
            return Err(RenderError::Request(problem.into()));
        }
        if !(self.stretch > 0.0 && self.stretch.is_finite()) {
            let problem = "the camera needs a finite stretch above 0";
            return Err(RenderError::Request(problem.into()));
        }
        let is_place = self.position.is_finite()
            && self.attitude.is_finite()
            && self.near > 0.0
            && self.near.is_finite();
        if !is_place {
            let problem = "the camera needs a finite position and a nearest distance above 0";
            return Err(RenderError::Request(problem.into()));
        }
        Ok(())
    }

    /// Its axes as the columns of a matrix.
    pub(crate) fn axes(&self) -> Mat3<f64> {
        self.attitude.normalized().to_matrix()
    }

    /// The direction in which it looks. Length one.
    #[must_use]
    pub fn direction(&self) -> Vec3<f64> {
        self.axes() * Vec3::new(0.0, 0.0, -1.0)
    }

    /// How many pixels a thing of one metre has in a distance of one metre, from top to
    /// bottom.
    #[must_use]
    pub fn pixels_per_radian(&self, height: u32) -> f64 {
        f64::from(height) / 2.0 / (self.field_of_view / 2.0).tan()
    }

    /// Where a point of the world is in a picture of this size. `None` if it is behind
    /// the camera or nearer than [`near`](Self::near). It can be outside of the picture.
    #[must_use]
    pub fn project(&self, point: Vec3<f64>, [width, height]: [u32; 2]) -> Option<Projection> {
        let seen = self.axes().transpose_mul(point - self.position);
        let distance = -seen.z;
        if distance.is_nan() || distance < self.near {
            return None;
        }
        let scale = self.pixels_per_radian(height) / distance;
        Some(Projection {
            x: f64::from(width) / 2.0 + seen.x * scale * self.stretch,
            y: f64::from(height) / 2.0 - seen.y * scale,
            distance,
        })
    }

    /// The direction in the world of everything that is seen at this place of a picture,
    /// from [`position`](Self::position) on. The place is that of a [`Projection`].
    /// Length one.
    #[must_use]
    pub fn ray(&self, x: f64, y: f64, [width, height]: [u32; 2]) -> Vec3<f64> {
        let scale = 1.0 / self.pixels_per_radian(height);
        let across = (x - f64::from(width) / 2.0) * scale / self.stretch;
        let up = (f64::from(height) / 2.0 - y) * scale;
        let direction = self.axes() * Vec3::new(across, up, -1.0);
        direction * (1.0 / direction.norm())
    }

    /// The matrix, by rows, that turns a point relative to the camera, in axes of the
    /// world, into clip space. The depth there is `near / distance`: 1 at the nearest
    /// distance and 0 infinitely far away. Numbers with 32 bits are dense near 0, so far
    /// things keep an exact depth.
    pub(crate) fn clip_from_relative(&self, width: u32, height: u32) -> [[f64; 4]; 4] {
        let axes = self.axes().transpose();
        let scale = 1.0 / (self.field_of_view / 2.0).tan();
        let across = scale * self.stretch * f64::from(height) / f64::from(width);
        let row = |axis: Vec3<f64>, scale: f64, last: f64| {
            [axis.x * scale, axis.y * scale, axis.z * scale, last]
        };
        [
            row(axes.x, across, 0.0),
            row(axes.y, scale, 0.0),
            [0.0, 0.0, 0.0, self.near],
            row(axes.z, -1.0, 0.0),
        ]
    }
}

/// The attitude of a camera that looks from one place to another.
pub(crate) fn attitude_towards(from: Vec3<f64>, to: Vec3<f64>) -> Quat<f64> {
    let normalized = |v: Vec3<f64>, otherwise| {
        let length = v.norm();
        if length > 1e-12 { v * (1.0 / length) } else { otherwise }
    };
    let back = normalized(from - to, Vec3::new(0.0, 0.0, 1.0));
    let right = normalized(Vec3::new(0.0, 0.0, 1.0).cross(back), Vec3::new(1.0, 0.0, 0.0));
    let up = back.cross(right);
    Quat::from_matrix(Mat3::from_rows(right, up, back).transpose())
}
