use rustaerial_math::{Frame, RigidInertia, SymMat3, Vec3};

/// The mass of something and how it is spread. With a density of one, the mass is the
/// volume.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Mass {
    /// In kg.
    pub mass: f64,
    /// The centre of mass, in m.
    pub center: Vec3<f64>,
    /// The inertia about the centre of mass, in kg·m². The elements beside the diagonal
    /// are `-∫xy dm` and so on.
    pub inertia: SymMat3<f64>,
}

impl Mass {
    /// Both together, given in the same coordinates.
    #[must_use]
    pub fn joined(&self, other: &Self) -> Self {
        let [a, b] = [self, other].map(|own| RigidInertia::new(own.mass, own.center, own.inertia));
        let sum = a + b;
        if sum.mass <= 0.0 {
            return Self::default();
        }
        let center = sum.first_moment * (1.0 / sum.mass);
        // What a point with the whole mass at the centre has.
        let point = RigidInertia::new(sum.mass, center, SymMat3::ZERO);
        Self { mass: sum.mass, center, inertia: sum.rotational - point.rotational }
    }

    /// Whether some body can have it.
    pub(crate) fn is_possible(&self) -> bool {
        let Self { mass, center, inertia } = self;
        let SymMat3 { xx, yy, zz, xy, xz, yz } = *inertia;
        let is_finite =
            center.is_finite() && [xx, yy, zz, xy, xz, yz].iter().all(|x| x.is_finite());
        if !(is_finite && mass.is_finite() && *mass > 0.0) {
            return false;
        }
        let mut moments = inertia.eigen().0.to_array();
        moments.sort_by(f64::total_cmp);
        let [least, middle, most] = moments;
        // Of something flat, the largest is the sum of the others, but for rounding.
        most > 0.0 && least >= -1e-9 * most && least + middle >= most * (1.0 - 1e-9)
    }

    /// The same as seen from around `frame`, in which it is.
    #[must_use]
    pub fn placed(&self, frame: &Frame<f64>) -> Self {
        Self {
            center: frame.point_to_parent(self.center),
            inertia: self.inertia.rotated(frame.rotation),
            ..*self
        }
    }

    /// The same with another mass, spread in the same way.
    #[must_use]
    pub fn with_mass(&self, mass: f64) -> Self {
        Self { mass, center: self.center, inertia: self.inertia * (mass / self.mass) }
    }
}

pub(crate) fn from_rustscape(own: &rustscape_multibody::MassProperties) -> Mass {
    let [[xx, xy, xz], [_, yy, yz], [_, _, zz]] = own.inertia;
    let inertia = SymMat3 { xx, yy, zz, xy, xz, yz };
    Mass { mass: own.mass, center: Vec3::from_array(own.centre), inertia }
}
