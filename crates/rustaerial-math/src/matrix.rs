use std::ops::Mul;

use crate::{Real, Vec3};

/// A 3x3 matrix, stored by rows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Mat3<T> {
    /// The first row: gives the x element of a product.
    pub x: Vec3<T>,
    /// The second row.
    pub y: Vec3<T>,
    /// The third row.
    pub z: Vec3<T>,
}

fieldwise!(Mat3 { x, y, z });

impl<T: Real> Mat3<T> {
    /// All zeros.
    pub const ZERO: Self = Self { x: Vec3::ZERO, y: Vec3::ZERO, z: Vec3::ZERO };
    /// Ones on the diagonal.
    pub const IDENTITY: Self = Self {
        x: Vec3::new(T::ONE, T::ZERO, T::ZERO),
        y: Vec3::new(T::ZERO, T::ONE, T::ZERO),
        z: Vec3::new(T::ZERO, T::ZERO, T::ONE),
    };

    /// A matrix from its rows.
    #[inline]
    pub const fn from_rows(x: Vec3<T>, y: Vec3<T>, z: Vec3<T>) -> Self {
        Self { x, y, z }
    }

    /// A matrix with these numbers on the diagonal.
    #[inline]
    #[must_use]
    pub fn diagonal(d: Vec3<T>) -> Self {
        SymMat3::diagonal(d).to_mat3()
    }

    /// `a b^T`
    #[inline]
    #[must_use]
    pub fn outer(a: Vec3<T>, b: Vec3<T>) -> Self {
        Self::from_rows(b * a.x, b * a.y, b * a.z)
    }

    /// The matrix `S` for which `S * b` equals `a.cross(b)`.
    #[inline]
    #[must_use]
    pub fn skew(a: Vec3<T>) -> Self {
        let o = T::ZERO;
        Self::from_rows(Vec3::new(o, -a.z, a.y), Vec3::new(a.z, o, -a.x), Vec3::new(-a.y, a.x, o))
    }

    /// Rows and columns exchanged.
    #[inline]
    #[must_use]
    pub fn transpose(self) -> Self {
        let Self { x, y, z } = self;
        Self::from_rows(
            Vec3::new(x.x, y.x, z.x),
            Vec3::new(x.y, y.y, z.y),
            Vec3::new(x.z, y.z, z.z),
        )
    }

    /// The inverse, by cofactors. A singular matrix gives numbers that are not
    /// finite.
    #[inline]
    #[must_use]
    pub fn inverse(self) -> Self {
        // The determinant is a product of three elements. In 32 bit it would be
        // zero for the inertia of a body of a milligram, so bring the elements
        // near one first.
        let sum = |row: Vec3<T>| row.x.abs() + row.y.abs() + row.z.abs();
        let scale = T::ONE / (sum(self.x) + sum(self.y) + sum(self.z));
        let Self { x, y, z } = self * scale;
        let (yz, zx, xy) = (y.cross(z), z.cross(x), x.cross(y));
        Self::from_rows(yz, zx, xy).transpose() * (scale / x.dot(yz))
    }

    /// `self.transpose() * vector`, without forming the transpose. For a
    /// rotation this is the inverse.
    #[inline]
    #[must_use]
    pub fn transpose_mul(self, vector: Vec3<T>) -> Vec3<T> {
        self.x * vector.x + self.y * vector.y + self.z * vector.z
    }

    /// The symmetric part, `(self + self.transpose()) / 2`.
    #[inline]
    #[must_use]
    pub fn symmetric_part(self) -> SymMat3<T> {
        SymMat3 {
            xx: self.x.x,
            yy: self.y.y,
            zz: self.z.z,
            xy: (self.x.y + self.y.x) * T::HALF,
            xz: (self.x.z + self.z.x) * T::HALF,
            yz: (self.y.z + self.z.y) * T::HALF,
        }
    }
}

impl<T: Real> Mul<Vec3<T>> for Mat3<T> {
    type Output = Vec3<T>;
    #[inline]
    fn mul(self, vector: Vec3<T>) -> Vec3<T> {
        Vec3::new(self.x.dot(vector), self.y.dot(vector), self.z.dot(vector))
    }
}

impl<T: Real> Mul for Mat3<T> {
    type Output = Self;
    #[inline]
    fn mul(self, other: Self) -> Self {
        let row = |row| other.transpose_mul(row);
        Self::from_rows(row(self.x), row(self.y), row(self.z))
    }
}

/// A symmetric 3x3 matrix, stored as six numbers so that it stays symmetric.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SymMat3<T> {
    /// First diagonal element.
    pub xx: T,
    /// Second diagonal element.
    pub yy: T,
    /// Third diagonal element.
    pub zz: T,
    /// First row, second column. For an inertia tensor this is minus the
    /// integral of `x y dm`, the sign that MuJoCo and most CAD programs use.
    pub xy: T,
    /// First row, third column.
    pub xz: T,
    /// Second row, third column.
    pub yz: T,
}

fieldwise!(SymMat3 { xx, yy, zz, xy, xz, yz });

impl<T: Real> SymMat3<T> {
    /// All zeros.
    pub const ZERO: Self = Self::diagonal(Vec3::ZERO);

    /// A matrix with these numbers on the diagonal.
    #[inline]
    #[must_use]
    pub const fn diagonal(d: Vec3<T>) -> Self {
        Self { xx: d.x, yy: d.y, zz: d.z, xy: T::ZERO, xz: T::ZERO, yz: T::ZERO }
    }

    /// `v v^T`
    #[inline]
    #[must_use]
    pub fn outer(v: Vec3<T>) -> Self {
        Self {
            xx: v.x * v.x,
            yy: v.y * v.y,
            zz: v.z * v.z,
            xy: v.x * v.y,
            xz: v.x * v.z,
            yz: v.y * v.z,
        }
    }

    /// All nine elements.
    #[inline]
    #[must_use]
    pub fn to_mat3(self) -> Mat3<T> {
        let Self { xx, yy, zz, xy, xz, yz } = self;
        Mat3::from_rows(Vec3::new(xx, xy, xz), Vec3::new(xy, yy, yz), Vec3::new(xz, yz, zz))
    }

    /// `rotation * self * rotation^T`: the same tensor in the axes that
    /// `rotation` leads to. The formula holds for any matrix, not only rotations.
    #[inline]
    #[must_use]
    pub fn rotated(self, rotation: Mat3<T>) -> Self {
        let left = rotation * self.to_mat3();
        Self {
            xx: left.x.dot(rotation.x),
            yy: left.y.dot(rotation.y),
            zz: left.z.dot(rotation.z),
            xy: left.x.dot(rotation.y),
            xz: left.x.dot(rotation.z),
            yz: left.y.dot(rotation.z),
        }
    }

    /// Eigenvalues `d`, and a rotation `r` whose columns are the eigenvectors:
    /// `SymMat3::diagonal(d).rotated(r)` is `self`. The order is arbitrary. A
    /// matrix that is already diagonal is returned with no rotation.
    ///
    /// Cyclic Jacobi method: Golub and Van Loan, *Matrix Computations*, 4th
    /// edition, section 8.5.
    #[must_use]
    pub fn eigen(self) -> (Vec3<T>, Mat3<T>) {
        let mut a = self.to_mat3().rows();
        let mut r = Mat3::IDENTITY.rows();
        // Convergence is quadratic: 3x3 matrices need about five sweeps.
        for _ in 0..10 {
            for (p, q) in [(0, 1), (0, 2), (1, 2)] {
                if a[p][q] == T::ZERO {
                    continue;
                }
                let theta = (a[q][q] - a[p][p]) / (T::TWO * a[p][q]);
                let sign = theta.select_less(T::ZERO, -T::ONE, T::ONE);
                let t = sign / (theta.abs() + (theta * theta + T::ONE).sqrt());
                let c = T::ONE / (t * t + T::ONE).sqrt();
                let s = t * c;
                for row in a.iter_mut().chain(&mut r) {
                    (row[p], row[q]) = (c * row[p] - s * row[q], s * row[p] + c * row[q]);
                }
                for k in 0..3 {
                    (a[p][k], a[q][k]) = (c * a[p][k] - s * a[q][k], s * a[p][k] + c * a[q][k]);
                }
                a[p][q] = T::ZERO;
                a[q][p] = T::ZERO;
            }
        }
        let [x, y, z] = r.map(Vec3::from_array);
        (Vec3::new(a[0][0], a[1][1], a[2][2]), Mat3::from_rows(x, y, z))
    }
}

impl<T: Real> Mat3<T> {
    fn rows(self) -> [[T; 3]; 3] {
        [self.x.to_array(), self.y.to_array(), self.z.to_array()]
    }
}

impl<T: Real> Mul<Vec3<T>> for SymMat3<T> {
    type Output = Vec3<T>;
    #[inline]
    fn mul(self, v: Vec3<T>) -> Vec3<T> {
        self.to_mat3() * v
    }
}
