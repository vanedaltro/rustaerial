// Vectors, matrices and attitudes. A matrix of WGSL is made of columns; `v * m` is the product
// with the transpose. A quaternion is `vec4f(x, y, z, w)`; the engine stores w first.

const TAU = 6.283185307179586;
// Stands for "no limit", since infinity is not allowed.
const HUGE = 3e38;

// The matrix for which `skew(a) * b` is `cross(a, b)`.
fn skew(a: vec3f) -> mat3x3f {
    return mat3x3f(0.0, a.z, -a.y, -a.z, 0.0, a.x, a.y, -a.x, 0.0);
}

// a b^T
fn outer(a: vec3f, b: vec3f) -> mat3x3f {
    return mat3x3f(a * b.x, a * b.y, a * b.z);
}

fn diagonal(d: vec3f) -> mat3x3f {
    return mat3x3f(d.x, 0.0, 0.0, 0.0, d.y, 0.0, 0.0, 0.0, d.z);
}

fn inverse(m: mat3x3f) -> mat3x3f {
    // The determinant of a small inertia would be zero in 32 bit, so bring the elements near
    // one first.
    let sums = abs(m[0]) + abs(m[1]) + abs(m[2]);
    let scale = 1.0 / (sums.x + sums.y + sums.z);
    let s = m * scale;
    let yz = cross(s[1], s[2]);
    return transpose(mat3x3f(yz, cross(s[2], s[0]), cross(s[0], s[1]))) * (scale / dot(s[0], yz));
}

fn normalized(q: vec4f) -> vec4f {
    let square = dot(q, q);
    if square < 1e-30 {
        return vec4f(0.0, 0.0, 0.0, 1.0);
    }
    return q * (1.0 / sqrt(square));
}

// Turns `b` first, then `a`.
fn product(a: vec4f, b: vec4f) -> vec4f {
    return vec4f(a.w * b.xyz + b.w * a.xyz + cross(a.xyz, b.xyz), a.w * b.w - dot(a.xyz, b.xyz));
}

// From body to world axes.
fn to_matrix(q: vec4f) -> mat3x3f {
    let d = q.xyz * 2.0;
    let s = q.xyz * d;
    let xy = q.x * d.y;
    let xz = q.x * d.z;
    let yz = q.y * d.z;
    let w = q.w * d;
    return mat3x3f(
        1.0 - (s.y + s.z), xy + w.z, xz - w.y,
        xy - w.z, 1.0 - (s.x + s.z), yz + w.x,
        xz + w.y, yz - w.x, 1.0 - (s.x + s.y),
    );
}

// The rotation about `v` by its length.
fn from_rotation_vector(v: vec3f) -> vec4f {
    let square = 0.25 * dot(v, v);
    if square < 0.25 {
        // WGSL allows `sin` and `cos` an error of 2^-11, which is far too much for an attitude.
        // These series are exact in 32 bit up to a turn of 1 rad, 500 rad/s at a step of 2 ms.
        let sine = 1.0 + square * (-1.0 / 6.0 + square * (1.0 / 120.0
            + square * (-1.0 / 5040.0 + square * (1.0 / 362880.0))));
        let cosine = 1.0 + square * (-0.5 + square * (1.0 / 24.0
            + square * (-1.0 / 720.0 + square * (1.0 / 40320.0))));
        return vec4f(v * (0.5 * sine), cosine);
    }
    let half = sqrt(square);
    return vec4f(v * (0.5 * sin(half) / half), cos(half));
}

// The attitude after turning for `time` with a constant rate in body axes.
fn turned(q: vec4f, rate: vec3f, time: f32) -> vec4f {
    return normalized(product(q, from_rotation_vector(rate * time)));
}
