// The accelerations of a tree by the articulated-body algorithm, as the engine finds them: R.
// Featherstone, "Rigid Body Dynamics Algorithms", chapter 7. The kernel adds
//
//     fn for_all_inward_release()       calls release(b) for all bodies but 0, children first
//     fn for_all_outward_accelerate()   calls accelerate(b) for all bodies but 0, parents first

struct Packed {
    angular: Symmetric,
    coupling: mat3x3f,
    linear: Symmetric,
}

// The inertia of a body and of everything that hangs on it, as felt there.
var<private> articulated: array<Packed, BODIES>;
// The force that a unit acceleration of each hinge needs, and one divided by its inertia.
var<private> resistances: array<Spatial, BODIES>;
var<private> inverses: array<f32, BODIES>;

fn unpacked(b: u32) -> Inertia {
    let inertia = articulated[b];
    return Inertia(full(inertia.angular), inertia.coupling, full(inertia.linear));
}

fn add(b: u32, angular: Symmetric, coupling: mat3x3f, linear: Symmetric) {
    articulated[b].angular.diagonal += angular.diagonal;
    articulated[b].angular.beside += angular.beside;
    articulated[b].coupling += coupling;
    articulated[b].linear.diagonal += linear.diagonal;
    articulated[b].linear.beside += linear.beside;
}

// Takes away what the hinge of a body can give way to, and hands the rest to the parent.
fn release(b: u32) {
    var inertia = unpacked(b);
    var force = forces[b];
    if model.bodies[b].has_hinge == 1u {
        let axis = axis_of(b);
        let needed = Spatial(
            inertia.angular * axis.angular + inertia.coupling * axis.linear,
            axis.angular * inertia.coupling + inertia.linear * axis.linear,
        );
        let inverted = 1.0 / (power(axis, needed) + added[b]);
        let effort = efforts[b] - power(axis, force);
        let part = times(needed, inverted);
        inertia.angular -= outer(needed.angular, part.angular);
        inertia.coupling -= outer(needed.angular, part.linear);
        inertia.linear -= outer(needed.linear, part.linear);
        force = plus(force, times(needed, effort * inverted));
        resistances[b] = needed;
        inverses[b] = inverted;
        efforts[b] = effort;
    }
    // First the rotation, then the shift.
    let parent = model.bodies[b].parent;
    let turn = to_matrix(turns[b]);
    let back = transpose(turn);
    let shift = skew(places[b]);
    let linear = turn * inertia.linear * back;
    let turned = turn * inertia.coupling * back;
    let coupling = turned + shift * linear;
    let more = shift * transpose(coupling) - turned * shift;
    let angular = turn * inertia.angular * back + (more + transpose(more)) * 0.5;
    add(parent, symmetric(angular), coupling, symmetric(linear));
    forces[parent] = plus(forces[parent], to_parent(b, force));
}

fn accelerate(b: u32) {
    var motion = to_child(b, accelerations[model.bodies[b].parent]);
    if model.bodies[b].has_hinge == 1u {
        changes[b] = (efforts[b] - power(motion, resistances[b])) * inverses[b];
        motion = plus(motion, times(axis_of(b), changes[b]));
    }
    accelerations[b] = motion;
}

fn solve() -> Spatial {
    for (var b = 0u; b < BODIES; b++) {
        let own = rigid(b);
        articulated[b] =
            Packed(own.rotational, skew(own.moment), Symmetric(vec3f(own.mass), vec3f()));
    }
    for_all_inward_release();
    accelerations[0] = solve_base(unpacked(0u), times(forces[0], -1.0));
    for_all_outward_accelerate();
    return accelerations[0];
}
