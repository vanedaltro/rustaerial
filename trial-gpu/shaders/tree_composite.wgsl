// The accelerations of a tree from its mass matrix, the way MuJoCo goes: composite inertias, then
// a factorisation that uses the zeros between branches. R. Featherstone, "Rigid Body Dynamics
// Algorithms", sections 6.2 and 6.5. The kernel adds
//
//     fn for_all_inward_gather()      calls gather(b) for all bodies but 0, children first
//     fn for_all_inward_eliminate()   calls eliminate(b) in the same order
//     fn for_all_outward_insert()     calls insert(b) for all bodies but 0, parents first

// The inertia of a body with everything that hangs on it, as if all hinges were stiff.
var<private> composites: array<Rigid, BODIES>;
// The mass matrix: in row b the elements between the hinge of body b and those on the way to
// body 0, on the diagonal its own, and beside it the six of the free body, in the axes of that.
var<private> rows: array<array<f32, BODIES>, BODIES>;
var<private> sides: array<Spatial, BODIES>;
var<private> whole: Inertia;
var<private> missing: Spatial;

fn gather(b: u32) {
    if model.bodies[b].has_hinge == 1u {
        let axis = axis_of(b);
        efforts[b] -= power(axis, forces[b]);
        // What the hinge and all before it feel when it accelerates.
        var needed = rigid_force(composites[b], axis);
        rows[b][b] = power(axis, needed) + added[b];
        var at = b;
        for (var level = 0u; level < BODIES && at != 0u; level++) {
            needed = to_parent(at, needed);
            at = model.bodies[at].parent;
            if model.bodies[at].has_hinge == 1u {
                rows[b][at] = power(axis_of(at), needed);
            }
        }
        sides[b] = needed;
    }
    let parent = model.bodies[b].parent;
    let own = composites[b];
    let turn = to_matrix(turns[b]);
    let shift = skew(places[b]);
    let turned = turn * own.moment;
    let moment = turned + places[b] * own.mass;
    composites[parent].mass += own.mass;
    composites[parent].moment += moment;
    let rotational = symmetric(turn * full(own.rotational) * transpose(turn)
        - shift * skew(turned) - skew(moment) * shift);
    composites[parent].rotational.diagonal += rotational.diagonal;
    composites[parent].rotational.beside += rotational.beside;
    forces[parent] = plus(forces[parent], to_parent(b, forces[b]));
}

// Removes a hinge from the equations of those above it and of the free body.
fn eliminate(b: u32) {
    if model.bodies[b].has_hinge == 0u {
        return;
    }
    let inverted = 1.0 / rows[b][b];
    var at = model.bodies[b].above;
    for (var level = 0u; level < BODIES && at != 0u; level++) {
        let part = rows[b][at] * inverted;
        var other = at;
        for (var next = 0u; next < BODIES && other != 0u; next++) {
            rows[at][other] -= part * rows[b][other];
            other = model.bodies[other].above;
        }
        sides[at] = plus(sides[at], times(sides[b], -part));
        efforts[at] -= part * efforts[b];
        at = model.bodies[at].above;
    }
    let part = times(sides[b], inverted);
    whole.angular -= outer(sides[b].angular, part.angular);
    whole.coupling -= outer(sides[b].angular, part.linear);
    whole.linear -= outer(sides[b].linear, part.linear);
    missing = plus(missing, times(part, efforts[b]));
}

fn insert(b: u32) {
    if model.bodies[b].has_hinge == 0u {
        return;
    }
    var effort = efforts[b] - power(accelerations[0], sides[b]);
    var at = model.bodies[b].above;
    for (var level = 0u; level < BODIES && at != 0u; level++) {
        effort -= rows[b][at] * changes[at];
        at = model.bodies[at].above;
    }
    changes[b] = effort / rows[b][b];
}

fn solve() -> Spatial {
    for (var b = 0u; b < BODIES; b++) {
        composites[b] = rigid(b);
    }
    for_all_inward_gather();
    let all = composites[0];
    whole = Inertia(full(all.rotational), skew(all.moment), diagonal(vec3f(all.mass)));
    missing = forces[0];
    for_all_inward_eliminate();
    accelerations[0] = solve_base(whole, times(missing, -1.0));
    for_all_outward_insert();
    return accelerations[0];
}
