// What a learning task does around the steps of the engine: actions become controls, and states
// become observations, rewards and new episodes. It is the task `hover` of rustaerial-env without
// contact, with the same random starts, so that the two can be compared episode by episode.
//
// `fly_given` takes the actions that PyTorch has written. `fly_network` calculates them here with
// a network of two hidden layers, so that nothing has to leave the GPU during a rollout.
//
// The text before this file has math.wgsl and the constants GROUP, SEEN, SEEN_ROWS, DONE, HIDDEN,
// STATE_SIZE and those of the regions. All copies are in one block, as with `Tuning::width: None`.

struct Task {
    copies: u32,
    // Actions in a rollout, and the number of the present one.
    decisions: u32,
    now: u32,
    // Actions in an episode.
    time_limit: u32,
    seed: vec2u,
    // To which the normalized observations are cut.
    limit: f32,
    spare: f32,
}

struct Episode {
    number: u32,
    // Actions made in it.
    made: u32,
}

// One for each action of a rollout; the offset chooses.
@group(0) @binding(0) var<uniform> task: Task;
@group(0) @binding(1) var<storage, read_write> state: array<f32>;
@group(0) @binding(2) var<storage, read_write> inputs: array<f32>;
@group(0) @binding(3) var<storage, read_write> counters: array<vec2u>;
@group(0) @binding(4) var<storage, read_write> episodes: array<Episode>;
// What PyTorch gets, in its order: [decision, copy, number]. See `Record` in exchange.rs.
@group(0) @binding(5) var<storage, read_write> record: array<f32>;
// Mean, deviation, weights and offsets of three layers, logarithm of the noise. Observations are
// filled up to whole vec4, and weights are in pieces of 4 by 4, see `part`.
@group(0) @binding(6) var<storage, read> weights: array<vec4f>;
// The state in which every episode begins, apart from the position.
@group(0) @binding(7) var<storage, read> start: array<f32>;

const TARGET = vec3f(0.0, 0.0, 1.0);
// Reasons, as numbers in `record`.
const RUNNING = 0.0;
const ENDED = 1.0;
const TIMED_OUT = 2.0;
const NOT_FINITE = 3.0;
// In `counters`, for an action that is not finite. The engine has smaller numbers.
const FAILED_ACTION = 99u;

var<private> seen: array<f32, SEEN>;

fn at(element: u32, copy: u32) -> u32 {
    return element * task.copies + copy;
}

fn state3(first: u32, copy: u32) -> vec3f {
    return vec3f(state[at(first, copy)], state[at(first + 1u, copy)], state[at(first + 2u, copy)]);
}

// Where the parts of `record` begin.
fn observation_place(decision: u32, copy: u32) -> u32 {
    return (decision * task.copies + copy) * SEEN;
}
fn reward_place(copy: u32) -> u32 {
    return observation_place(task.decisions + 1u, 0u) + task.now * task.copies + copy;
}
fn reason_place(copy: u32) -> u32 {
    return reward_place(copy) + task.decisions * task.copies;
}
fn final_place(copy: u32) -> u32 {
    let first = observation_place(task.decisions + 1u, 0u) + 2u * task.decisions * task.copies;
    return first + copy * SEEN;
}
fn action_place(copy: u32) -> u32 {
    return final_place(task.copies) + (task.now * task.copies + copy) * DONE;
}
fn chance_place(copy: u32) -> u32 {
    return final_place(task.copies) + task.decisions * task.copies * DONE
        + task.now * task.copies + copy;
}

fn is_finite(value: f32) -> bool {
    return (bitcast<u32>(value) & 0x7f800000u) != 0x7f800000u;
}

// The 64 bits of a * b: low, high. WGSL has no such product.
fn wide(a: u32, b: u32) -> vec2u {
    let al = a & 0xffffu;
    let ah = a >> 16u;
    let bl = b & 0xffffu;
    let bh = b >> 16u;
    let low = al * bl;
    let middle = ah * bl + (low >> 16u);
    let other = al * bh + (middle & 0xffffu);
    return vec2u(a * b, ah * bh + (middle >> 16u) + (other >> 16u));
}

// Philox4x32-10, as in rustaerial-math.
fn philox(first: vec4u) -> vec4u {
    var c = first;
    var key = task.seed;
    for (var round = 0u; round < 10u; round++) {
        let a = wide(c.x, 0xD2511F53u);
        let b = wide(c.z, 0xCD9E8D57u);
        c = vec4u(b.y ^ c.y ^ key.x, b.x, a.y ^ c.w ^ key.y, a.x);
        key += vec2u(0x9E3779B9u, 0xBB67AE85u);
    }
    return c;
}

// Two numbers with a normal distribution for each pair of bits.
fn normals(bits: vec4u) -> vec4f {
    let uniform_numbers = (vec4f(bits) + 0.5) / 4294967296.0;
    // Close to 1 the logarithm may come out above zero.
    let radius = sqrt(max(-2.0 * log(uniform_numbers.xz), vec2f(0.0)));
    let angle = TAU * uniform_numbers.yw - 0.5 * TAU;
    return vec4f(radius * cos(angle), radius * sin(angle));
}

fn observe_state(copy: u32) {
    let offset = TARGET - state3(POSITIONS, copy);
    let w = state[at(POSITIONS + 3u, copy)];
    let axes = to_matrix(vec4f(state3(POSITIONS + 4u, copy), w));
    let velocity = state3(VELOCITIES, copy);
    let rate = state3(VELOCITIES + 3u, copy);
    for (var i = 0u; i < 3u; i++) {
        seen[i] = offset[i];
        seen[3u + i] = velocity[i];
        seen[6u + i] = axes[0][i];
        seen[9u + i] = axes[1][i];
        seen[12u + i] = axes[2][i];
        seen[15u + i] = rate[i];
    }
}

fn write_seen(place: u32) {
    for (var i = 0u; i < SEEN; i++) {
        record[place + i] = seen[i];
    }
}

fn begin_episode(copy: u32, number: u32) {
    for (var i = 0u; i < STATE_SIZE; i++) {
        state[at(i, copy)] = start[i];
    }
    // The numbers that the term `start_position` draws in this episode: stream 254, and 24 bits
    // of every second word.
    let first = philox(vec4u(254u << 24u, copy, 0u, number));
    let second = philox(vec4u((254u << 24u) + 1u, copy, 0u, number));
    let share = vec3f(vec3u(first.x, first.z, second.x) >> vec3u(8u)) / 16777216.0;
    for (var i = 0u; i < 3u; i++) {
        state[at(POSITIONS + i, copy)] += share[i] - 0.5;
    }
    episodes[copy] = Episode(number, 0u);
    counters[copy] = vec2u(0u);
}

@compute @workgroup_size(GROUP)
fn begin(@builtin(global_invocation_id) id: vec3u) {
    if id.x >= task.copies {
        return;
    }
    begin_episode(id.x, 0u);
    observe_state(id.x);
    write_seen(observation_place(task.decisions, id.x));
}

// From -1 to 1 becomes from the least to the largest control value.
fn act(copy: u32, action: vec4f) {
    for (var i = 0u; i < DONE; i++) {
        if !is_finite(action[i]) {
            counters[copy].y = FAILED_ACTION;
        }
        let share = (clamp(action[i], -1.0, 1.0) + 1.0) * 0.5;
        inputs[at(CONTROLS + i, copy)] = LEAST + (MOST - LEAST) * share;
    }
}

@compute @workgroup_size(GROUP)
fn fly_given(@builtin(global_invocation_id) id: vec3u) {
    if id.x >= task.copies {
        return;
    }
    let place = action_place(id.x);
    var action: vec4f;
    for (var i = 0u; i < DONE; i++) {
        action[i] = record[place + i];
    }
    act(id.x, action);
}

const HIDDEN_ROWS = HIDDEN / 4u;
const FIRST = 2u * SEEN_ROWS;
const FIRST_OFFSET = FIRST + HIDDEN * SEEN_ROWS;
const SECOND = FIRST_OFFSET + HIDDEN_ROWS;
const SECOND_OFFSET = SECOND + HIDDEN * HIDDEN_ROWS;
const LAST = SECOND_OFFSET + HIDDEN_ROWS;
const LAST_OFFSET = LAST + DONE * HIDDEN_ROWS;
const NOISE = LAST_OFFSET + 1u;

// Some compilers overflow inside of `tanh` for large values, where it is 1 in 32 bit anyway.
fn squash(x: vec4f) -> vec4f {
    return tanh(clamp(x, vec4f(-9.0), vec4f(9.0)));
}

// Four numbers of a layer from four numbers before it. Sixteen weights that belong together are
// next to each other, one row for each number that comes out.
fn part(first: u32, x: vec4f) -> vec4f {
    return vec4f(
        dot(weights[first], x),
        dot(weights[first + 1u], x),
        dot(weights[first + 2u], x),
        dot(weights[first + 3u], x),
    );
}

// The mean of the action for `seen`.
fn network() -> vec4f {
    var normal: array<vec4f, SEEN_ROWS>;
    for (var i = 0u; i < SEEN; i++) {
        normal[i / 4u][i % 4u] = seen[i];
    }
    for (var i = 0u; i < SEEN_ROWS; i++) {
        let value = (normal[i] - weights[i]) / weights[SEEN_ROWS + i];
        normal[i] = clamp(value, vec4f(-task.limit), vec4f(task.limit));
    }
    var one: array<vec4f, HIDDEN_ROWS>;
    for (var i = 0u; i < HIDDEN_ROWS; i++) {
        var sum = weights[FIRST_OFFSET + i];
        for (var j = 0u; j < SEEN_ROWS; j++) {
            sum += part(FIRST + 4u * (i * SEEN_ROWS + j), normal[j]);
        }
        one[i] = squash(sum);
    }
    var two: array<vec4f, HIDDEN_ROWS>;
    for (var i = 0u; i < HIDDEN_ROWS; i++) {
        var sum = weights[SECOND_OFFSET + i];
        for (var j = 0u; j < HIDDEN_ROWS; j++) {
            sum += part(SECOND + 4u * (i * HIDDEN_ROWS + j), one[j]);
        }
        two[i] = squash(sum);
    }
    var mean = weights[LAST_OFFSET];
    for (var j = 0u; j < HIDDEN_ROWS; j++) {
        mean += part(LAST + 4u * j, two[j]);
    }
    return mean;
}

@compute @workgroup_size(GROUP)
fn fly_network(@builtin(global_invocation_id) id: vec3u) {
    let copy = id.x;
    if copy >= task.copies {
        return;
    }
    observe_state(copy);
    write_seen(observation_place(task.now, copy));
    let episode = episodes[copy];
    // Stream 200 is nobody else's. The numbers belong to the action, not to the rollout.
    let noise = normals(philox(vec4u(200u << 24u, copy, episode.made, episode.number)));
    let log_deviation = weights[NOISE];
    let action = network() + exp(log_deviation) * noise;
    let place = action_place(copy);
    for (var i = 0u; i < DONE; i++) {
        record[place + i] = action[i];
    }
    // The logarithm of the density of a normal distribution, summed over the actions.
    let each = -0.5 * noise * noise - log_deviation - 0.5 * log(TAU);
    record[chance_place(copy)] = dot(each, vec4f(1.0));
    act(copy, action);
}

@compute @workgroup_size(GROUP)
fn observe(@builtin(global_invocation_id) id: vec3u) {
    let copy = id.x;
    if copy >= task.copies {
        return;
    }
    observe_state(copy);
    let made = episodes[copy].made + 1u;
    episodes[copy].made = made;
    let square = seen[0] * seen[0] + seen[1] * seen[1] + seen[2] * seen[2];
    let turning = seen[15] * seen[15] + seen[16] * seen[16] + seen[17] * seen[17];
    // The widths 0.5 m and 0.1 m, and the weights of examples/hover.toml.
    let reward = exp(-0.5 * square / 0.25) + 0.5 * exp(-0.5 * square / 0.01) - 0.01 * turning;
    var reason = RUNNING;
    if counters[copy].y != 0u || !is_finite(reward) {
        reason = NOT_FINITE;
    } else if square > 4.0 {
        reason = ENDED;
    } else if made >= task.time_limit {
        reason = TIMED_OUT;
    }
    record[reward_place(copy)] = select(0.0, reward, is_finite(reward));
    record[reason_place(copy)] = reason;
    if reason != RUNNING {
        if reason == TIMED_OUT {
            // At most once in a rollout, because episodes are longer than rollouts.
            write_seen(final_place(copy));
        }
        begin_episode(copy, episodes[copy].number + 1u);
        observe_state(copy);
    }
    // The next `fly_network` writes the others.
    if task.now + 1u == task.decisions {
        write_seen(observation_place(task.decisions, copy));
    }
}
