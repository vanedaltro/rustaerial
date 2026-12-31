// What every kernel shares: the buffers, where a number of a copy is, and the loop over steps.
//
// All numbers of all copies are in two buffers, `state` and `inputs`, with one region for each
// quantity of the engine. A kernel defines
//
//     fn load(copy: u32)          reads a copy into private variables
//     fn step() -> u32            makes a step; 0, or which quantity would not be finite
//     fn store(copy: u32)         writes the copy back
//
// The text before this file has the constants GROUP, WIDTH and those of the regions.

struct Run {
    copies: u32,
    // Copies with the spare ones that fill the last block.
    lanes: u32,
    // Steps of each dispatch.
    steps: u32,
    spare: u32,
}

@group(0) @binding(0) var<uniform> model: Model;
@group(0) @binding(1) var<uniform> run: Run;
@group(0) @binding(2) var<storage, read_write> state: array<f32>;
@group(0) @binding(3) var<storage, read> inputs: array<f32>;
// For each copy the steps made since the upload, and why it stopped (0: it did not).
@group(0) @binding(4) var<storage, read_write> counters: array<vec2u>;

// Where element `element` of a quantity is. `region` is the number of elements per copy in the
// regions before it, and `size` its own. This is the formula of `BatchState`, so its arrays are
// copied as they are. WIDTH is the number of copies in a block, 0 for all.
fn place(region: u32, size: u32, element: u32, copy: u32) -> u32 {
    if WIDTH == 0u {
        return (region + element) * run.lanes + copy;
    }
    // Never a division by zero, also where a compiler looks at this line for WIDTH = 0.
    let width = max(WIDTH, 1u);
    return region * run.lanes + (copy / width * size + element) * width + copy % width;
}

// WGSL lets a compiler assume that there are neither infinities nor NaN, so `x != x` may be
// left out. Looking at the bits is about whole numbers and stays.
fn is_finite(value: f32) -> bool {
    return (bitcast<u32>(value) & 0x7f800000u) != 0x7f800000u;
}

fn are_finite(values: vec3f) -> bool {
    return all((bitcast<vec3u>(values) & vec3u(0x7f800000u)) != vec3u(0x7f800000u));
}

@compute @workgroup_size(GROUP)
fn main(@builtin(global_invocation_id) id: vec3u) {
    let copy = id.x;
    if copy >= run.copies {
        return;
    }
    var counter = counters[copy];
    if counter.y != 0u {
        return;
    }
    load(copy);
    for (var made = 0u; made < run.steps; made++) {
        // A step that fails changes nothing, as on the CPU.
        counter.y = step();
        if counter.y != 0u {
            break;
        }
        counter.x++;
    }
    store(copy);
    counters[copy] = counter;
}
