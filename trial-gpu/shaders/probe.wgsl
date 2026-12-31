// What the arithmetic of a GPU does with the things that WGSL leaves open. One number of
// `values` for each invocation, and eleven results.

override GROUP: u32 = 64;

@group(0) @binding(0) var<storage, read> values: array<f32>;
@group(0) @binding(1) var<storage, read_write> results: array<f32>;

@compute @workgroup_size(GROUP)
fn main(@builtin(global_invocation_id) id: vec3u) {
    let x = values[id.x];
    let at = 11u * id.x;
    results[at] = sin(x);
    results[at + 1u] = cos(x);
    results[at + 2u] = sqrt(x);
    results[at + 3u] = 1.0 / x;
    results[at + 4u] = exp(-x);
    // Kahan's summation of a thousand small numbers onto a large one. A compiler that may
    // reorder sums can turn the carry into zero.
    var sum = 4096.0;
    var carry = 0.0;
    var plain = 4096.0;
    var kept = 4096.0;
    var kept_carry = 0.0;
    for (var i = 0; i < 1000; i++) {
        let part = x * 1e-3 - carry;
        let next = sum + part;
        carry = (next - sum) - part;
        sum = next;
        plain += x * 1e-3;
        // The same without relying on the order: only whole multiples of 2^-10 are added, which
        // is exact, and the rest waits. No rule about real numbers makes a `floor` go away.
        let kept_part = x * 1e-3 - kept_carry;
        let whole = floor(kept_part * 1024.0) / 1024.0;
        kept += whole;
        kept_carry = whole - kept_part;
    }
    // Sum and carry are put together by the reader, because a compiler would reorder that too.
    results[at + 5u] = sum;
    results[at + 6u] = carry;
    results[at + 7u] = kept;
    results[at + 8u] = kept_carry;
    results[at + 9u] = plain;
    // Whether NaN is noticed by its bits.
    let broken = sqrt(-x);
    results[at + 10u] = f32((bitcast<u32>(broken) & 0x7f800000u) == 0x7f800000u);
}
