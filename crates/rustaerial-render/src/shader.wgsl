// Draws solids with metal-rough surfaces and pictures on them, the lights of the model, one of
// which casts a shadow, and light from all sides. The Rust code fills the buffers: `plan.rs`
// the frame, `lights.rs` the lights, and `instance.rs` the instances.
//
// All places are relative to the camera, in axes of the world. Colours are amounts of
// light; the target turns them into sRGB values when they are stored.

struct Light {
    // Its place, and 1 if it has one, or 0 if it is as far as the sun.
    position: vec4<f32>,
    // Where it shines to, and the cosine of the angle at which its cone ends.
    direction: vec4<f32>,
    // Its strength, and the exponent by which it gets weaker away from its axis.
    diffuse: vec4<f32>,
    // That of highlights, and 1 if it casts the shadow.
    specular: vec4<f32>,
    // It is divided by x + y * distance + z * distance^2.
    attenuation: vec4<f32>,
    ambient: vec4<f32>,
}

struct Frame {
    clip_from_relative: mat4x4<f32>,
    shadow_from_relative: mat4x4<f32>,
    // The part of the shadow map for this view: its corner, its width, and that of a pixel,
    // all as shares of the whole.
    shadow_tile: vec4<f32>,
    // The width of a pixel of the shadow in metres, or at a distance of 1 m if the light
    // has a place; 1 if red and blue are swapped; and the number of lights.
    numbers: vec4<f32>,
    // The light at the camera.
    diffuse: vec4<f32>,
    specular: vec4<f32>,
    ambient: vec4<f32>,
    // From above and from below.
    around: vec4<f32>,
    // From the camera to the middle of the picture, 1 m away, and from there to its right and
    // upper edge.
    right: vec4<f32>,
    up: vec4<f32>,
    ahead: vec4<f32>,
    lights: array<Light, 16>,
}

@group(0) @binding(0) var<uniform> frame: Frame;
@group(1) @binding(0) var shadow_map: texture_depth_2d;
@group(1) @binding(1) var shadow_sampler: sampler_comparison;
@group(2) @binding(0) var flat_picture: texture_2d<f32>;
@group(2) @binding(1) var cube_picture: texture_cube<f32>;
@group(2) @binding(2) var picture_sampler: sampler;

struct Vertex {
    @location(0) position: vec3<f32>,
    @location(1) normal: vec3<f32>,
    // To which end of a capsule it belongs: -1, 0 or 1.
    @location(2) end: f32,
    // Its place in a flat picture.
    @location(3) picture: vec2<f32>,
    // Three rows: axes and place.
    @location(4) x: vec4<f32>,
    @location(5) y: vec4<f32>,
    @location(6) z: vec4<f32>,
    // Three factors, and half the length of a capsule.
    @location(7) size: vec4<f32>,
    @location(8) color: vec4<f32>,
    // Metal, roughness, own light, reflection.
    @location(9) surface: vec4<f32>,
    // Whether light matters; 0 for no picture, 1 for a flat one and 2 for a cube; and the
    // numbers of the body and the shape.
    @location(10) flags: vec4<f32>,
    // Two factors and an offset for the place in a flat picture, or three factors for the
    // direction in a cube.
    @location(11) mapping: vec4<f32>,
}

struct Fragment {
    @builtin(position) clip: vec4<f32>,
    @location(0) place: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) @interpolate(flat) color: vec4<f32>,
    @location(3) @interpolate(flat) surface: vec4<f32>,
    @location(4) @interpolate(flat) flags: vec4<f32>,
    // The place in a flat picture, or the direction in a cube.
    @location(5) picture: vec3<f32>,
}

// The place on the shape, in its own axes.
fn own(vertex: Vertex) -> vec3<f32> {
    return vertex.position * vertex.size.xyz + vec3(0.0, 0.0, vertex.end * vertex.size.w);
}

fn place(vertex: Vertex) -> vec3<f32> {
    let point = vec4(own(vertex), 1.0);
    return vec3(dot(vertex.x, point), dot(vertex.y, point), dot(vertex.z, point));
}

@vertex
fn solid(vertex: Vertex) -> Fragment {
    var out: Fragment;
    out.place = place(vertex);
    out.clip = frame.clip_from_relative * vec4(out.place, 1.0);
    // Stretching a surface turns its normal the other way. Something without a size in
    // one direction has no surface to look at there.
    let normal = vertex.normal / max(vertex.size.xyz, vec3(1e-9));
    out.normal = normalize(vec3(dot(vertex.x.xyz, normal), dot(vertex.y.xyz, normal),
        dot(vertex.z.xyz, normal)));
    out.color = vertex.color;
    out.surface = vertex.surface;
    out.flags = vertex.flags;
    out.picture = own(vertex) * vertex.mapping.xyz;
    if vertex.flags.y < 1.5 {
        out.picture = vec3(vertex.picture * vertex.mapping.xy + vertex.mapping.zw, 0.0);
    }
    return out;
}

@vertex
fn shadow_caster(vertex: Vertex) -> @builtin(position) vec4<f32> {
    return frame.shadow_from_relative * vec4(place(vertex), 1.0);
}

// How much of the light reaches this place: 0 in the shadow and 1 outside.
fn reaching(place: vec3<f32>, normal: vec3<f32>, to_light: vec3<f32>, distance: f32) -> f32 {
    // A little off the surface, or it would cast a shadow onto itself.
    let pixel = frame.numbers.x * distance;
    let slope = 1.0 - max(dot(normal, to_light), 0.0);
    let start = place + (normal * (0.5 + 1.5 * slope) + to_light) * pixel;
    let clip = frame.shadow_from_relative * vec4(start, 1.0);
    let seen = clip.xyz / clip.w;
    let at = vec2(seen.x, -seen.y) * 0.5 + 0.5;
    let tile = frame.shadow_tile;
    var sum = 0.0;
    for (var row = -1; row <= 1; row++) {
        for (var column = -1; column <= 1; column++) {
            let offset = vec2(f32(column), f32(row)) * tile.w;
            sum += textureSampleCompareLevel(shadow_map, shadow_sampler,
                tile.xy + at * tile.z + offset, seen.z);
        }
    }
    // Two pixels away from the border, where the next part of the map begins.
    let border = 2.0 * tile.w / tile.z;
    let is_inside = clip.w > 0.0 && all(at > vec2(border)) && all(at < vec2(1.0 - border))
        && seen.z < 1.0;
    // Shadows end with the map. They fade away there, or a piece of one would lie on the ground.
    let from_middle = max(abs(at.x - 0.5), abs(at.y - 0.5));
    let fade = smoothstep(0.42, 0.5, from_middle);
    return select(1.0, mix(sum / 9.0, 1.0, fade), is_inside);
}

// The light from one direction that goes to the camera, times pi. The usual
// microfacet model: distribution of T. Trowbridge and K. Reitz (GGX), shadowing of
// B. Smith in the form of E. Heitz, "Understanding the Masking-Shadowing Function in
// Microfacet-Based BRDFs", JCGT 3(2), 2014, and the Fresnel term of C. Schlick.
fn reflected(normal: vec3<f32>, to_eye: vec3<f32>, to_light: vec3<f32>,
        color: vec3<f32>, surface: vec4<f32>, diffuse: vec3<f32>, specular: vec3<f32>)
        -> vec3<f32> {
    let facing = dot(normal, to_light);
    if facing <= 0.0 {
        return vec3(0.0);
    }
    let metallic = surface.x;
    // Below this, a highlight is smaller than a pixel and flickers.
    let alpha = pow(max(surface.y, 0.05), 2.0);
    let half_way = normalize(to_eye + to_light);
    // Rounding can make these a little larger than 1. A power of the negative number that
    // follows is undefined: some cards make it 0, and others draw a black pixel.
    let nh = clamp(dot(normal, half_way), 0.0, 1.0);
    let nv = clamp(dot(normal, to_eye), 1e-4, 1.0);
    let vh = clamp(dot(to_eye, half_way), 0.0, 1.0);
    let head_on = mix(vec3(0.08 * surface.w), color, metallic);
    let fresnel = head_on + (1.0 - head_on) * pow(1.0 - vh, 5.0);
    let a2 = alpha * alpha;
    let bottom = nh * nh * (a2 - 1.0) + 1.0;
    let spread = a2 / (bottom * bottom);
    let hidden = facing * sqrt(nv * nv * (1.0 - a2) + a2) + nv * sqrt(facing * facing * (1.0 - a2) + a2);
    let mirror = fresnel * spread * 0.5 / hidden;
    let matte = (1.0 - fresnel) * (1.0 - metallic) * color;
    return (matte * diffuse + mirror * specular) * facing;
}

// What a light of the model adds.
fn lit(light: Light, place: vec3<f32>, normal: vec3<f32>, to_eye: vec3<f32>,
        color: vec3<f32>, surface: vec4<f32>) -> vec3<f32> {
    let offset = light.position.xyz - place;
    let has_place = light.position.w > 0.5;
    let distance = select(1.0, max(length(offset), 1e-6), has_place);
    let to_light = select(-light.direction.xyz, offset / distance, has_place);
    let divisor = light.attenuation.x + light.attenuation.y * distance
        + light.attenuation.z * distance * distance;
    var reach = 1.0 / max(divisor, 1e-6);
    let edge = light.direction.w;
    if edge > -1.5 {
        let along = dot(-to_light, light.direction.xyz);
        // The edge of the cone is a little soft, or it would have steps.
        let cone = smoothstep(edge, mix(edge, 1.0, 0.03), along);
        reach *= cone * pow(max(along, 1e-6), light.diffuse.w);
    }
    if reach <= 0.0 {
        return vec3(0.0);
    }
    var direct = reflected(normal, to_eye, to_light, color, surface, light.diffuse.rgb,
        light.specular.rgb);
    if light.specular.w > 0.5 && dot(normal, to_light) > 0.0 {
        direct *= reaching(place, normal, to_light, distance);
    }
    return (direct + color * light.ambient.rgb) * reach;
}

fn stored(light: vec3<f32>, opacity: f32) -> vec4<f32> {
    return vec4(select(light, light.bgr, frame.numbers.y > 0.5), opacity);
}

@fragment
fn shaded(in: Fragment) -> @location(0) vec4<f32> {
    // How much the place in the picture changes from pixel to pixel, which can only be asked
    // here, where all pixels come by.
    let across = dpdx(in.picture);
    let down = dpdy(in.picture);
    var paint = in.color;
    if in.flags.y > 1.5 {
        paint *= textureSampleGrad(cube_picture, picture_sampler, in.picture, across, down);
    } else if in.flags.y > 0.5 {
        paint *= textureSampleGrad(flat_picture, picture_sampler, in.picture.xy, across.xy,
            down.xy);
    }
    let color = paint.rgb;
    if in.flags.x < 0.5 {
        return stored(color, paint.a);
    }
    let normal = normalize(in.normal);
    let to_eye = normalize(-in.place);
    // A light at the camera, so that nothing is quite dark.
    var light = reflected(normal, to_eye, to_eye, color, in.surface, frame.diffuse.rgb,
        frame.specular.rgb);
    // From all sides, more from the sky than from the ground.
    light += color * (frame.ambient.rgb
        + mix(frame.around.y, frame.around.x, normal.z * 0.5 + 0.5));
    light += color * in.surface.z;
    for (var number = 0; number < i32(frame.numbers.z); number++) {
        light += lit(frame.lights[number], in.place, normal, to_eye, color, in.surface);
    }
    return stored(light, paint.a);
}

@fragment
fn numbers(in: Fragment) -> @location(0) vec2<i32> {
    return vec2<i32>(in.flags.zw);
}

struct Sky {
    @builtin(position) clip: vec4<f32>,
    @location(0) direction: vec3<f32>,
}

// One triangle over the whole picture, infinitely far away.
@vertex
fn everywhere(@builtin(vertex_index) corner: u32) -> Sky {
    let at = vec2(f32(corner & 1u) * 4.0 - 1.0, f32(corner >> 1u) * 4.0 - 1.0);
    var out: Sky;
    out.clip = vec4(at, 0.0, 1.0);
    out.direction = frame.ahead.xyz + frame.right.xyz * at.x + frame.up.xyz * at.y;
    return out;
}

@fragment
fn sky(in: Sky) -> @location(0) vec4<f32> {
    // In MuJoCo, y of the picture is up.
    let direction = vec3(in.direction.x, in.direction.z, -in.direction.y);
    return stored(textureSample(cube_picture, picture_sampler, direction).rgb, 1.0);
}
