// Draws flights that rustaerial has simulated. The numbers are in data/*.json.
// Axes are those of the simulator: x forward, y left, z up, in metres.
import * as THREE from './vendor/three.module.min.js';

const INK = '#13242e', MAGENTA = '#d6127e', SKY = '#dceff0', ORANGE = '#e8762c';
const still = matchMedia('(prefers-reduced-motion: reduce)');

function merge(parts) {
  const position = [], normal = [], color = [];
  for (const [geometry, tint, place] of parts) {
    const g = geometry.toNonIndexed();
    if (place) g.applyMatrix4(place);
    const c = new THREE.Color(tint);
    position.push(...g.attributes.position.array);
    normal.push(...g.attributes.normal.array);
    for (let i = 0; i < g.attributes.position.count; i++) color.push(c.r, c.g, c.b);
  }
  const out = new THREE.BufferGeometry();
  out.setAttribute('position', new THREE.Float32BufferAttribute(position, 3));
  out.setAttribute('normal', new THREE.Float32BufferAttribute(normal, 3));
  out.setAttribute('color', new THREE.Float32BufferAttribute(color, 3));
  return out;
}
const at = (x, y, z, turn = 0) => new THREE.Matrix4().makeRotationZ(turn).setPosition(x, y, z);
const upright = (r1, r2, h, n = 14) => new THREE.CylinderGeometry(r1, r2, h, n).rotateX(Math.PI / 2);

// Arms and rotors are where the model files have them.
function airframe(rotors, radius) {
  const parts = [
    [new THREE.BoxGeometry(.2, .1, .045), '#f7f7ef', at(0, 0, 0)],
    [new THREE.BoxGeometry(.13, .07, .03), INK, at(-.01, 0, .035)],
    [new THREE.BoxGeometry(.035, .05, .035), MAGENTA, at(.11, 0, .005)],
  ];
  const disc = [], where = [], turn = [];
  rotors.forEach(([x, y], i) => {
    const long = Math.hypot(x, y), angle = Math.atan2(y, x);
    parts.push([new THREE.BoxGeometry(long, .024, .016), INK, at(x / 2, y / 2, 0, angle)]);
    parts.push([upright(.02, .024, .045), x > .01 ? MAGENTA : '#f7f7ef', at(x, y, .012)]);
    const g = new THREE.CircleGeometry(radius, 28).toNonIndexed(), p = g.attributes.position;
    for (let k = 0; k < p.count; k++) {
      disc.push(p.getX(k) + x, p.getY(k) + y, .042);
      where.push(p.getX(k) / radius, p.getY(k) / radius);
      turn.push(i % 2 ? 1 : -1);
    }
  });
  const discs = new THREE.BufferGeometry();
  discs.setAttribute('position', new THREE.Float32BufferAttribute(disc, 3));
  discs.setAttribute('where', new THREE.Float32BufferAttribute(where, 2));
  discs.setAttribute('turn', new THREE.Float32BufferAttribute(turn, 1));
  return { body: merge(parts), discs };
}
const QUAD = [[.15, .15], [-.15, .15], [-.15, -.15], [.15, -.15]];
const HEXA = [[.2598, .15], [0, .3], [-.2598, .15], [-.2598, -.15], [0, -.3], [.2598, -.15]];

class Fleet {
  constructor(scene, count, rotors, radius, tint = INK, shadows = true) {
    const { body, discs } = airframe(rotors, radius);
    this.count = count;
    this.bodies = new THREE.InstancedMesh(body, new THREE.MeshStandardMaterial({ vertexColors: true, roughness: .55 }), count);
    this.time = { value: 0 };
    this.discs = new THREE.InstancedMesh(discs, new THREE.ShaderMaterial({
      transparent: true, depthWrite: false, side: THREE.DoubleSide,
      uniforms: { time: this.time, tint: { value: new THREE.Color(tint) } },
      vertexShader: `attribute vec2 where; attribute float turn; varying vec2 w; varying float t;
        void main() { w = where; t = turn; gl_Position = projectionMatrix * modelViewMatrix * instanceMatrix * vec4(position, 1.); }`,
      fragmentShader: `uniform float time; uniform vec3 tint; varying vec2 w; varying float t;
        void main() {
          float r = length(w), a = atan(w.y, w.x) + t * time * 21.;
          float blade = smoothstep(.72, 1., abs(cos(a))) * .5;
          float rim = smoothstep(.9, .97, r) * .35;
          gl_FragColor = vec4(tint, .13 + blade * smoothstep(.05, .3, r) + rim);
          #include <colorspace_fragment>
        }`,
    }), count);
    this.all = [this.bodies, this.discs];
    if (shadows) {
      this.shadows = new THREE.InstancedMesh(new THREE.CircleGeometry(.24, 20),
        new THREE.MeshBasicMaterial({ color: INK, transparent: true, opacity: .2, depthWrite: false }), count);
      this.all.push(this.shadows);
    }
    for (const mesh of this.all) { mesh.frustumCulled = false; scene.add(mesh); }
    this.matrix = new THREE.Matrix4(); this.one = new THREE.Vector3(1, 1, 1);
    this.flat = new THREE.Quaternion();
  }
  put(i, p, q) {
    this.matrix.compose(p, q, this.one);
    this.bodies.setMatrixAt(i, this.matrix); this.discs.setMatrixAt(i, this.matrix);
    if (this.shadows) this.shadows.setMatrixAt(i, this.matrix.compose(shade.set(p.x, p.y, .015), this.flat, this.one));
  }
  done() { for (const mesh of this.all) mesh.instanceMatrix.needsUpdate = true; }
  set visible(v) { for (const mesh of this.all) mesh.visible = v; }
}
const shade = new THREE.Vector3();

class Flight {
  constructor(data) {
    Object.assign(this, data);
    this.seconds = (this.steps - 1) / this.hertz;
    this.q2 = new THREE.Quaternion();
  }
  read(seconds, vehicle, p, q) {
    const f = Math.min(Math.max(seconds, 0) * this.hertz, this.steps - 1.001);
    const i = Math.floor(f), s = f - i, a = (i * this.vehicles + vehicle), b = a + this.vehicles;
    const mix = (list, n, k, scale) => (list[a * n + k] * (1 - s) + list[b * n + k] * s) / scale;
    p.set(mix(this.position_mm, 3, 0, 1e3), mix(this.position_mm, 3, 1, 1e3), mix(this.position_mm, 3, 2, 1e3));
    if (q) {
      const A = this.attitude_1e4;
      q.set(A[a * 4 + 1], A[a * 4 + 2], A[a * 4 + 3], A[a * 4]).normalize();
      q.slerp(this.q2.set(A[b * 4 + 1], A[b * 4 + 2], A[b * 4 + 3], A[b * 4]).normalize(), s);
    }
  }
}
const loaded = {};
const load = name => loaded[name] ??= fetch(`data/${name}.json`).then(r => {
  if (!r.ok) throw new Error(`data/${name}.json: ${r.status}`);
  return r.json();
}).then(d => new Flight(d));

// Hills with the contour lines of a chart. The middle is flat, as the floor of the models is.
function chart() {
  const wave = (x, y) => .5 + .2 * Math.sin(x * .17 + 1.3 * Math.sin(y * .11 + .6)) + .17 * Math.sin(y * .21 - x * .07 + 2.1)
    + .09 * Math.sin(x * .43 + y * .29) + .05 * Math.sin(y * .71 - x * .53 + 1);
  const g = new THREE.PlaneGeometry(150, 150, 220, 220), p = g.attributes.position, paint = [];
  for (let i = 0; i < p.count; i++) {
    const x = p.getX(i), y = p.getY(i), r = Math.hypot(x, y), v = wave(x, y);
    const rise = THREE.MathUtils.smoothstep(r, 11, 34);
    p.setZ(i, Math.max(v - .36, 0) * rise * 15); paint.push(v);
  }
  g.setAttribute('paint', new THREE.Float32BufferAttribute(paint, 1));
  const color = c => ({ value: new THREE.Color(c) });
  return new THREE.Mesh(g, new THREE.ShaderMaterial({
    uniforms: { sky: color(SKY), sea: color('#a5d5e6'), low: color('#eef3d9'), mid: color('#fbf3d3'), high: color('#eccf9c'), line: color('#a8551b'), ring: color(MAGENTA), ink: color('#3b6c86') },
    vertexShader: `attribute float paint; varying float v; varying vec3 w; varying float d;
      void main() { v = paint; w = position; vec4 e = modelViewMatrix * vec4(position, 1.); d = -e.z; gl_Position = projectionMatrix * e; }`,
    fragmentShader: `uniform vec3 sky, sea, low, mid, high, line, ring, ink; varying float v; varying vec3 w; varying float d;
      float stroke(float x, float wide) { float f = abs(fract(x - .5) - .5) / fwidth(x); return 1. - smoothstep(wide - .5, wide + .5, f); }
      void main() {
        vec3 c = mix(low, mid, smoothstep(.42, .6, v)); c = mix(c, high, smoothstep(.6, .9, v));
        float shore = smoothstep(.355, .36, v); c = mix(sea, c, shore);
        float near = 1. - smoothstep(20., 58., d);
        c = mix(c, line, stroke(v * 34., .55) * .42 * shore * near);
        c = mix(c, line, stroke(v * 6.8, 1.1) * .75 * shore * near);
        c = mix(c, ink, max(stroke(w.x / 8., .5), stroke(w.y / 8., .5)) * .5 * near);
        float r = length(w.xy), e = fwidth(r);
        float solid = 1. - smoothstep(.06, .06 + e, abs(r - 9.5));
        float soft = smoothstep(8.3, 9.5, r) * step(r, 9.5) * .2;
        float tick = step(.955, cos(atan(w.y, w.x) * 36.)) * step(9.5, r) * (1. - smoothstep(10., 10. + e, r));
        c = mix(c, ring, max(max(solid, soft), tick * .9));
        gl_FragColor = vec4(mix(c, sky, smoothstep(16., 62., d)), 1.);
        #include <colorspace_fragment>
      }`,
  }));
}

function lights(scene) {
  scene.add(new THREE.HemisphereLight('#ffffff', '#cdbb92', 2.1));
  const sun = new THREE.DirectionalLight('#fff6e0', 2.4); sun.position.set(-5, 6, 9); scene.add(sun);
}

class Trails {
  constructor(scene, count, long) {
    this.count = count; this.long = long;
    const n = count * long * 2, index = [], fade = [];
    for (let v = 0; v < count; v++) for (let k = 0; k < long; k++) {
      const i = (v * long + k) * 2; fade.push(1 - k / (long - 1), 1 - k / (long - 1));
      if (k) index.push(i - 2, i - 1, i, i - 1, i + 1, i);
    }
    this.geometry = new THREE.BufferGeometry(); this.places = new Float32Array(n * 3);
    this.geometry.setAttribute('position', new THREE.BufferAttribute(this.places, 3));
    this.geometry.setAttribute('fade', new THREE.Float32BufferAttribute(fade, 1));
    this.geometry.setIndex(index);
    this.mesh = new THREE.Mesh(this.geometry, new THREE.ShaderMaterial({
      transparent: true, depthWrite: false, side: THREE.DoubleSide, uniforms: { tint: { value: new THREE.Color(MAGENTA) } },
      vertexShader: 'attribute float fade; varying float f; void main() { f = fade; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.); }',
      fragmentShader: 'uniform vec3 tint; varying float f; void main() { gl_FragColor = vec4(tint, f * f * .8);\n#include <colorspace_fragment>\n}',
    }));
    this.mesh.frustumCulled = false; scene.add(this.mesh);
  }
  draw(flight, seconds, vehicles, length, wide, eye) {
    const p = new THREE.Vector3(), last = new THREE.Vector3(), side = new THREE.Vector3(), look = new THREE.Vector3();
    vehicles.forEach((v, n) => {
      flight.read(seconds, v, last);
      for (let k = 0; k < this.long; k++) {
        flight.read(seconds - (k + .6) * length / this.long, v, p);
        side.subVectors(last, p); if (side.lengthSq() < 1e-9) side.set(0, 0, 1e-4);
        side.cross(look.subVectors(eye, p)).normalize().multiplyScalar(wide * (1 - .7 * k / this.long));
        const i = (n * this.long + k) * 6;
        this.places.set([p.x + side.x, p.y + side.y, p.z + side.z, p.x - side.x, p.y - side.y, p.z - side.z], i);
        last.copy(p);
      }
    });
    this.geometry.setDrawRange(0, vehicles.length * (this.long - 1) * 6);
    this.geometry.attributes.position.needsUpdate = true;
  }
}

function gates(scene) {
  const group = new THREE.Group(), paint = new THREE.MeshStandardMaterial({ color: ORANGE, roughness: .6 });
  for (const [x, y, z, degrees] of [[4, 0, 1.5, 90], [0, 3, 2, 180], [-4, 0, 1.5, 270], [0, -3, 1.2, 0]]) {
    const gate = new THREE.Group(); gate.position.set(x, y, z); gate.rotation.z = degrees * Math.PI / 180;
    for (const [size, place] of [[[.1, .1, 1.4], [0, .65, 0]], [[.1, .1, 1.4], [0, -.65, 0]], [[.1, 1.2, .1], [0, 0, .65]], [[.1, 1.2, .1], [0, 0, -.65]]]) {
      const bar = new THREE.Mesh(new THREE.BoxGeometry(...size), paint); bar.position.set(...place); gate.add(bar);
    }
    const shadow = new THREE.Mesh(new THREE.PlaneGeometry(.16, 1.4), new THREE.MeshBasicMaterial({ color: INK, transparent: true, opacity: .16, depthWrite: false }));
    shadow.position.z = .012 - z; gate.add(shadow); group.add(gate);
  }
  scene.add(group); return group;
}

// Runs only while the canvas can be seen. `draw` gets the seconds since the last picture.
function stage(canvas, { shift, resize, draw }) {
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true, powerPreference: 'high-performance' });
  const camera = new THREE.PerspectiveCamera(40, 1, .05, 200); camera.up.set(0, 0, 1);
  let seen = false, frame = 0, last = 0;
  const size = () => {
    const w = canvas.clientWidth, h = canvas.clientHeight; if (!w || !h) return;
    renderer.setPixelRatio(Math.min(devicePixelRatio, w > 1000 ? 1.5 : 2)); renderer.setSize(w, h, false);
    camera.aspect = w / h; const [x, y] = shift(w, h); camera.setViewOffset(w, h, -x * w, -y * h, w, h); resize?.(w, h);
    if (!frame) once();
  };
  const once = () => { draw(0, camera); renderer.render(stage_.scene, camera); };
  const loop = now => {
    frame = requestAnimationFrame(loop);
    draw(Math.min((now - last) / 1000, .1), camera); last = now; renderer.render(stage_.scene, camera);
  };
  const wake = () => {
    const go = seen && !document.hidden;
    if (go && !frame) { last = performance.now(); frame = requestAnimationFrame(loop); }
    if (!go && frame) { cancelAnimationFrame(frame); frame = 0; }
  };
  const stage_ = { scene: new THREE.Scene(), camera, renderer, once };
  const start = () => {
    new ResizeObserver(size).observe(canvas);
    new IntersectionObserver(([e]) => { seen = e.isIntersecting; wake(); }).observe(canvas);
    document.addEventListener('visibilitychange', wake); size();
  };
  return Object.assign(stage_, { start });
}

const SCENES = {
  race: { rotors: 'quad', distance: 12.5, height: .42, look: [0, 0, 1.1], trail: .9, all: true },
  formation: { rotors: 'quad', distance: 15, height: .5, look: [0, 0, 1], trail: .8, all: true },
  slung_load: { rotors: 'quad', distance: 4.4, height: .16, look: [0, 0, 1.25], trail: 1.2 },
  motor_failure: { rotors: 'hexa', distance: 3.3, height: .32, look: [0, 0, 1.45], trail: 1 },
};

export async function flights(canvas, { onTime }) {
  let name = 'race', flight, seconds = 0, which = 0, turn = -.7, lift = 0, ride = false, paused = still.matches, zoom = 1;
  const p = new THREE.Vector3(), q = new THREE.Quaternion(), ahead = new THREE.Vector3(), eye = new THREE.Vector3(), target = new THREE.Vector3(0, 0, 1);
  let jump = true;
  const view = stage(canvas, {
    shift: (w, h) => w > 900 ? [.2, .03] : [0, .1],
    resize: w => { zoom = w > 900 ? 1 : 1.7; },
    draw(step, camera) {
      if (!flight) return;
      const set = SCENES[name];
      if (!paused) {
        seconds += step; fleets.quad.time.value += step; fleets.hexa.time.value += step; if (!ride) turn += step * .045;
        if (seconds > flight.seconds) { seconds = 0; jump = true; if (!set.all) which = (which + 1) % flight.vehicles; }
      }
      const fleet = fleets[set.rotors], list = set.all ? [...Array(flight.vehicles).keys()] : [which];
      list.forEach((v, i) => { flight.read(seconds, v, p, q); fleet.put(i, p, q); });
      for (const mesh of fleet.all) mesh.count = list.length; fleet.done();
      flight.read(seconds, list[0], p, q);
      const load = flight.load_mm; ball.visible = rope.visible = goal.visible = !!load;
      if (load) {
        const f = Math.min(seconds * flight.hertz, flight.steps - 1.001), i = Math.floor(f), s = f - i, n = flight.vehicles * 3;
        ball.position.fromArray([0, 1, 2].map(k => (load[i * n + which * 3 + k] * (1 - s) + load[(i + 1) * n + which * 3 + k] * s) / 1e3));
        rope.position.addVectors(ball.position, p).multiplyScalar(.5); rope.scale.set(1, ball.position.distanceTo(p), 1);
        rope.quaternion.setFromUnitVectors(ahead.set(0, 1, 0), eye.subVectors(p, ball.position).normalize());
        goal.position.fromArray(flight.goal_mm.slice(which * 3, which * 3 + 3).map(x => x / 1e3)); goal.quaternion.copy(camera.quaternion);
      }
      if (ride) {
        flight.read(seconds + .12, list[0], ahead); ahead.sub(p); ahead.z *= .3;
        if (ahead.lengthSq() < 1e-4) ahead.set(1, 0, 0); ahead.normalize();
        eye.copy(p).addScaledVector(ahead, -1.7); eye.z += .55; ahead.multiplyScalar(1.6).add(p);
        const k = jump ? 1 : 1 - Math.exp(-step * 7); camera.position.lerp(eye, k); target.lerp(ahead, k); camera.fov = 62;
      } else {
        const d = set.distance * zoom, e = Math.min(Math.max(set.height + lift, .04), 1.4);
        ahead.fromArray(set.look);
        if (name === 'formation') { flight.read(seconds, 11, eye); flight.read(seconds, 20, target); ahead.addVectors(eye, target).multiplyScalar(.5).setZ(1); }
        camera.position.set(Math.cos(turn) * Math.cos(e) * d, Math.sin(turn) * Math.cos(e) * d, Math.sin(e) * d).add(ahead);
        camera.position.z = Math.max(camera.position.z, .25); target.copy(ahead); camera.fov = 40;
      }
      jump = false; camera.updateProjectionMatrix(); camera.lookAt(target); camera.updateMatrixWorld();
      trails.draw(flight, seconds, list, set.trail, name === 'race' ? .03 : .016, camera.position);
      onTime?.(seconds, flight.seconds);
    },
  });
  const { scene } = view; lights(scene); scene.add(chart());
  const fleets = { quad: new Fleet(scene, 32, QUAD, .12), hexa: new Fleet(scene, 1, HEXA, .127) };
  const trails = new Trails(scene, 32, 40), course = gates(scene);
  const ball = new THREE.Mesh(new THREE.SphereGeometry(.05, 20, 14), new THREE.MeshStandardMaterial({ color: ORANGE, roughness: .5 }));
  const rope = new THREE.Mesh(new THREE.CylinderGeometry(.005, .005, 1, 6), new THREE.MeshBasicMaterial({ color: INK }));
  const goal = new THREE.Mesh(new THREE.RingGeometry(.1, .112, 40), new THREE.MeshBasicMaterial({ color: MAGENTA, side: THREE.DoubleSide }));
  scene.add(ball, rope, goal);
  const show = async next => {
    const data = await load(next); name = next; flight = data; seconds = still.matches ? 2.2 : 0; which = 0; lift = 0; jump = true;
    course.visible = name === 'race'; for (const key in fleets) fleets[key].visible = key === SCENES[name].rotors; view.once();
  };
  let from = null;
  canvas.addEventListener('pointerdown', e => { from = [e.clientX, e.clientY]; canvas.setPointerCapture(e.pointerId); });
  canvas.addEventListener('pointermove', e => {
    if (!from) return;
    turn -= (e.clientX - from[0]) * .006; lift += (e.clientY - from[1]) * .004; from = [e.clientX, e.clientY]; if (paused) view.once();
  });
  for (const end of ['pointerup', 'pointercancel']) canvas.addEventListener(end, () => { from = null; });
  await show('race'); view.start();
  return {
    show,
    ride(on) { ride = on; jump = true; view.once(); },
    pause(on) { paused = on; },
    get paused() { return paused; },
    seek(s) { seconds = s; jump = true; view.once(); },
  };
}

// One recorded formation of 32 drones, drawn 32 times.
export async function swarm(canvas) {
  const flight = await load('formation'), tiles = 32, each = flight.vehicles;
  let time = 2, away = 0;
  const p = new THREE.Vector3(), q = new THREE.Quaternion();
  const view = stage(canvas, {
    shift: w => w > 900 ? [.2, 0] : [0, .24],
    draw(step, camera) {
      if (!still.matches) { time += step; away += step * .05; fleet.time.value += step; }
      for (let t = 0; t < tiles; t++) {
        const s = Math.abs(((time * .6 + t * 1.37) % (2 * (flight.seconds - 3))) - (flight.seconds - 3)) + 3;
        const x = (Math.floor(t / 4) - 3.5) * 7, y = (t % 4 - 1.5) * 12;
        for (let v = 0; v < each; v++) { flight.read(s, v, p, q); p.x += x; p.y += y; fleet.put(t * each + v, p, q); }
      }
      fleet.done();
      camera.position.set(-25 + Math.sin(away) * 3, -14 + Math.cos(away * .8) * 4, 8.5); camera.lookAt(0, 4, 0); camera.updateMatrixWorld();
    },
  });
  view.scene.fog = new THREE.Fog(MAGENTA, 22, 62);
  lights(view.scene); const fleet = new Fleet(view.scene, tiles * each, QUAD, .12, '#ffffff', false); view.start();
}

export { THREE, INK, MAGENTA, SKY, ORANGE, QUAD, HEXA, still, merge, at, upright, Fleet, Trails, load, chart, lights, gates, stage };
