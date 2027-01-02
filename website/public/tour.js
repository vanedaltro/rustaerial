// The tour: one picture that stays while the text scrolls. Flights are recordings of the
// simulator, in data/*.json; the air, the current and the shapes of aircraft are drawn.
import { THREE, INK, MAGENTA, SKY, ORANGE, QUAD, HEXA, still, merge, at, upright, Fleet, Trails, load, chart, lights, gates, stage } from './scene.js';

const V = (x = 0, y = 0, z = 0) => new THREE.Vector3(x, y, z);
const paint = (color, more) => new THREE.MeshStandardMaterial({ color, roughness: .5, ...more });
const UP = V(0, 0, 1), ONE = V(1, 1, 1);
const box = (x, y, z) => new THREE.BoxGeometry(x, y, z);
const disc = (radius, tint, opacity) => new THREE.Mesh(new THREE.CircleGeometry(radius, 40),
  new THREE.MeshBasicMaterial({ color: tint, transparent: true, opacity, side: THREE.DoubleSide, depthWrite: false }));

class Arrow extends THREE.Group {
  constructor(tint) {
    super(); const look = new THREE.MeshBasicMaterial({ color: tint });
    this.rod = new THREE.Mesh(upright(.007, .007, 1), look); this.tip = new THREE.Mesh(upright(0, .02, .045), look); this.add(this.rod, this.tip);
  }
  set(from, way) {
    const long = way.length(); this.visible = long > .03; if (!this.visible) return;
    this.position.copy(from); this.quaternion.setFromUnitVectors(UP, way.clone().normalize());
    this.rod.scale.z = long - .04; this.rod.position.z = (long - .04) / 2; this.tip.position.z = long - .022;
  }
}

// Streaks of air or sparks of current: many small things that move.
class Streaks extends THREE.InstancedMesh {
  constructor(count, geometry, tint, opacity = 1) {
    super(geometry, new THREE.MeshBasicMaterial({ color: tint, transparent: true, opacity, depthWrite: false }), count);
    this.frustumCulled = false; this.m = new THREE.Matrix4(); this.turn = new THREE.Quaternion();
    this.seeds = Array.from({ length: count }, (_, i) => [1, 2, 3].map(k => (i * [.7548777, .5698403, .3819660][k - 1] + k * .31) % 1));
  }
  place(i, p, size) { this.setMatrixAt(i, this.m.compose(p, this.turn, size)); }
  done() { this.instanceMatrix.needsUpdate = true; }
}

// The quadcopter of examples/quadrotor.xml, in parts that can move away from each other.
function inside() {
  const group = new THREE.Group(), props = [], motors = [], arms = [];
  const shell = new THREE.Mesh(merge([[box(.19, .1, .035), '#fbfbf2', at(0, 0, .02)], [box(.12, .07, .02), '#9fb4bb', at(-.01, 0, .046)], [box(.03, .05, .03), MAGENTA, at(.105, 0, .018)]]), new THREE.MeshStandardMaterial({ vertexColors: true, roughness: .45 }));
  const battery = new THREE.Mesh(merge([[box(.13, .055, .034), ORANGE, at(0, 0, -.03)], [box(.02, .057, .036), '#fbfbf2', at(-.035, 0, -.03)]]), new THREE.MeshStandardMaterial({ vertexColors: true, roughness: .5 }));
  const plate = new THREE.Mesh(box(.15, .08, .008), paint('#9fb4bb')); group.add(shell, battery, plate);
  QUAD.forEach(([x, y], i) => {
    const long = Math.hypot(x, y), angle = Math.atan2(y, x);
    const arm = new THREE.Mesh(box(long - .03, .02, .014), paint('#c9d6d8')); arm.rotation.z = angle; arms.push(arm);
    const motor = new THREE.Mesh(merge([[upright(.021, .021, .026, 24), MAGENTA, at(0, 0, .02)], [upright(.006, .006, .03), '#fbfbf2', at(0, 0, .04)]]), new THREE.MeshStandardMaterial({ vertexColors: true, roughness: .35 })); motors.push(motor);
    const prop = new THREE.Group(), blades = new THREE.Group();
    for (const side of [0, Math.PI]) { const b = new THREE.Mesh(box(.108, .017, .003), paint('#fbfbf2')); b.position.set(Math.cos(side) * .058, 0, 0); b.rotation.x = side ? -.28 : .28; blades.add(b); }
    blades.add(new THREE.Mesh(upright(.009, .011, .014), paint(INK)));
    const ring = new THREE.Mesh(new THREE.RingGeometry(.1185, .12, 64), new THREE.MeshBasicMaterial({ color: '#8fcbe2', side: THREE.DoubleSide }));
    prop.add(blades, disc(.12, '#8fcbe2', .14), ring); prop.blades = blades; prop.way = i % 2 ? 1 : -1; props.push(prop);
    group.add(arm, motor, prop);
  });
  const ends = [V(), V(), V(), V()];
  return { group, ends, battery, shell, props, motors,
    pose(open, turn) {
      shell.position.z = .15 * open; battery.position.z = -.12 * open;
      QUAD.forEach(([x, y], i) => {
        const k = 1 + .22 * open;
        arms[i].position.set(x / 2 * k, y / 2 * k, 0); motors[i].position.set(x * k, y * k, .07 * open);
        props[i].position.set(x * k, y * k, .055 + .19 * open); props[i].blades.rotation.z = turn * props[i].way; ends[i].set(x * k, y * k, .02 + .07 * open);
      });
    } };
}

// The speed of the air through a rotor that hovers, after momentum theory: slow above, twice as fast far below.
const WASH = (() => {
  const R = .12, rows = []; let z = .3, t = 0;
  while (z > -.55) { const s = -z / R, v = 1 + s / Math.hypot(1, s); rows.push([t, z, v]); z -= v * .004 + .0006; t++; }
  return rows;
})();

function armDrone(scene) {
  const fleet = new Fleet(scene, 1, QUAD.map(p => p.map(n => n / .15 * .2)), .165);
  const root = new THREE.Group(), grey = paint('#43565f'), pink = paint(MAGENTA), joints = [];
  let parent = root, z = -.045;
  for (const long of [.15, .15, 0]) {
    const joint = new THREE.Group(); joint.position.z = z; z = -.15;
    const knuckle = new THREE.Mesh(new THREE.SphereGeometry(.016, 16, 12), pink); joint.add(knuckle);
    if (long) { const rod = new THREE.Mesh(upright(.01, .01, long), grey); rod.position.z = -long / 2; joint.add(rod); }
    else { const palm = new THREE.Mesh(box(.04, .04, .02), grey); palm.position.z = -.01; joint.add(palm); }
    parent.add(joint); joints.push(joint); parent = joint;
  }
  const fingers = [1, -1].map(() => { const f = new THREE.Mesh(box(.01, .024, .05), paint(INK)); f.position.z = -.05; parent.add(f); return f; });
  const cargo = new THREE.Mesh(box(.05, .05, .05), paint(ORANGE));
  const mark = new THREE.Mesh(new THREE.RingGeometry(.07, .08, 48), new THREE.MeshBasicMaterial({ color: MAGENTA })); mark.position.set(1, .5, .012);
  scene.add(root, cargo, mark);
  return (numbers, spin) => {
    root.position.fromArray(numbers, 0); root.quaternion.set(numbers[4], numbers[5], numbers[6], numbers[3]).normalize();
    joints.forEach((j, i) => { j.rotation.y = numbers[7 + i]; });
    fingers[0].position.x = .02 + numbers[10]; fingers[1].position.x = -.02 - numbers[11];
    cargo.position.fromArray(numbers, 12); cargo.quaternion.set(numbers[16], numbers[17], numbers[18], numbers[15]).normalize();
    fleet.time.value = spin; fleet.put(0, root.position, root.quaternion); fleet.done();
  };
}

function airplane() {
  const white = '#fbfbf2';
  const body = merge([
    [new THREE.CapsuleGeometry(.07, .8, 6, 18).rotateZ(Math.PI / 2), white, at(-.05, 0, 0)], [box(.2, 1.8, .018), white, at(.02, 0, .05)],
    [box(.205, .22, .02), MAGENTA, at(.02, .8, .05)], [box(.205, .22, .02), MAGENTA, at(.02, -.8, .05)], [box(.12, .56, .012), white, at(-.5, 0, .02)], [box(.13, .012, .2), MAGENTA, at(-.5, 0, .11)], [box(.18, .09, .05), INK, at(.2, 0, .06)],
  ]);
  const mesh = new THREE.Mesh(body, new THREE.MeshStandardMaterial({ vertexColors: true, roughness: .5 }));
  const prop = disc(.15, INK, .25); prop.rotation.y = Math.PI / 2; prop.position.x = .44; mesh.add(prop); return mesh;
}

// Shapes and places of examples/tilt_rotor.xml.
function tiltRotor() {
  const mesh = new THREE.Mesh(merge([
    [new THREE.CapsuleGeometry(.04, .45, 6, 18).rotateZ(Math.PI / 2), '#fbfbf2', at(-.075, 0, 0)], [box(.14, 1.1, .012), '#fbfbf2', at(0, 0, 0)], [box(.142, .12, .014), MAGENTA, at(0, .49, 0)], [box(.142, .12, .014), MAGENTA, at(0, -.49, 0)], [box(.014, .4, .014), INK, at(-.2, 0, 0)],
  ]), new THREE.MeshStandardMaterial({ vertexColors: true, roughness: .5 }));
  const arm = new THREE.Group(); arm.position.x = .2; arm.add(new THREE.Mesh(box(.024, .4, .024), paint(INK)));
  const rotors = [[arm, .2], [arm, -.2], [mesh, .2], [mesh, -.2]].map(([on, y], i) => {
    const r = new THREE.Group(); r.position.set(i < 2 ? 0 : -.2, y, .035); const hub = new THREE.Mesh(upright(.014, .018, .04), paint(MAGENTA)); hub.position.z = -.015;
    const blades = new THREE.Mesh(box(.29, .018, .004), paint(INK)); r.add(hub, blades, disc(.15, INK, .16)); r.blades = blades; on.add(r); return r;
  });
  mesh.add(arm); return { mesh, arm, rotors };
}

export async function tour(canvas, { labels, onView }) {
  const [race, formation, rope, failure, gust, courier, arm, tilt] = await Promise.all(
    ['race', 'formation', 'slung_load', 'motor_failure', 'wind', 'courier', 'arm', 'tilt_rotor'].map(load));
  const p = V(), q = new THREE.Quaternion(), a = V(), b = V();
  let time = 0, spin = 0, paused = still.matches, drag = 0, lift = 0, wide = true, zoom = 1, now, next, fade = 1, blend = 1;
  const pose = { look: V(), d: 2, e: .3, turn: 0 }, from = { look: V(), d: 2, e: .3, turn: 0 };
  const mix = { open: 0, current: 0, air: 0, force: 0 };
  const view = stage(canvas, {
    shift: (w, h) => w > 900 ? [.19, 0] : [0, -.2],
    resize: w => { wide = w > 900; zoom = wide ? 1 : 1.55; }, draw,
  });
  const { scene } = view; lights(scene);
  const world = {}; const add = (name, ...things) => { world[name] ??= new THREE.Group(); scene.add(world[name]); if (things.length) world[name].add(...things); return world[name]; };

  // Inside the drone
  const parts = inside(); add('inside', parts.group);
  const air = new Streaks(360, box(.0035, .0035, 1), '#8fcbe2', .75), sparks = new Streaks(48, new THREE.SphereGeometry(.0065, 10, 8), '#ffb27a');
  const pushes = QUAD.map(() => new Arrow('#ff5fb4')), weight = new Arrow(ORANGE); add('inside', air, sparks, weight, ...pushes);
  const ease = (key, goal, step) => { mix[key] += (goal - mix[key]) * (still.matches ? 1 : 1 - Math.exp(-step * 4)); };
  function drawInside(step, t, goal) {
    for (const key in mix) ease(key, goal[key] ?? 0, step);
    parts.pose(mix.open, spin * (7 - 6 * mix.open));
    air.visible = mix.air > .02; sparks.visible = mix.current > .02;
    if (air.visible) {
      air.seeds.forEach(([u, v, w], i) => {
        const [x, y] = QUAD[i % 4], row = WASH[Math.floor(((u + spin * .32) % 1) * (WASH.length - 1))];
        const r = .117 * Math.sqrt(v) * Math.min(1 / Math.sqrt(row[2]), 2.1), angle = w * 2 * Math.PI, edge = Math.min((.3 - row[1]) / .1, (row[1] + .55) / .2, 1);
        air.place(i, a.set(x + r * Math.cos(angle), y + r * Math.sin(angle), row[1] + .055), b.set(edge, edge, Math.max(.035 * row[2] * mix.air, .001)));
      }); air.done();
    }
    if (sparks.visible) {
      sparks.seeds.forEach((_, i) => {
        const k = ((i >> 2) / 12 + spin * .45) % 1, size = mix.current * Math.min(k * 8, (1 - k) * 8, 1);
        const end = parts.ends[i % 4]; a.set(0, 0, -.03 - .12 * mix.open);
        if (k < .25) a.lerp(b.set(end.x * .12, end.y * .12, .018), k * 4); else a.set(end.x * .12, end.y * .12, .018).lerp(b.copy(end).setZ(end.z + .004), (k - .25) / .75);
        sparks.place(i, a, b.setScalar(Math.max(size, .001)));
      }); sparks.done();
    }
    // Arrows are true to scale: 3.5 cm for each newton.
    pushes.forEach((arrow, i) => arrow.set(a.copy(parts.props[i].position), b.set(0, 0, 2.943 * .035 * mix.force)));
    weight.set(a.set(0, 0, -.03), b.set(0, 0, -11.772 * .035 * mix.force));
  }

  // The world with the chart
  const ground = chart(); scene.add(ground);
  const fleets = {}; const fleet = (name, count, rotors, radius, ...more) => (fleets[name] = new Fleet(add(name), count, rotors, radius, ...more));
  const all = (f, flight, t) => { for (let v = 0; v < f.count; v++) { flight.read(t, v, p, q); f.put(v, p, q); } f.time.value = spin; f.done(); };
  const GHOSTS = 26, EVERY = .12;
  fleet('strobe', GHOSTS, QUAD, .12); gates(add('strobe'));
  fleet('race', race.vehicles, QUAD, .12); gates(add('race')); const raceTrails = new Trails(add('race'), 5, 40);
  fleet('failure', 1, HEXA, .127); const failureTrail = new Trails(add('failure'), 1, 40);
  fleet('rope', 1, QUAD, .12);
  const ball = new THREE.Mesh(new THREE.SphereGeometry(.05, 24, 16), paint(ORANGE)), cord = new THREE.Mesh(new THREE.CylinderGeometry(.005, .005, 1, 6), new THREE.MeshBasicMaterial({ color: INK }));
  const goal = new THREE.Mesh(new THREE.RingGeometry(.1, .113, 40), new THREE.MeshBasicMaterial({ color: MAGENTA, side: THREE.DoubleSide })); goal.position.fromArray(rope.goal_mm.slice(0, 3)).multiplyScalar(1e-3); add('rope', ball, cord, goal);
  const putArm = armDrone(add('arm')), armNumbers = Array(arm.numbers);
  fleet('gust', 1, QUAD, .12); const blow = new Streaks(90, box(.006, .5, .006), '#ffffff', .8); add('gust', blow);
  const plane = airplane(); add('courier', plane); const planeTrail = new Trails(add('courier'), 1, 60);
  const middle = V(), low = V(0, 0, 1e9);
  for (let i = 0; i < 500; i++) { courier.read(i / 20, 0, p); middle.add(p); low.z = Math.min(low.z, p.z); }
  middle.multiplyScalar(1 / 500); middle.z = low.z - 11;
  const lower = { read(s, v, where, turn) { courier.read(s, v, where, turn); where.sub(middle); } };
  const tilter = tiltRotor(); tilter.mesh.position.z = 1.6; add('tilt', tilter.mesh); const past = new Streaks(110, box(1, .006, .006), '#ffffff', .8); add('tilt', past);
  const tiles = innerWidth > 900 ? 64 : 32; fleet('many', tiles * 32, QUAD, .12, '#ffffff', false);
  fleet('show', 32, QUAD, .12, '#8fcbe2', false); const lamps = new Streaks(32, new THREE.SphereGeometry(.05, 16, 12), '#ffffff'), halos = new Streaks(32, new THREE.SphereGeometry(.12, 16, 12), '#ffffff', .25); add('show', lamps, halos);
  const shine = new THREE.Color(); for (let i = 0; i < 32; i++) { shine.set([MAGENTA, ORANGE, '#8fcbe2', '#fbfbf2'][i % 4]); lamps.setColorAt(i, shine); halos.setColorAt(i, shine); }
  const raceFog = null, pinkFog = new THREE.Fog(MAGENTA, 22, 66);

  const follow = (flight, t, d, e, turn = time * .05) => { flight.read(t, 0, a); return { look: a, d, e, turn }; };
  const orbit = (x, y, z, d, e, turn = time * .05) => ({ look: a.set(x, y, z), d, e, turn });
  const VIEWS = {
    start: { world: 'inside', mood: 'ink', draw: (s, t) => { drawInside(s, t, {}); return orbit(0, 0, 0, 1.25, .42, -.9 + spin * .12); } },
    parts: { world: 'inside', mood: 'ink', draw: (s, t) => { drawInside(s, t, { open: 1 }); return orbit(0, 0, .03, 1.65, .3, -.9 + spin * .12); },
      labels: () => [['rotor', parts.props[0].position], ['motor', parts.motors[1].position], ['body', parts.shell.position], ['battery', parts.battery.position]] },
    current: { world: 'inside', mood: 'ink', draw: (s, t) => { drawInside(s, t, { open: .55, current: 1 }); return orbit(0, 0, 0, 1.35, .62, -.9 + spin * .12); },
      labels: () => [['16.72 V, 7.10 A', parts.battery.position], ['4,868 rpm', parts.props[0].position]] },
    air: { world: 'inside', mood: 'ink', draw: (s, t) => { drawInside(s, t, { air: 1 }); return orbit(0, 0, -.08, 1.6, .2, -.9 + spin * .12); } },
    forces: { world: 'inside', mood: 'ink', draw: (s, t) => { drawInside(s, t, { force: 1 }); return orbit(0, 0, -.1, 1.55, .16, -.9 + spin * .12); },
      labels: () => [['2.94 N', b.copy(parts.props[0].position).setZ(.19).clone()], ['11.77 N', V(0, 0, -.46)]] },
    time: { world: 'strobe', chart: true, loop: 11, draw(s, t) {
      const head = Math.floor((t + 3.2) / EVERY), f = fleets.strobe;
      for (let i = 0; i < GHOSTS; i++) { race.read((head - i) * EVERY, 0, p, q); f.put(i, p, q); } f.time.value = spin; f.done();
      return orbit(0, 0, 1.2, 10.5, .5, .5 + time * .05);
    } },
    many: { world: 'many', mood: 'pink', fog: pinkFog, draw(s, t) {
      const f = fleets.many;
      for (let n = 0; n < tiles; n++) {
        const length = formation.seconds - 3, when = Math.abs((t * .6 + n * 1.37) % (2 * length) - length) + 3, x = (Math.floor(n / 4) - tiles / 8 + .5) * 7, y = (n % 4 - 1.5) * 12;
        for (let v = 0; v < 32; v++) { formation.read(when, v, p, q); p.x += x; p.y += y; f.put(n * 32 + v, p, q); }
      }
      f.time.value = spin; f.done(); return orbit(-18 + tiles * .1, 0, 0, 17, .5, 3.5 + Math.sin(time * .08) * .3);
    } },
    race: { world: 'race', chart: true, loop: race.seconds, draw(s, t) { all(fleets.race, race, t); return orbit(0, 0, 1.1, 10.5, .36, 2.2 + time * .06); },
      after: t => raceTrails.draw(race, t, [0, 1, 2, 3, 4], .9, .03, view.camera.position) },
    rope: { world: 'rope', chart: true, loop: rope.seconds, draw(s, t) {
      all(fleets.rope, rope, t); rope.read(t, 0, p);
      const at = Math.min(t * rope.hertz, rope.steps - 1.001), i = Math.floor(at), k = at - i, n = rope.vehicles * 3, L = rope.load_mm;
      ball.position.fromArray([0, 1, 2].map(c => (L[i * n + c] * (1 - k) + L[(i + 1) * n + c] * k) / 1e3));
      cord.position.addVectors(ball.position, p).multiplyScalar(.5); cord.scale.y = ball.position.distanceTo(p); cord.quaternion.setFromUnitVectors(b.set(0, 1, 0), a.subVectors(p, ball.position).normalize());
      goal.quaternion.copy(view.camera.quaternion); return orbit(0, 0, 1.25, 4, .16, -.6 + time * .05);
    } },
    arm: { world: 'arm', chart: true, loop: (arm.steps - 1) / arm.hertz, draw(s, t) {
      const at = Math.min(t * arm.hertz, arm.steps - 1.001), i = Math.floor(at), k = at - i, n = arm.numbers, P = arm.positions_1e4;
      for (let c = 0; c < n; c++) armNumbers[c] = (P[i * n + c] * (1 - k) + P[(i + 1) * n + c] * k) / 1e4;
      putArm(armNumbers, spin); return orbit(.5, .25, .36, 2.7, .26, -2.1 + Math.sin(time * .1) * .3);
    } },
    failure: { world: 'failure', chart: true, loop: failure.seconds, draw(s, t) { all(fleets.failure, failure, t); return orbit(0, 0, 1.45, 3.1, .34); },
      after: t => failureTrail.draw(failure, t, [0], 1, .014, view.camera.position) },
    gust: { world: 'gust', chart: true, loop: gust.seconds, draw(s, t) {
      all(fleets.gust, gust, t); blow.visible = t > 2 && t < 6;
      blow.seeds.forEach(([u, v, w], i) => blow.place(i, a.set((v - .5) * 3.4, ((u * 7 + t * 9) % 7) - 3.5, .15 + w * 1.9), ONE)); blow.done();
      return orbit(0, 0, .95, 2.9, .2, -.5 + Math.sin(time * .1) * .3);
    }, labels: t => [[t > 2 && t < 6 ? 'gust: 9 m/s' : 'calm', V(0, 0, 1.25)]] },
    courier: { world: 'courier', chart: true, loop: courier.seconds, draw(s, t) { lower.read(t, 0, plane.position, plane.quaternion); return follow(lower, t, 5.2, .3, 2.4 + time * .09); },
      after: t => planeTrail.draw(lower, t, [0], 3, .016, view.camera.position) },
    tilt: { world: 'tilt', chart: true, draw(s, t) {
      const speed = 10 - 10 * Math.cos(t * .28), at = Math.min(speed * 2, 39.999), i = Math.floor(at), k = at - i, row = tilt.rows[i].map((n, c) => n * (1 - k) + tilt.rows[i + 1][c] * k);
      tilter.mesh.rotation.y = -row[2]; tilter.arm.rotation.y = row[3]; tilter.row = row;
      tilter.rotors.forEach((r, n) => { if (!paused) r.blades.rotation.z += s * 9 * Math.sqrt(Math.max(row[4 + n], 0)) * (n % 3 ? 1 : -1); });
      tilter.way = (tilter.way ?? 0) + (paused ? 0 : s * speed); past.visible = speed > .6;
      past.seeds.forEach(([u, v, w], n) => past.place(n, a.set(4 - ((u * 8 + tilter.way) % 8), (v - .5) * 4, .5 + w * 2.3), b.set(speed * .035, 1, 1))); past.done();
      return orbit(0, 0, 1.6, 2.3, .4, -.75 + Math.sin(time * .1) * .25);
    }, labels: () => [[`${tilter.row[0].toFixed(0)} m/s, ${tilter.row[1].toFixed(0)} W`, V(0, 0, 1.95)]] },
    show: { world: 'show', mood: 'ink', draw(s, t) {
      const length = formation.seconds, when = Math.min(Math.abs((t % (2 * length + 4)) - length - 2), length); all(fleets.show, formation, length - when); b.set(0, 0, 0);
      for (let v = 0; v < 32; v++) { formation.read(length - when, v, p); b.add(p); p.z -= .07; lamps.place(v, p, ONE); halos.place(v, p, ONE); } lamps.done(); halos.done();
      b.multiplyScalar(1 / 32); return orbit(b.x, b.y, b.z, 8.5, .22, .4 + time * .08);
    } },
  };

  function enter(name) {
    const old = now && VIEWS[now].world; now = name; next = null; const set = VIEWS[name];
    if (old === set.world) { from.look.copy(pose.look); from.d = pose.d; from.e = pose.e; from.turn = pose.turn; blend = 0; } else { time = still.matches ? 3 : 0; blend = 1; }
    for (const key in world) world[key].visible = key === set.world;
    ground.visible = !!set.chart; scene.fog = set.fog ?? raceFog;
  }
  function draw(step, camera) {
    if (next) {
      if (!now || VIEWS[next].world === VIEWS[now].world || still.matches) enter(next);
      else { fade -= step * 4; if (fade <= 0) { fade = 0; enter(next); } }
    } else if (fade < 1) fade = Math.min(fade + step * 3, 1);
    if (still.matches) fade = 1;
    canvas.style.opacity = labels.style.opacity = fade;
    if (!now) return;
    const set = VIEWS[now]; if (!paused) { time += step; spin += step; }
    const t = set.loop ? time % set.loop : time, goal = set.draw(step, t);
    blend = still.matches ? 1 : Math.min(blend + step * .8, 1); const k = blend * blend * (3 - 2 * blend);
    pose.look.lerpVectors(from.look, goal.look, k); for (const key of ['d', 'e', 'turn']) pose[key] = from[key] + (goal[key] - from[key]) * k;
    const d = pose.d * zoom, e = Math.min(Math.max(pose.e + lift, .05), 1.4), turn = pose.turn + drag;
    camera.position.set(Math.cos(turn) * Math.cos(e) * d, Math.sin(turn) * Math.cos(e) * d, Math.sin(e) * d).add(pose.look);
    if (set.chart) camera.position.z = Math.max(camera.position.z, .2);
    camera.lookAt(pose.look); camera.updateMatrixWorld(); camera.updateProjectionMatrix(); set.after?.(t);
    const words = set.labels?.(t) ?? [];
    while (labels.children.length < words.length) labels.append(document.createElement('span'));
    [...labels.children].forEach((tag, i) => {
      tag.hidden = !words[i]; if (!words[i]) return;
      a.copy(words[i][1]).project(camera); if (tag.textContent !== words[i][0]) tag.textContent = words[i][0];
      tag.style.transform = `translate(${((a.x + 1) / 2 * canvas.clientWidth).toFixed(1)}px,${((1 - a.y) / 2 * canvas.clientHeight).toFixed(1)}px)`;
    });
  }

  let hold = null;
  canvas.addEventListener('pointerdown', e => { hold = [e.clientX, e.clientY]; canvas.setPointerCapture(e.pointerId); });
  canvas.addEventListener('pointermove', e => { if (!hold) return; drag -= (e.clientX - hold[0]) * .006; lift += (e.clientY - hold[1]) * .004; hold = [e.clientX, e.clientY]; });
  for (const end of ['pointerup', 'pointercancel']) canvas.addEventListener(end, () => { hold = null; });
  const go = name => { if (name === (next ?? now)) return; next = name; lift = 0; onView(name, VIEWS[name].mood ?? 'sky'); };
  return { go, start: view.start, pause(on) { paused = on; }, get paused() { return paused; } };
}
