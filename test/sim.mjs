// Simulation tests. Except for the last part, they use only the portable API, so
// that another backend can run them too.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { countCrossings } from "./crossings.mjs";
import { load } from "../web/wasm.js";
import { wasmBackend } from "../web/wasm-backend.js";

const bytes = await readFile(new URL("../web/main.wasm", import.meta.url));
const backend = await wasmBackend(bytes);

// A size x size grid of vertices, one metre wide, lying flat at the given height.
function grid(size, height) {
  const positions = [], triangles = [];
  for (let z = 0; z < size; z++) {
    for (let x = 0; x < size; x++) {
      positions.push(x / (size - 1), height, z / (size - 1));
      if (x && z) {
        const d = z * size + x, c = d - 1, b = d - size, a = b - 1;
        triangles.push(a, c, b, b, c, d);
      }
    }
  }
  return { positions, triangles };
}
const makeScene = (changes = {}) => ({
  version: 1, fps: 30, frameCount: 31, cloth: grid(5, 2),
  solver: { type: "xpbd", damping: 0 }, ...changes,
});
const heights = ({ meshes: [{ frames }], frameCount }, vertex = 0) => {
  const stride = frames.length / frameCount;
  return Array.from({ length: frameCount }, (_, f) => frames[f * stride + 3 * vertex + 1]);
};

// Free fall: within 2 cm of the exact 4.9 m after one second, and closer with more
// substeps.
const fallError = async (substeps) => {
  const scene = makeScene({ solver: { type: "xpbd", damping: 0, substeps } });
  return Math.max(...heights(await backend.simulate(scene))
    .map((y, f) => Math.abs(y - (2 - 4.9 * (f / 30) ** 2))));
};
const errors = [];
for (const substeps of [4, 10, 20, 100]) errors.push(await fallError(substeps));
assert(errors[1] < 0.02, `free fall error ${errors[1]}`);
assert(errors.every((e, i) => i === 0 || e < errors[i - 1]), `errors ${errors}`);
assert(errors[3] < 0.003, `rounding errors add up: ${errors[3]}`);

// Gravity can point anywhere.
{
  const { meshes: [{ frames }] } = await backend.simulate(
    makeScene({ gravity: [3, 0, -2], solver: { type: "xpbd", damping: 0, substeps: 20 } }));
  const [x, y, z] = frames.slice(-75);
  assert(Math.abs(x - 1.5) < 0.01 && y === 2 && Math.abs(z + 1) < 0.01, `${[x, y, z]}`);
}

// Damping slows the fall; even a huge value never reverses it.
{
  const free = heights(await backend.simulate(makeScene())).at(-1);
  const damped = heights(await backend.simulate(makeScene({ solver: { type: "xpbd" } }))).at(-1);
  assert(damped > free && damped < 2);
  const huge = heights(await backend.simulate(makeScene({ solver: { type: "xpbd", damping: 1e6 } })));
  assert(huge.every((y, f) => f === 0 || y <= huge[f - 1]));
}

// Pinned vertices don't move at all; the others do.
{
  const scene = makeScene({ cloth: { ...grid(5, 2), pinned: [0, 4] } });
  const recording = await backend.simulate(scene);
  for (const vertex of [0, 4]) assert(heights(recording, vertex).every((y) => y === 2));
  assert(heights(recording, 1).at(-1) < -2);

  // The recording: one starting frame, then one per step. Same scene, same result.
  const { version, fps, frameCount, meshes: [cloth] } = recording;
  assert.deepEqual([version, fps, frameCount, cloth.name], [1, 30, 31, "cloth"]);
  assert.deepEqual(cloth.frames.slice(0, 75), Float32Array.from(scene.cloth.positions));
  assert.deepEqual(cloth.triangles, Uint32Array.from(scene.cloth.triangles));
  assert.deepEqual(await backend.simulate(structuredClone(scene)), recording);
  assert.deepEqual(await Promise.all([backend.simulate(scene), backend.simulate(scene)]),
    [recording, recording]);
}

// Every constraint: pinned vertices stay put, even inside a body, and results are
// finite and repeatable.
for (const { type } of backend.describe().constraints) {
  const scene = makeScene({ cloth: { ...grid(5, 2), pinned: [0, 4] }, constraints: [{ type }],
    colliders: [{ type: "sphere", x: 0.1, y: 1.9, radius: 0.16 }] });
  const recording = await backend.simulate(scene); // throws if not finite
  for (const vertex of [0, 4]) {
    for (let f = 0; f < 31; f++) {
      assert.deepEqual(recording.meshes[0].frames.slice(f * 75 + vertex * 3).slice(0, 3),
        Float32Array.from(scene.cloth.positions.slice(vertex * 3).slice(0, 3)), type);
    }
  }
  assert.deepEqual(await backend.simulate(scene), recording, type);
}

// Stretch: a hanging cloth keeps its edge lengths within a few percent, at all times.
const distance = (p, a, b) => Math.hypot(...[0, 1, 2].map((k) => p[3 * a + k] - p[3 * b + k]));
let worstStretch = 0;
{
  const size = 21, cloth = { ...grid(size, 2), pinned: [0, size - 1] };
  const { frameCount, meshes: [{ frames, triangles }] } = await backend.simulate(
    makeScene({ frameCount: 91, cloth, solver: { type: "xpbd" }, constraints: [{ type: "stretch-xpbd" }] }));
  const stride = 3 * size * size;
  for (let f = 0; f < frameCount; f++) {
    const now = frames.subarray(f * stride, (f + 1) * stride);
    triangles.forEach((a, i) => {
      const b = triangles[i % 3 === 2 ? i - 2 : i + 1];
      const stretch = distance(now, a, b) / distance(cloth.positions, a, b) - 1;
      worstStretch = Math.max(worstStretch, Math.abs(stretch));
    });
  }
  assert(worstStretch < 0.04, `stretch ${worstStretch}`);
  assert(heights({ frameCount, meshes: [{ frames }] }, size * size - 1).at(-1) < 1.2, "the cloth must hang");
}

// Long-range attachments: with few substeps, a finer hanging cloth stretches far less,
// and at the end of every frame no vertex is further from a pin than the shortest path
// along the cloth times the allowance.
let longRange;
{
  const size = 51, cloth = { ...grid(size, 2), pinned: [0, size - 1] }, n = size * size;
  const run = async (more) => {
    const { meshes: [{ frames, triangles }] } = await backend.simulate(makeScene({
      frameCount: 61, cloth, solver: { type: "xpbd", substeps: 4, iterations: 10 },
      constraints: [{ type: "stretch-xpbd" }, ...more] }));
    let worst = 0;
    for (let f = 1; f < 61; f++) {
      const now = frames.subarray(3 * n * f, 3 * n * (f + 1));
      triangles.forEach((a, i) => {
        const b = triangles[i % 3 === 2 ? i - 2 : i + 1];
        worst = Math.max(worst, distance(now, a, b) / distance(cloth.positions, a, b) - 1);
      });
    }
    return { frames, worst };
  };
  // Shortest paths along the edges, from one vertex to all others (Dijkstra, without a heap).
  const paths = (from) => {
    const neighbours = Array.from({ length: n }, () => []);
    cloth.triangles.forEach((a, i) => {
      const b = cloth.triangles[i % 3 === 2 ? i - 2 : i + 1];
      neighbours[a].push(b);
      neighbours[b].push(a);
    });
    const d = new Array(n).fill(Infinity), done = new Array(n).fill(false);
    d[from] = 0;
    for (let k = 0; k < n; k++) {
      let v = -1;
      for (let i = 0; i < n; i++) if (!done[i] && (v < 0 || d[i] < d[v])) v = i;
      done[v] = true;
      for (const w of neighbours[v]) d[w] = Math.min(d[w], d[v] + distance(cloth.positions, v, w));
    }
    return d;
  };
  const without = await run([]), stretch = 1.2;
  const { frames, worst } = await run([{ type: "long-range", stretch }]);
  assert(without.worst > 2, `without: ${without.worst}`);
  assert(worst < 0.5, `with: ${worst}`);
  let past = 0;
  for (const pin of cloth.pinned) {
    const limits = paths(pin);
    for (let f = 1; f < 61; f++) {
      const now = frames.subarray(3 * n * f, 3 * n * (f + 1));
      for (let v = 0; v < n; v++) {
        if (v !== pin) past = Math.max(past, distance(now, pin, v) / (limits[v] * stretch) - 1);
      }
    }
  }
  assert(past < 1e-5, `a vertex ended a frame ${past * 100}% past its limit`);
  longRange = [without.worst, worst];
}

// Compliance: a 1 kg vertex hanging from two pins stretches each edge by
// compliance x force, whatever the number of iterations.
for (const iterations of [1, 10]) {
  const cloth = { positions: [-0.3, 0, 0, 0.3, 0, 0, 0, -0.4, 0], triangles: [0, 1, 2], pinned: [0, 1] };
  const { meshes: [{ frames }] } = await backend.simulate(makeScene({
    frameCount: 301, cloth, solver: { type: "xpbd", damping: 5, iterations },
    constraints: [{ type: "stretch-xpbd", compliance: 0.01 }],
  }));
  const height = -frames.at(-2), length = Math.hypot(0.3, height);
  const expected = 0.01 * (9.8 / 2) * (length / height);
  assert(Math.abs(length - 0.5 - expected) < 0.001, `stretched ${length - 0.5}, expected ${expected}`);
}

// Shared edges count once: listing every triangle twice changes nothing.
{
  const cloth = { ...grid(5, 2), pinned: [0, 4] };
  const run = (triangles) => backend.simulate(makeScene({
    cloth: { ...cloth, triangles }, constraints: [{ type: "stretch-xpbd", compliance: 0.001 }] }));
  const twice = await run([...cloth.triangles, ...cloth.triangles]);
  assert.deepEqual(twice.meshes[0].frames, (await run(cloth.triangles)).meshes[0].frames);
}

// Bending: cloth at rest doesn't move, whether it starts flat or folded.
const bend = { type: "bend-xpbd" }, stretch = { type: "stretch-xpbd" };
{
  const folded = grid(5, 2);
  folded.positions.forEach((v, i) => { if (i % 3 === 1) folded.positions[i] += Math.abs(folded.positions[i - 1] - 0.5); });
  for (const cloth of [grid(5, 2), folded]) {
    const { meshes: [{ frames }] } = await backend.simulate(makeScene({
      gravity: [0, 0, 0], cloth, constraints: [{ ...bend, compliance: 0 }, stretch] }));
    frames.slice(-75).forEach((v, i) => assert(Math.abs(v - cloth.positions[i]) < 1e-5, "must not move"));
  }
}

// A hinge of two triangles, with one of them pinned. Gravity turns the other one, a 1 kg
// vertex 0.5 m from the hinge, by compliance x torque. `from` is its starting angle
// below the horizontal, so it also tests rest angles on both sides and above 90 degrees. Uses few substeps,
// because rounding adds up to 0.4 degrees of error with the default 50.
let hingeError = 0;
for (const [compliance, from] of [[0.02, 0], [0.1, 0], [0.3, 0], [0.1, 0.8], [0.1, -0.8], [0.1, -2]]) {
  for (const iterations of [1, 5]) {
    const cloth = {
      positions: [0, 0, -0.2, 0, 0, 0.2, -0.5, 0, 0, 0.5 * Math.cos(from), -0.5 * Math.sin(from), 0],
      triangles: [0, 1, 2, 1, 0, 3], pinned: [0, 1, 2],
    };
    const { meshes: [{ frames }] } = await backend.simulate(makeScene({
      frameCount: 301, cloth, solver: { type: "xpbd", damping: 2, iterations, substeps: 10 },
      constraints: [{ ...bend, compliance }, stretch] }));
    const angle = Math.atan2(-frames.at(-2), frames.at(-3));
    const error = Math.abs(angle - from - compliance * 9.8 * 0.5 * Math.cos(angle));
    hingeError = Math.max(hingeError, error);
    assert(error < 0.001, `compliance ${compliance} from ${from}: turned ${angle - from}, off by ${error}`);
  }
}

// The same with only one end of the hinge free, and the other two vertices closer to that
// end. Lowering it by y changes the angle by y x slope, so it sags by compliance x force /
// slope^2.
{
  const { meshes: [{ frames }] } = await backend.simulate(makeScene({
    frameCount: 21, solver: { type: "xpbd", damping: 2, substeps: 10 },
    cloth: { positions: [0, 0, 0, 0, 0, 0.4, -0.5, 0, 0.1, 0.5, 0, 0.1], triangles: [0, 1, 2, 1, 0, 3], pinned: [1, 2, 3] },
    constraints: [{ ...bend, compliance: 0.001 }] }));
  // It also drifts slowly towards the middle, where a wrong slope wouldn't show, so
  // stop early and use where it ended up.
  const slope = 0.3 / (0.4 - frames.at(-10)) * (1 / 0.5 + 1 / 0.5), sag = -frames.at(-11);
  assert(Math.abs(sag / (0.001 * 9.8 / slope ** 2) - 1) < 0.01, `sagged ${sag}`);
}

// Self-collision: balls dropped between pinned ones never overlap. Checks every pair, so
// it would notice any that the neighbour search misses.
{
  const thickness = 0.1, positions = [], pinned = [];
  for (let i = 0; i < 400; i++) {
    const [x, y, z] = [i % 8, Math.floor(i / 64), Math.floor(i / 8) % 8];
    const free = y > 0;
    if (!free) pinned.push(i);
    positions.push(0.13 * x + (free ? 0.03 * Math.sin(i * 7) : 0) - 0.5, 0.13 * y,
      0.13 * z + (free ? 0.03 * Math.cos(i * 5) : 0) - 0.5);
  }
  const run = async (constraints) => {
    const { meshes: [{ frames }] } = await backend.simulate(makeScene({
      cloth: { positions, triangles: [], pinned }, solver: { type: "xpbd" }, constraints }));
    let overlap = 0;
    for (let f = 1; f < 31; f++) {
      const now = frames.subarray(f * positions.length, (f + 1) * positions.length);
      for (let a = 0; a < 400; a++) {
        for (let b = 0; b < a; b++) {
          if (distance(positions, a, b) > thickness * 1.02) overlap = Math.max(overlap, 1 - distance(now, a, b) / thickness);
        }
      }
    }
    return overlap;
  };
  assert(await run([]) > 0.5, "the balls must meet");
  const overlap = await run([{ type: "self-collision", thickness }]);
  assert(overlap < 0.03, `overlap ${overlap}`);
}
// A ball rests on a pinned one at the right height, but ignores one it started close to.
{
  const run = async (y, gravity) => {
    const { meshes: [{ frames }] } = await backend.simulate(makeScene({
      frameCount: 61, gravity: [0, gravity, 0], cloth: { positions: [0, 0, 0, 0, y, 0], triangles: [], pinned: [0] },
      constraints: [{ type: "self-collision", thickness: 0.1 }] }));
    return frames.at(-2);
  };
  assert(Math.abs(await run(0.3, -9.8) - 0.1) < 1e-4);
  assert.equal(await run(0.05, 0), Math.fround(0.05));
}

// Draped cloth: it cuts through itself without self-collision and not with it, and even
// stiff fabric comes to rest.
const drape = async (compliance, more) => {
  const size = 41, cloth = grid(size, 2), warnings = [];
  const { meshes: [{ frames, triangles }] } = await backend.simulate(makeScene({
    frameCount: 121, cloth, solver: { type: "xpbd" },
    colliders: [{ type: "sphere", x: 0.5, y: 1.5, z: 0.5, radius: 0.25 }],
    constraints: [{ ...bend, compliance }, stretch, ...more, { type: "body-contact" }],
  }), { onWarning: (w) => warnings.push(w) });
  // Self-collision keeps this cloth untangled, so untangling never has to act.
  assert.deepEqual(warnings, []);
  const stride = 3 * size * size, at = (f) => frames.subarray(f * stride, (f + 1) * stride);
  const end = at(120), before = at(119);
  let crossings = 0, speed = 0;
  for (let f = 10; f <= 120; f += 10) crossings += countCrossings(at(f), triangles);
  for (let i = 0; i < end.length; i += 3) {
    speed = Math.max(speed, 30 * Math.hypot(end[i] - before[i], end[i + 1] - before[i + 1], end[i + 2] - before[i + 2]));
  }
  return { crossings, speed };
};
const crossed = (await drape(10, [])).crossings;
assert(crossed > 50, "this test needs cloth that meets itself");
for (const compliance of [0.01, 0.3, 10]) {
  const { crossings, speed } = await drape(compliance, [{ type: "self-collision" }]);
  assert.equal(crossings, 0, `compliance ${compliance}`);
  assert(speed < 0.5, `compliance ${compliance}: still moving at ${speed} m/s`);
}

// Untangling: a bump that pokes through a sheet is pushed back out in the first frame,
// with a warning that says how to turn it off. Without it, the bump stays through.
{
  const positions = [], triangles = [];
  const sheet = (size, width, bump) => {
    const first = positions.length / 3;
    for (let j = 0; j < size; j++) {
      for (let i = 0; i < size; i++) {
        const u = width * (i / (size - 1) - 0.5), v = width * (j / (size - 1) - 0.5);
        positions.push(u + 0.013, bump * (1 - 12 * (u * u + v * v) / width ** 2), v + 0.007);
        if (i && j) {
          const d = first + j * size + i, c = d - 1, b = d - size, a = b - 1;
          triangles.push(a, c, b, b, c, d);
        }
      }
    }
  };
  sheet(21, 0.4, 0);
  sheet(11, 0.1, 0.004);
  const run = async (untangle) => {
    const warnings = [];
    const { meshes: [{ frames }] } = await backend.simulate(makeScene({
      frameCount: 2, gravity: [0, 0, 0], cloth: { positions, triangles }, solver: { type: "xpbd" },
      constraints: [stretch, { type: "self-collision", untangle }],
    }), { onWarning: (w) => warnings.push(w) });
    return { crossings: countCrossings(frames.subarray(positions.length), triangles), warnings };
  };
  assert(countCrossings(positions, triangles) > 20, "this test needs a bump through the sheet");
  const off = await run(0), on = await run(1);
  assert(off.crossings > 20 && off.warnings.length === 0, `untangle 0: ${off.crossings}`);
  assert.equal(on.crossings, 0);
  assert.equal(on.warnings.length, 1);
  assert.match(on.warnings[0], /frame 1: self-collision found \d+ places.*untangle: 0/);
}

// FEM strain and isometric bending: cloth at rest doesn't move.
{
  const cloth = grid(5, 2);
  for (const constraints of [[{ type: "stretch-fem" }], [{ type: "bend-isometric", compliance: 0 }]]) {
    const { meshes: [{ frames }] } = await backend.simulate(makeScene({ gravity: [0, 0, 0], cloth, constraints }));
    assert.deepEqual(frames.slice(-75), Float32Array.from(cloth.positions), constraints[0].type);
  }
}

// FEM strain: a hanging cloth stretches less than with stretch-xpbd, and a soft one
// stretches as much whatever the number of iterations.
let femStretch;
{
  const size = 21, cloth = { ...grid(size, 2), pinned: [0, size - 1] };
  const worst = async (strain, iterations = 2) => {
    const { meshes: [{ frames, triangles }] } = await backend.simulate(makeScene({
      frameCount: 91, cloth, solver: { type: "xpbd", iterations }, constraints: [bend, strain] }));
    let w = 0;
    for (let f = 1; f < 91; f++) {
      const now = frames.subarray(f * 3 * size * size, (f + 1) * 3 * size * size);
      triangles.forEach((a, i) => {
        const b = triangles[i % 3 === 2 ? i - 2 : i + 1];
        w = Math.max(w, distance(now, a, b) / distance(cloth.positions, a, b) - 1);
      });
    }
    return w;
  };
  femStretch = [await worst(stretch), await worst({ type: "stretch-fem" })];
  assert(femStretch[1] < femStretch[0] && femStretch[1] < 0.02, `${femStretch}`);
  const soft = { type: "stretch-fem", compliance: 1e-4 };
  const [one, eight] = [await worst(soft, 1), await worst(soft, 8)];
  assert(one > 0.5 && Math.abs(one / eight - 1) < 0.02, `soft: ${one}, ${eight}`);
}

// Isometric bending: the hinge above, starting flat, turns by atan(compliance x area /
// (3 x edge^2) x torque).
let isometricError = 0;
for (const compliance of [0.05, 0.2, 0.7]) {
  const cloth = { positions: [0, 0, -0.2, 0, 0, 0.2, -0.5, 0, 0, 0.5, 0, 0],
    triangles: [0, 1, 2, 1, 0, 3], pinned: [0, 1, 2] };
  const { meshes: [{ frames }] } = await backend.simulate(makeScene({
    frameCount: 301, cloth, solver: { type: "xpbd", damping: 2, iterations: 1, substeps: 10 },
    constraints: [{ type: "bend-isometric", compliance }, stretch] }));
  const angle = Math.atan2(-frames.at(-2), frames.at(-3));
  const error = Math.abs(angle - Math.atan(compliance * 0.2 / (3 * 0.16) * 9.8 * 0.5));
  isometricError = Math.max(isometricError, error);
  assert(error < 0.001, `compliance ${compliance}: turned ${angle}, off by ${error}`);
}

// Impact zones: without self-collision, a draped cloth never cuts through itself, and
// where nothing meets it changes nothing.
let impactCrossed;
{
  const size = 31, cloth = grid(size, 2);
  const run = async (more) => {
    const warnings = [];
    const { meshes: [{ frames, triangles }] } = await backend.simulate(makeScene({
      frameCount: 61, cloth, solver: { type: "xpbd" },
      colliders: [{ type: "sphere", x: 0.5, y: 1.5, z: 0.5, radius: 0.25 }],
      constraints: [{ ...bend, compliance: 10 }, stretch, ...more, { type: "body-contact" }],
    }), { onWarning: (w) => warnings.push(w) });
    let crossings = 0;
    for (let f = 5; f <= 60; f += 5) crossings += countCrossings(frames.subarray(f * 3 * size * size, (f + 1) * 3 * size * size), triangles);
    return { crossings, warnings };
  };
  impactCrossed = (await run([])).crossings;
  assert(impactCrossed > 50, "this test needs cloth that meets itself");
  assert.deepEqual(await run([{ type: "impact-zones" }]), { crossings: 0, warnings: [] });
  const falling = makeScene({ cloth });
  assert.deepEqual(await backend.simulate({ ...falling, constraints: [{ type: "impact-zones" }] }),
    await backend.simulate(falling));
}

// Contact: a cloth dropped on spheres ends up resting on them, and no vertex is ever
// inside one. The two smaller spheres overlap.
let deepest = Infinity;
for (const spheres of [
  [{ x: 0.5, y: 1.5, z: 0.5, radius: 0.3 }],
  [{ x: 0.35, y: 1.6, z: 0.5, radius: 0.2 }, { x: 0.65, y: 1.55, z: 0.5, radius: 0.2 }],
]) {
  const { meshes: [{ frames }] } = await backend.simulate(makeScene({
    frameCount: 121, cloth: grid(31, 2), solver: { type: "xpbd" },
    colliders: spheres.map((s) => ({ type: "sphere", ...s })),
    constraints: [{ type: "stretch-xpbd" }, { type: "body-contact" }],
  }));
  for (let i = 0; i < frames.length; i += 3) {
    for (const { x, y, z, radius } of spheres) {
      deepest = Math.min(deepest, Math.hypot(frames[i] - x, frames[i + 1] - y, frames[i + 2] - z) - radius);
    }
  }
  const last = frames.slice(-31 * 31 * 3).filter((_, i) => i % 3 === 1);
  const top = Math.max(...last), highest = Math.max(...spheres.map((s) => s.y + s.radius));
  assert(Math.abs(top - highest) < 0.02, `the cloth's top is at ${top}`);
  assert(Math.min(...last) < highest - 0.3, "the cloth must drape");
}
assert(deepest > 0.0035, `deepest vertex is ${deepest} from the surface`);

// A single vertex on a sphere of radius 1, starting at an angle from the top.
const slide = async (degrees, friction, more = {}) => {
  const a = degrees * Math.PI / 180, r = 1.004;
  const { meshes: [{ frames }] } = await backend.simulate(makeScene({
    cloth: { positions: [r * Math.sin(a), r * Math.cos(a), 0], triangles: [] },
    colliders: [{ type: "sphere", radius: 1 }],
    constraints: [{ type: "body-contact", friction }], ...more,
  }));
  return frames;
};
// Friction 0.5 holds on slopes up to atan(0.5) = 26.6 degrees.
{
  const held = await slide(24, 0.5), slipped = await slide(29, 0.5);
  assert(Math.hypot(held.at(-3) - held[0], held.at(-2) - held[1]) < 0.002, "must not slide");
  assert(slipped.at(-2) < slipped[1] - 0.05, "must slide");
}
// Without friction, falling turns entirely into speed: v^2 = 2 g h.
{
  const fps = 200, frames = await slide(15, 0, {
    fps, frameCount: 141, solver: { type: "xpbd", damping: 0, substeps: 10 } });
  let f = 1;
  while (frames[3 * f + 1] > 0.8) f++;
  const speed = Math.hypot(...[0, 1].map((k) => frames[3 * (f + 1) + k] - frames[3 * (f - 1) + k])) * fps / 2;
  const expected = Math.sqrt(2 * 9.8 * (frames[1] - frames[3 * f + 1]));
  assert(Math.abs(speed / expected - 1) < 0.005, `speed ${speed}, expected ${expected}`);
}

// A fast vertex can't jump over a small sphere, even in one substep.
{
  const { meshes: [{ frames }] } = await backend.simulate(makeScene({
    gravity: [0, -2000, 0], cloth: { positions: [0, 2, 0], triangles: [] },
    solver: { type: "xpbd", substeps: 1 }, colliders: [{ type: "sphere", y: 1, radius: 0.05 }],
    constraints: [{ type: "body-contact" }],
  }));
  assert(Math.abs(frames.at(-2) - 1.054) < 1e-4, `ended at ${frames.at(-2)}`);
}

// A vertex that starts inside comes out gently instead of being thrown away.
{
  const { meshes: [{ frames }] } = await backend.simulate(makeScene({
    gravity: [0, 0, 0], cloth: { positions: [0, 0.97, 0], triangles: [] },
    colliders: [{ type: "sphere", radius: 1 }], constraints: [{ type: "body-contact" }],
  }));
  const end = frames.at(-2);
  assert(end > 1.0035 && end < 2.1, `ended at ${end}`);
}

// Progress and cancelling.
{
  const progress = [];
  await backend.simulate(makeScene({ frameCount: 3 }), { onProgress: (...p) => progress.push(p) });
  assert.deepEqual(progress, [[2, 3], [3, 3]]);
  const controller = new AbortController();
  let last = 0;
  await assert.rejects(backend.simulate(makeScene(), {
    signal: controller.signal,
    onProgress: (frame) => { last = frame; if (frame === 5) controller.abort(); },
  }), { name: "AbortError" });
  assert.equal(last, 5);
  // Cancelling from outside, as a button would.
  const outside = new AbortController();
  setTimeout(() => outside.abort(), 20);
  await assert.rejects(backend.simulate(makeScene({ frameCount: 1e5 }), { signal: outside.signal }),
    { name: "AbortError" });
}

// Mistakes are reported, and name the problem.
for (const [changes, message] of [
  [{ solver: { type: "magic" } }, /"magic".*supported: xpbd/],
  [{ solver: { type: "xpbd", substep: 4 } }, /unknown setting "substep"/],
  [{ solver: { type: "xpbd", substeps: 0 } }, /"substeps".*at least 1/],
  [{ solver: { type: "xpbd", substeps: 1.5 } }, /"substeps".*whole/],
  [{ solver: { type: "xpbd", damping: "a lot" } }, /"damping".*number/],
  [{ solver: undefined }, /solver must be an object/],
  [{ constraints: [{ type: "glue" }] }, /constraints\[0\].*"glue"/],
  [{ colliders: [{ type: "ghost" }] }, /colliders\[0\].*"ghost"/],
  [{ colliders: [{ type: "sphere", radius: -1 }] }, /"radius".*at least 0/],
  [{ constraints: [{ type: "long-range", stretch: 0.9 }] }, /"stretch".*at least 1/],
  [{ version: 2 }, /version/],
  [{ fps: 0 }, /fps/],
  [{ frameCount: 1.5 }, /frameCount/],
  [{ gravity: [0, 1] }, /gravity/],
  [{ wind: 3 }, /unknown setting "wind"/],
  [{ cloth: { positions: [0, 0], triangles: [] } }, /positions/],
  [{ cloth: { positions: [0, NaN, 0], triangles: [] } }, /only numbers/],
  [{ cloth: { positions: [0, 0, 0], triangles: [0, 0, 1] } }, /missing vertex/],
  [{ cloth: { positions: [0, 0, 0], triangles: [], pinned: [-1] } }, /pinned/],
]) {
  await assert.rejects(backend.simulate(makeScene(changes)), (e) =>
    e instanceof TypeError && message.test(e.message) || assert.fail(`${message}: ${e.message}`));
}
await assert.rejects(backend.simulate(makeScene({ fps: 1, gravity: [0, -1e38, 0] })), /unstable/);

assert.deepEqual(backend.describe().solvers[0].settings.substeps, { default: 50, min: 1, whole: true });

// Wasm only: sim_free releases everything, so memory stops growing.
{
  const { exports: x } = await load(bytes);
  const ptr = x.alloc(120000);
  new Uint8Array(x.memory.buffer, ptr, 120000).fill(0);
  const create = () => {
    const sim = x.sim_new(10000, ptr, ptr, 10000, ptr, 0, ptr, 1, 8);
    assert(sim && x.sim_add_collider(sim, 0, ptr, 0, 0, 0, 0));
    for (const type of [0, 1, 2, 3, 4, 5, 6, 7]) assert(x.sim_add_constraint(sim, type, ptr));
    return sim;
  };
  x.sim_free(create());
  // Adding more than announced fails instead of writing past the end.
  const small = x.sim_new(10, ptr, ptr, 0, ptr, 0, ptr, 1, 1);
  assert(x.sim_add_constraint(small, 0, ptr) && !x.sim_add_constraint(small, 0, ptr));
  assert(x.sim_add_collider(small, 0, ptr, 0, 0, 0, 0) && !x.sim_add_collider(small, 0, ptr, 0, 0, 0, 0));
  x.sim_free(small);
  const before = x.memory.buffer.byteLength;
  for (let i = 0; i < 100; i++) x.sim_free(create());
  assert.equal(x.memory.buffer.byteLength, before);
}
console.log(`free fall error after 1 s: ${errors.map((e) => (e * 100).toFixed(1)).join(", ")} cm ` +
  "with 4, 10, 20, 100 substeps");
console.log(`hanging cloth: worst stretch ${(worstStretch * 100).toFixed(1)} %`);
console.log(`long-range attachments: worst stretch ${longRange.map((w) => (w * 100).toFixed(0)).join(" -> ")} % ` +
  "for a 51x51 hanging cloth at 4 x 10");
console.log(`bending: angle within ${hingeError.toFixed(4)} rad of the exact one`);
console.log(`draped cloth: cuts through itself ${crossed} times without self-collision, 0 with it`);
console.log(`FEM strain: worst stretch of a hanging cloth ${femStretch.map((w) => (w * 100).toFixed(1)).join(" -> ")} %`);
console.log(`isometric bending: angle within ${isometricError.toFixed(5)} rad of the exact one`);
console.log(`impact zones: cloth without self-collision cuts through itself ${impactCrossed} times without them, 0 with them`);
console.log(`cloth on spheres: closest vertex ${(deepest * 1000).toFixed(2)} mm from the surface`);
console.log("sim ok");
