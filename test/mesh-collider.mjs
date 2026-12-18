// Tests of the mesh-bvh collider. The first part calls it directly and compares it with
// a search over every triangle that shares none of its methods.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { mergeVertices } from "../web/mesh.js";
import { load } from "../web/wasm.js";
import { wasmBackend } from "../web/wasm-backend.js";
import { countCrossings, countPokes } from "./crossings.mjs";
import { box, sphere, torus } from "./shapes.mjs";

const bytes = await readFile(new URL("../web/main.wasm", import.meta.url));
const add = (a, b, s = 1) => a.map((v, k) => v + b[k] * s);
const sub = (a, b) => add(a, b, -1);
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const length = (a) => Math.hypot(...a);
const cornersOf = ({ frames, triangles }) => Array.from({ length: triangles.length / 3 }, (_, t) =>
  [0, 1, 2].map((k) => Array.from(frames.subarray(3 * triangles[3 * t + k]).subarray(0, 3))));

// The same random numbers every time, from 0 to 1.
let seed = 1;
const random = () => (seed = seed * 48271 % 2147483647) / 2147483647;

/* ---- The reference ---- */

const segmentDistance = (p, a, b) => {
  const ab = sub(b, a), t = Math.min(1, Math.max(0, dot(sub(p, a), ab) / dot(ab, ab)));
  return length(sub(p, add(a, ab, t)));
};
function triangleDistance(p, [a, b, c]) {
  const n = cross(sub(b, a), sub(c, a));
  const above = [[a, b], [b, c], [c, a]].every(([s, e]) => dot(n, cross(sub(e, s), sub(p, s))) >= 0);
  return Math.min(above ? Math.abs(dot(sub(p, a), n)) / length(n) : Infinity,
    segmentDistance(p, a, b), segmentDistance(p, b, c), segmentDistance(p, c, a));
}
// The mesh covers the whole view from a point inside it, and none from outside.
function isInside(p, corners) {
  let total = 0;
  for (const triangle of corners) {
    const [a, b, c] = triangle.map((v) => sub(v, p)), [la, lb, lc] = [a, b, c].map(length);
    total += 2 * Math.atan2(dot(a, cross(b, c)), la * lb * lc + dot(a, b) * lc + dot(b, c) * la + dot(c, a) * lb);
  }
  return total > 2 * Math.PI;
}
// Where a path first goes into the mesh, from 0 to 1, by volumes of tetrahedra.
function firstEntry(from, to, corners) {
  let first = Infinity;
  const volume = (a, b, c, d) => dot(sub(b, a), cross(sub(c, a), sub(d, a)));
  for (const [a, b, c] of corners) {
    const start = volume(a, b, c, from), end = volume(a, b, c, to);
    if (!(start >= 0 && end < 0)) continue;
    if ([[a, b], [b, c], [c, a]].every(([s, e]) => volume(from, to, s, e) <= 0)) {
      first = Math.min(first, start / (start - end));
    }
  }
  return first;
}

/* ---- Direct calls, through the module's function table ---- */

const { exports: x } = await load(bytes);
let type = 0;
for (let i = 0; (type = x.sim_type(1, i)); i++) {
  const name = new Uint8Array(x.memory.buffer, new Uint32Array(x.memory.buffer, type)[0]);
  if (new TextDecoder().decode(name.subarray(0, name.indexOf(0))) === "mesh-bvh") break;
}
const [create, destroy, , , nearestFn, sweepFn] = Array.from(new Uint32Array(x.memory.buffer, type + 12, 6),
  (index) => index && x.__indirect_function_table.get(index));
function open(mesh) {
  const put = (array) => {
    const ptr = x.alloc(array.byteLength);
    new array.constructor(x.memory.buffer, ptr, array.length).set(array);
    return ptr;
  };
  const [positions, triangles] = [put(mesh.frames), put(mesh.triangles)];
  const description = put(Uint32Array.of(mesh.vertexCount, mesh.triangles.length / 3, positions, triangles));
  const self = create(description, 0);
  // The mesh must be copied, so overwrite it.
  new Uint8Array(x.memory.buffer, positions, mesh.frames.byteLength).fill(255);
  new Uint8Array(x.memory.buffer, triangles, mesh.triangles.byteLength).fill(255);
  const args = x.alloc(80), hitPtr = args + 32;
  const call = (fn, ...rest) => {
    if (!fn(...rest, hitPtr)) return null;
    const f = new Float32Array(x.memory.buffer, hitPtr, 10);
    return { point: [...f.subarray(0, 3)], normal: [...f.subarray(3, 6)], motion: [...f.subarray(6, 9)], distance: f[9] };
  };
  const vectors = (...v) => v.forEach((a, i) => new Float32Array(x.memory.buffer, args + 16 * i, 3).set(a));
  return {
    nearest: (p, radius) => (vectors(p), call(nearestFn, self, args, radius)),
    sweep: (from, to) => (vectors(from, to), call(sweepFn, self, args, args + 16)),
    close: () => (destroy(self), [positions, triangles, description, args].forEach((p) => x.free(p))),
  };
}

const spiky = sphere({ rings: 10, sides: 14, bump: (r, s) => 0.5 + 0.5 * ((r * 5 + (r % 10 ? s : 0) * 3) % 7) / 6 });
let compared = 0;
for (const [name, mesh] of Object.entries({
  sphere: sphere({ rings: 12, sides: 20 }), torus: torus({ rings: 24, sides: 12 }), spiky,
  box: box([-0.5, -0.2, -0.3], [0.5, 0.2, 0.3]), plate: box([-0.5, 0, -0.5], [0.5, 0.004, 0.5]),
})) {
  const corners = cornersOf(mesh), collider = open(mesh);
  const anywhere = () => [random(), random(), random()].map((v) => 1.6 * v - 0.8);
  // Half of the points are close to the surface, many of them by a side or a corner.
  const close = () => {
    const [a, b, c] = corners[Math.floor(random() * corners.length)], away = 10 ** (-1 - 3 * random());
    let [u, v] = [random(), random()];
    if (random() < 0.3) v = 0;
    if (random() < 0.3) u = 0;
    if (u + v > 1) [u, v] = [1 - u, 1 - v];
    return add(add(add(a, sub(b, a), u), sub(c, a), v), [random() - 0.5, random() - 0.5, random() - 0.5], away);
  };
  for (let i = 0; i < 3000; i++) {
    const p = Array.from(Float32Array.from(i % 2 ? anywhere() : close()));
    const expected = Math.min(...corners.map((t) => triangleDistance(p, t)));
    const radius = i % 3 ? 2 : 0.05, hit = collider.nearest(p, radius), where = `${name} ${p}`;
    if (Math.abs(expected - radius) < 1e-5) continue;
    assert.equal(hit !== null, expected < radius, where);
    if (!hit) continue;
    compared++;
    assert(Math.abs(Math.abs(hit.distance) - expected) < 1e-6, `${where}: ${hit.distance}, not ${expected}`);
    assert(Math.abs(length(hit.normal) - 1) < 1e-5 && hit.motion.every((v) => v === 0), where);
    assert(length(sub(sub(p, hit.point), hit.normal.map((v) => v * hit.distance))) < 1e-5 + 1e-6, where);
    if (expected > 2e-6) assert.equal(hit.distance < 0, isInside(p, corners), where);
  }
  for (let i = 0; i < 3000; i++) {
    const from = Array.from(Float32Array.from(i % 2 ? anywhere() : close()));
    const to = Array.from(Float32Array.from(i % 4 < 2 ? anywhere() : add(from, anywhere(), 0.02)));
    const expected = firstEntry(from, to, corners), hit = collider.sweep(from, to), where = `${name} ${from} to ${to}`;
    // Paths that only graze a side may go either way: check where they are unclear.
    if ((hit !== null) !== (expected <= 1) || (hit && Math.abs(hit.distance - expected * length(sub(to, from))) > 1e-5)) {
      const at = hit ? hit.point : add(from, sub(to, from), expected);
      const edge = Math.min(...corners.flatMap(([a, b, c]) => [[a, b], [b, c], [c, a]]).map(([a, b]) => segmentDistance(at, a, b)));
      const start = Math.min(...corners.map((t) => triangleDistance(from, t)));
      assert(edge < 1.5e-5 || start < 1e-6, `${where}: ${hit?.distance}, not ${expected}`);
      continue;
    }
    if (!hit) continue;
    compared++;
    assert(dot(hit.normal, sub(to, from)) < 0, where);
    // It may reach past a side by 1/100,000 of its length.
    assert(Math.min(...corners.map((t) => triangleDistance(hit.point, t))) < 1.5e-5, where);
  }
  // No path into the mesh slips between triangles, even exactly at a side or a corner.
  for (const [a, b, c] of corners) {
    const out = cross(sub(b, a), sub(c, a)), normal = out.map((v) => v / length(out) * 0.002);
    for (const target of [a, b, c, ...[0.5, 0.3].map((s) => add(a, sub(b, a), s))]) {
      const [from, to] = [add(target, normal), add(target, normal, -1)];
      if (!isInside(from, corners) && isInside(to, corners)) assert(collider.sweep(from, to), `${name} ${target}`);
    }
  }
  collider.close();
}

// A sharp corner is judged correctly even if one of its faces is cut into many slivers.
{
  const tip = [0, 1, 0], a = [0.3, 0, 0], b = [-0.3, 0, 0], back = [0, 0, -0.2], positions = [], triangles = [];
  const face = (...points) => points.forEach((q) => { triangles.push(positions.length / 3); positions.push(...q); });
  for (let i = 0; i < 30; i++) {
    const [from, to] = [i / 30, (i + 1) / 30].map((t) => add(b, sub(a, b), t));
    face(tip, from, to);
    face(back, to, from);
  }
  face(tip, a, back);
  face(tip, back, b);
  const needle = mergeVertices(positions, triangles), corners = cornersOf(needle), collider = open(needle);
  for (let i = 0; i < 2000; i++) {
    const p = Array.from(Float32Array.from(add(tip, [random() - 0.5, random() - 0.5, random() - 0.5], 0.1)));
    const { distance } = collider.nearest(p, 1);
    if (Math.abs(distance) > 1e-5) assert.equal(distance < 0, isInside(p, corners), `needle ${p}`);
  }
  collider.close();
}

// A mesh sphere gives nearly the same answers as an exact one.
{
  const mesh = sphere({ rings: 64, sides: 128 }), collider = open(mesh);
  for (let i = 0; i < 1000; i++) {
    const p = [random() - 0.5, random() - 0.5, random() - 0.5].map((v) => v * 2), r = length(p);
    if (r < 0.1) continue;
    const { distance, normal } = collider.nearest(p, 2);
    assert(Math.abs(distance - (r - 0.5)) < 0.001, `${distance}, not ${r - 0.5}`);
    assert(dot(normal, p) / r > 0.995);
  }
  collider.close();
}

// A single sheet has a front and a back, but there is nothing behind its rim.
{
  const sheet = mergeVertices([0, 0, 0, 1, 0, 0, 1, 0, 1, 0, 0, 1], [0, 2, 1, 0, 3, 2]), collider = open(sheet);
  assert.equal(collider.nearest([0.4, -0.02, 0.5], 0.1).distance, Math.fround(-0.02));
  assert(Math.abs(collider.nearest([0.5, -0.02, 0.5], 0.1).distance + 0.02) < 1e-6); // the shared side
  assert(collider.nearest([-0.01, 0.02, 0.5], 0.1).distance > 0);
  for (const p of [[-0.01, -0.02, 0.5], [-0.01, -0.02, -0.01]]) assert.equal(collider.nearest(p, 0.1), null);
  assert.equal(collider.sweep([0.4, -1, 0.5], [0.4, 1, 0.5]), null, "leaving doesn't count");
  collider.close();
}

// Equal triangles and a single one still make a valid tree, and nothing leaks.
{
  const one = mergeVertices([0, 0, 0, 0, 0, 1, 1, 0, 0], [0, 1, 2]);
  open({ ...one, triangles: Uint32Array.from({ length: 3000 }, (_, i) => i % 3) }).close();
  const big = sphere({ rings: 100, sides: 200 });
  open(big).close();
  const before = x.memory.buffer.byteLength;
  for (let i = 0; i < 50; i++) open(i % 2 ? big : one).close();
  assert.equal(x.memory.buffer.byteLength, before);
}

/* ---- In simulations ---- */

const backend = await wasmBackend(bytes);
assert.deepEqual(backend.describe().colliders.map((c) => [c.type, c.mesh]), [["sphere", false], ["mesh-bvh", true]]);
const run = async (body, cloth, more = {}) => (await backend.simulate({
  version: 1, fps: 30, frameCount: 61, cloth, solver: { type: "xpbd" },
  colliders: [body], constraints: [{ type: "body-contact" }], ...more,
})).meshes[0].frames;
const asBody = (mesh) => ({ type: "mesh-bvh", ...mesh });
const square = (size, width, height) => {
  const positions = [], triangles = [];
  for (let j = 0; j < size; j++) {
    for (let i = 0; i < size; i++) {
      positions.push(width * (i / (size - 1) - 0.5), height, width * (j / (size - 1) - 0.5));
      if (i && j) {
        const d = j * size + i, c = d - 1, b = d - size, a = b - 1;
        triangles.push(a, c, b, b, c, d);
      }
    }
  }
  return { positions, triangles };
};
const full = [{ type: "bend-xpbd" }, { type: "stretch-xpbd" }, { type: "self-collision" }, { type: "body-contact" }];

// Draping: swapping the exact sphere for a mesh changes only the scene, and the cloth
// comes to rest in about the same place. On every shape it stays outside.
const closest = {};
{
  const cloth = square(31, 1, 0.4), shape = { radius: 0.3, rings: 48, sides: 96 };
  const measure = async (body) => {
    const frames = await run(body, cloth, { frameCount: 121, constraints: full });
    const last = frames.slice(-cloth.positions.length), y = last.filter((_, i) => i % 3 === 1);
    assert.equal(countCrossings(last, cloth.triangles), 0);
    return { frames, top: Math.max(...y), low: Math.min(...y), mean: y.reduce((a, b) => a + b) / y.length };
  };
  const exact = await measure({ type: "sphere", radius: 0.3 }), mesh = await measure(asBody(sphere(shape)));
  for (const key of ["top", "low", "mean"]) {
    assert(Math.abs(exact[key] - mesh[key]) < 0.02, `${key}: ${mesh[key]} on the mesh, ${exact[key]} on the sphere`);
  }
  for (const [name, body] of Object.entries({
    sphere: sphere(shape), torus: torus(), box: box([-0.25, -0.2, -0.25], [0.25, 0.2, 0.25]),
  })) {
    const { frames } = name === "sphere" ? mesh : await measure(asBody(body)), collider = open(body);
    closest[name] = Infinity;
    for (let i = 0; i < frames.length; i += 3) {
      closest[name] = Math.min(closest[name], collider.nearest(frames.subarray(i, i + 3), 1)?.distance ?? Infinity);
    }
    collider.close();
    assert(closest[name] > 0.003 && closest[name] < 0.0045, `${name}: ${closest[name]}`);
  }
}

// Sharp edges and corners: on a coarse cloth, a turned box's edges come up between the
// cloth's vertices unless body-contact keeps them out, which it does by default.
let poked;
{
  const turned = box([-0.25, -0.2, -0.25], [0.25, 0.2, 0.25]), f = turned.frames;
  for (let i = 0; i < f.length; i += 3) {
    let [x, y, z] = f.subarray(i, i + 3);
    [x, z] = [x * Math.cos(0.4) - z * Math.sin(0.4), x * Math.sin(0.4) + z * Math.cos(0.4)];
    [y, z] = [y * Math.cos(0.5) - z * Math.sin(0.5), y * Math.sin(0.5) + z * Math.cos(0.5)];
    f.set([x, y, z], i);
  }
  const cloth = square(21, 1, 0.5), n = cloth.positions.length;
  const pokes = async (edges) => {
    const frames = await run(asBody(turned), cloth, { frameCount: 91, constraints: [
      { type: "bend-xpbd" }, { type: "stretch-xpbd" }, { type: "self-collision" }, { type: "body-contact", edges }] });
    const counts = [];
    for (let k = 15; k <= 90; k += 15) {
      counts.push(countPokes(frames.subarray(k * n, (k + 1) * n), cloth.triangles, turned.frames, turned.triangles));
    }
    return counts;
  };
  const off = await pokes(0);
  assert(off.every((c) => c > 10), `edges 0: ${off}`);
  assert.deepEqual(await pokes(1), [0, 0, 0, 0, 0, 0]);
  poked = Math.max(...off);
}

// A corner can poke through the middle of a large triangle, where no cloth edge comes near
// it: here a narrow spike under the centre of a triangle with 0.25 m sides.
{
  const w = 0.03, h = 0.3;
  const spike = mergeVertices([0, 0, 0, -w, -h, -w, w, -h, -w, w, -h, w, -w, -h, w],
    [0, 2, 1, 0, 3, 2, 0, 4, 3, 0, 1, 4, 1, 2, 3, 1, 3, 4]);
  const cloth = square(5, 1, 0.02), n = cloth.positions.length;
  for (let i = 0; i < n; i += 3) cloth.positions[i] += 1 / 6, cloth.positions[i + 2] += 1 / 6;
  const pokes = async (edges) => {
    const frames = await run(asBody(spike), cloth, { frameCount: 9,
      constraints: [{ type: "stretch-xpbd" }, { type: "body-contact", edges }] });
    let total = 0;
    for (let k = 1; k <= 8; k++) total += countPokes(frames.subarray(k * n, (k + 1) * n), cloth.triangles, spike.frames, spike.triangles);
    return total;
  };
  assert(await pokes(0) > 0, "the spike must poke through without edges");
  assert.equal(await pokes(1), 0);
}

// Fast vertices can't cross a thin plate in one substep.
{
  const positions = [];
  for (let i = 0; i < 81; i++) positions.push(i % 9 / 10 - 0.4, 2, Math.floor(i / 9) / 10 - 0.4);
  const frames = await run(asBody(box([-0.5, 0.999, -0.5], [0.5, 1, 0.5])), { positions, triangles: [] },
    { gravity: [0, -2000, 0], solver: { type: "xpbd", substeps: 1 } });
  frames.slice(-243).forEach((v, i) => i % 3 === 1 && assert(Math.abs(v - 1.004) < 1e-4, `ended at ${v}`));
}

// A vertex that starts below a flat face comes out gently.
{
  const frames = await run(asBody(box([-0.5, -1, -0.5], [0.5, 0, 0.5])),
    { positions: [0.1, -0.03, 0.2], triangles: [] }, { gravity: [0, 0, 0], frameCount: 31 });
  assert(frames.at(-2) > 0.0035 && frames.at(-2) < 1.1, `ended at ${frames.at(-2)}`);
}

// Friction holds a vertex on a slope, up to the expected angle.
for (const [degrees, holds] of [[24, true], [29, false]]) {
  const [s, c] = [Math.sin(degrees * Math.PI / 180), Math.cos(degrees * Math.PI / 180)];
  const slope = box([-2, -0.5, -0.5], [2, 0, 0.5]);
  for (let i = 0; i < slope.frames.length; i += 3) {
    const [px, py] = slope.frames.subarray(i, i + 2);
    slope.frames.set([c * px - s * py, s * px + c * py], i);
  }
  const start = [-0.004 * s, 0.004 * c, 0.1];
  const frames = await run(asBody(slope), { positions: start, triangles: [] },
    { constraints: [{ type: "body-contact", friction: 0.5 }] });
  const moved = length(sub([...frames.slice(-3)], start));
  assert(holds ? moved < 0.002 : moved > 0.05, `${degrees} degrees: moved ${moved}`);
}

// Mistakes in a body are reported.
const good = sphere({ rings: 4, sides: 6 });
for (const [changes, message] of [
  [{ vertexCount: undefined }, /"vertexCount"/],
  [{ triangles: [] }, /"triangles"/],
  [{ triangles: [0, 1, 999] }, /missing vertex/],
  [{ triangles: [0, 1, 1] }, /no area/],
  [{ frames: [...good.frames, ...good.frames] }, /moving bodies aren't supported/],
  [{ frames: good.frames.map((v, i) => (i ? v : NaN)) }, /only numbers/],
  [{ frames: good.frames.map((v, i) => good.frames[i < 3 ? i + 3 : i]) }, /mergeVertices/],
  [{ radius: 1 }, /unknown setting "radius"/],
]) {
  await assert.rejects(run({ ...asBody(good), ...changes }, square(3, 1, 1)),
    (e) => e instanceof TypeError && message.test(e.message) || assert.fail(`${message}: ${e.message}`));
}

console.log(`mesh collider: ${compared} results match the search over every triangle`);
console.log(`sharp edges: a turned box pokes through a coarse cloth in ${poked} places with edges 0, none with edges 1`);
console.log("cloth on meshes: closest vertex " +
  Object.entries(closest).map(([k, v]) => `${k} ${(v * 1000).toFixed(2)} mm`).join(", "));
console.log("mesh collider ok");
