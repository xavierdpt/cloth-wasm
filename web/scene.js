// The portable scene format, shared by every backend. See docs/api.md.

import { hasArea } from "./mesh.js";

const isObject = (v) => v !== null && typeof v === "object" && !Array.isArray(v);

function check(condition, message) {
  if (!condition) throw new TypeError(`Invalid scene: ${message}`);
}

function checkKeys(object, allowed, where) {
  check(isObject(object), `${where} must be an object`);
  for (const key of Object.keys(object)) {
    check(allowed.includes(key), `unknown setting "${key}" in ${where}`);
  }
}

const MESH_KEYS = ["vertexCount", "triangles", "frames"]; // as in a recording's meshes

// Check the body of a mesh collider.
function resolveMesh(mesh, where) {
  const { vertexCount } = mesh;
  const triangles = Array.from(mesh.triangles ?? []);
  const frames = Float32Array.from(mesh.frames ?? []);
  check(Number.isInteger(vertexCount) && vertexCount > 0,
    `"vertexCount" in ${where} must be a positive whole number`);
  check(triangles.length > 0 && triangles.length % 3 === 0,
    `"triangles" in ${where} needs 3 vertices for each triangle`);
  check(triangles.every((i) => Number.isInteger(i) && i >= 0 && i < vertexCount),
    `"triangles" in ${where} refers to a missing vertex`);
  check(frames.length === 3 * vertexCount, `"frames" in ${where} needs x, y, z for each vertex, ` +
    "for a single frame: moving bodies aren't supported yet");
  check(frames.every(Number.isFinite), `"frames" in ${where} must contain only numbers`);

  const seen = new Set();
  for (let i = 0; i < frames.length; i += 3) seen.add(frames.subarray(i, i + 3).join());
  check(seen.size === vertexCount,
    `${where} has several vertices at the same position. Merge them with mergeVertices() in mesh.js`);
  for (let t = 0; t < triangles.length; t += 3) {
    check(hasArea(frames, triangles.slice(t, t + 3)), `triangle ${t / 3} in ${where} has no area`);
  }
  return { vertexCount, triangles: Uint32Array.from(triangles), frames };
}

// Check one technique and fill in its defaults.
function resolveTechnique(technique, supported, where) {
  check(isObject(technique), `${where} must be an object`);
  const { type } = technique;
  const found = supported.find((t) => t.type === type);
  check(found, `${where} has type "${type}", which this backend doesn't support ` +
    `(supported: ${supported.map((t) => t.type).join(", ") || "none"})`);
  checkKeys(technique, ["type", ...Object.keys(found.settings), ...(found.mesh ? MESH_KEYS : [])],
    `${where} (${type})`);

  const result = found.mesh ? { type, ...resolveMesh(technique, `${where} (${type})`) } : { type };
  for (const [name, { default: initial, min, whole }] of Object.entries(found.settings)) {
    const value = technique[name] ?? initial;
    const label = `"${name}" in ${where} (${type})`;
    check(Number.isFinite(value), `${label} must be a number`);
    check(value >= min, `${label} must be at least ${min}`);
    check(!whole || Number.isInteger(value), `${label} must be a whole number`);
    result[name] = value;
  }
  return result;
}

function resolveCloth(cloth) {
  checkKeys(cloth, ["positions", "triangles", "pinned"], "cloth");
  const positions = Float32Array.from(cloth.positions ?? []);
  const triangles = Array.from(cloth.triangles ?? []);
  const pinned = Array.from(cloth.pinned ?? []);
  const vertexCount = positions.length / 3;
  const isVertex = (i) => Number.isInteger(i) && i >= 0 && i < vertexCount;

  check(vertexCount > 0 && Number.isInteger(vertexCount), "cloth.positions needs x, y, z for each vertex");
  check(positions.every(Number.isFinite), "cloth.positions must contain only numbers");
  check(triangles.length % 3 === 0, "cloth.triangles needs 3 vertices for each triangle");
  check(triangles.every(isVertex), "cloth.triangles refers to a missing vertex");
  check(pinned.every(isVertex), "cloth.pinned refers to a missing vertex");
  return { positions, triangles: Uint32Array.from(triangles), pinned };
}

// Returns a checked copy of the scene with every default filled in. `supported` is
// what the backend's describe() returns. Throws a TypeError if anything is wrong.
export function resolveScene(scene, supported) {
  checkKeys(scene, ["version", "fps", "frameCount", "gravity", "cloth", "solver",
    "colliders", "constraints"], "the scene");
  const { version, fps, frameCount, gravity = [0, -9.8, 0], cloth, solver,
    colliders = [], constraints = [] } = scene;
  check(version === 1, "version must be 1");
  check(Number.isFinite(fps) && fps > 0, "fps must be a positive number");
  check(Number.isInteger(frameCount) && frameCount > 0, "frameCount must be a positive whole number");
  check(gravity.length === 3 && Array.from(gravity).every(Number.isFinite), "gravity must be 3 numbers");
  check(Array.isArray(colliders), "colliders must be a list");
  check(Array.isArray(constraints), "constraints must be a list");
  return {
    version, fps, frameCount,
    gravity: Array.from(gravity),
    cloth: resolveCloth(cloth),
    solver: resolveTechnique(solver, supported.solvers, "solver"),
    colliders: colliders.map((c, i) =>
      resolveTechnique(c, supported.colliders, `colliders[${i}]`)),
    constraints: constraints.map((c, i) =>
      resolveTechnique(c, supported.constraints, `constraints[${i}]`)),
  };
}
