// Tests of bodyFromObject(), which turns three.js objects into bodies.
import assert from "node:assert/strict";
import * as THREE from "three";
import { bodyFromObject } from "../web/body.js";

const volume = ({ triangles, frames }) => {
  let total = 0;
  for (let t = 0; t < triangles.length; t += 3) {
    const [a, b, c] = [0, 1, 2].map((k) => new THREE.Vector3().fromArray(frames, 3 * triangles[t + k]));
    total += a.dot(b.cross(c)) / 6;
  }
  return total;
};
const near = (a, b, message) => assert(Math.abs(a - b) < 1e-5, `${message}: ${a}, not ${b}`);

// A box stores its corners once per face. Every transform above it counts, a mirrored one
// must not turn it inside out, and it works without an index too.
for (const indexed of [true, false]) {
  for (const mirror of [1, -1]) {
    const box = new THREE.BoxGeometry(1, 2, 3);
    const mesh = new THREE.Mesh(indexed ? box : box.toNonIndexed()), group = new THREE.Group();
    mesh.position.x = 5;
    group.scale.set(0.1 * mirror, 0.1, 0.1);
    group.add(mesh, new THREE.PointLight());
    const body = bodyFromObject(group), xs = body.frames.filter((_, i) => i % 3 === 0);
    assert.deepEqual([body.vertexCount, body.triangles.length], [8, 36]);
    near(volume(body), 0.006, "volume");
    near((Math.max(...xs) + Math.min(...xs)) / 2, 0.5 * mirror, "center");
  }
}

// Several meshes become one body.
{
  const group = new THREE.Group(), other = new THREE.Mesh(new THREE.BoxGeometry());
  other.position.y = 3;
  group.add(new THREE.Mesh(new THREE.BoxGeometry()), other);
  const body = bodyFromObject(group);
  assert.equal(body.vertexCount, 16);
  near(volume(body), 2, "volume");
}

// The skeleton's current pose is used, not the one the mesh was made in.
{
  const geometry = new THREE.BoxGeometry(), count = geometry.attributes.position.count;
  geometry.setAttribute("skinIndex", new THREE.Uint16BufferAttribute(new Uint16Array(4 * count), 4));
  geometry.setAttribute("skinWeight", new THREE.Float32BufferAttribute(
    Float32Array.from({ length: 4 * count }, (_, i) => (i % 4 ? 0 : 1)), 4));
  const bone = new THREE.Bone(), mesh = new THREE.SkinnedMesh(geometry, new THREE.MeshBasicMaterial());
  mesh.add(bone);
  mesh.bind(new THREE.Skeleton([bone]));
  bone.position.y = 4;
  const ys = bodyFromObject(mesh).frames.filter((_, i) => i % 3 === 1);
  assert.deepEqual([Math.min(...ys), Math.max(...ys)], [3.5, 4.5]);
}
console.log("body ok");
