// Turns a three.js object, such as a character loaded from a GLB file, into a body for a
// mesh collider. See docs/api.md.
import * as THREE from "three";
import { mergeVertices } from "./mesh.js";

// Takes the object in its current pose, in world coordinates. Returns
// { vertexCount, triangles, frames }.
export function bodyFromObject(object) {
  object.updateWorldMatrix(true, true);
  const positions = [], triangles = [], point = new THREE.Vector3();
  object.traverse((mesh) => {
    if (!mesh.isMesh) return;
    const { position } = mesh.geometry.attributes, { index } = mesh.geometry;
    const first = positions.length / 3;
    mesh.skeleton?.update();
    for (let i = 0; i < position.count; i++) {
      mesh.getVertexPosition(i, point).applyMatrix4(mesh.matrixWorld); // follows the skeleton
      positions.push(point.x, point.y, point.z);
    }
    // A mirrored object has its triangles turned inside out.
    const order = mesh.matrixWorld.determinant() < 0 ? [0, 2, 1] : [0, 1, 2];
    const count = index ? index.count : position.count;
    for (let t = 0; t + 2 < count; t += 3) {
      triangles.push(...order.map((k) => first + (index ? index.getX(t + k) : t + k)));
    }
  });
  return mergeVertices(positions, triangles);
}
