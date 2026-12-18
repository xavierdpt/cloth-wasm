// Prepares triangle meshes for mesh colliders. See docs/api.md.

// False if a triangle is so thin that it doesn't face any clear direction.
export function hasArea(positions, [a, b, c]) {
  const side = (from, to) => [0, 1, 2].map((k) => positions[3 * to + k] - positions[3 * from + k]);
  const [x1, y1, z1] = side(a, b), [x2, y2, z2] = side(a, c);
  const doubleArea = Math.hypot(y1 * z2 - z1 * y2, z1 * x2 - x1 * z2, x1 * y2 - y1 * x2);
  const longest = Math.max(...[[a, b], [b, c], [c, a]].map((s) => Math.hypot(...side(...s))));
  return doubleArea > 1e-5 * longest ** 2;
}

// Merges vertices at the same position, which files often store once per triangle, and
// removes triangles without area. Returns what a mesh collider needs.
export function mergeVertices(positions, triangles) {
  const from = Float32Array.from(positions), frames = [], merged = new Map();
  const index = Array.from({ length: from.length / 3 }, (_, i) => {
    const position = from.subarray(3 * i, 3 * i + 3), key = position.join();
    if (!merged.has(key)) {
      merged.set(key, merged.size);
      frames.push(...position);
    }
    return merged.get(key);
  });
  const kept = [];
  for (let t = 0; t < triangles.length; t += 3) {
    const triangle = [0, 1, 2].map((k) => index[triangles[t + k]]);
    if (hasArea(frames, triangle)) kept.push(...triangle);
  }
  return { vertexCount: merged.size, triangles: Uint32Array.from(kept), frames: Float32Array.from(frames) };
}
