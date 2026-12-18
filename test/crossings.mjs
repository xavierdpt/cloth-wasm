// Counts the places where a mesh cuts through itself: an edge passing through a triangle
// that it shares no vertex with. Independent of how the simulation finds contacts.
export function countCrossings(p, triangles) {
  const at = (i) => [p[3 * i], p[3 * i + 1], p[3 * i + 2]];
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];

  const edges = new Map();
  let longest = 0;
  for (let i = 0; i < triangles.length; i++) {
    const a = triangles[i], b = triangles[i % 3 === 2 ? i - 2 : i + 1];
    edges.set(Math.min(a, b) * 2 ** 26 + Math.max(a, b), [a, b]);
    longest = Math.max(longest, Math.hypot(...sub(at(a), at(b))));
  }
  // Sort the triangles into a grid with cells as large as the longest edge.
  const cells = new Map(), cell = (v) => v.map((c) => Math.floor(c / longest));
  for (let t = 0; t < triangles.length; t += 3) {
    const key = cell(at(triangles[t])).join();
    if (!cells.has(key)) cells.set(key, []);
    cells.get(key).push(t);
  }
  let count = 0;
  for (const [a, b] of edges.values()) {
    const from = at(a), along = sub(at(b), from), [cx, cy, cz] = cell(from);
    // Any triangle that the edge meets has its first vertex within two cells.
    for (let k = 0; k < 125; k++) {
      const key = [cx + k % 5 - 2, cy + Math.floor(k / 5) % 5 - 2, cz + Math.floor(k / 25) - 2].join();
      for (const t of cells.get(key) ?? []) {
        const [i, j, l] = triangles.slice(t, t + 3);
        if ([i, j, l].some((v) => v === a || v === b)) continue;
        const e1 = sub(at(j), at(i)), e2 = sub(at(l), at(i)), h = cross(along, e2), det = dot(e1, h);
        if (det === 0) continue;
        const s = sub(from, at(i)), u = dot(s, h) / det, q = cross(s, e1);
        const v = dot(along, q) / det, w = dot(e2, q) / det;
        if (u > 0 && v > 0 && u + v < 1 && w > 0 && w < 1) count++;
      }
    }
  }
  return count;
}

// Counts the places where an edge of the body passes through a triangle of the cloth,
// which is where the body pokes through it. Independent of how the simulation finds
// contacts.
export function countPokes(cloth, triangles, body, bodyTriangles) {
  const at = (p, i) => [p[3 * i], p[3 * i + 1], p[3 * i + 2]];
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  // Sort the cloth's triangles into a grid with cells as large as its longest edge.
  let size = 0;
  for (let i = 0; i < triangles.length; i++) {
    const a = triangles[i], b = triangles[i % 3 === 2 ? i - 2 : i + 1];
    size = Math.max(size, Math.hypot(...sub(at(cloth, a), at(cloth, b))));
  }
  const cells = new Map(), cell = (v) => Math.floor(v / size);
  for (let t = 0; t < triangles.length; t += 3) {
    const key = at(cloth, triangles[t]).map(cell).join();
    if (!cells.has(key)) cells.set(key, []);
    cells.get(key).push(t);
  }
  const edges = new Map();
  for (let i = 0; i < bodyTriangles.length; i++) {
    const a = bodyTriangles[i], b = bodyTriangles[i % 3 === 2 ? i - 2 : i + 1];
    edges.set(Math.min(a, b) * 2 ** 26 + Math.max(a, b), [a, b]);
  }
  let count = 0;
  for (const [a, b] of edges.values()) {
    const from = at(body, a), along = sub(at(body, b), from), seen = new Set();
    const lo = [0, 1, 2].map((k) => cell(Math.min(from[k], from[k] + along[k])) - 1);
    const hi = [0, 1, 2].map((k) => cell(Math.max(from[k], from[k] + along[k])) + 1);
    for (let x = lo[0]; x <= hi[0]; x++) {
      for (let y = lo[1]; y <= hi[1]; y++) {
        for (let z = lo[2]; z <= hi[2]; z++) {
          for (const t of cells.get([x, y, z].join()) ?? []) {
            if (seen.has(t)) continue;
            seen.add(t);
            const [i, j, l] = [0, 1, 2].map((k) => at(cloth, triangles[t + k]));
            const e1 = sub(j, i), e2 = sub(l, i), h = cross(along, e2), det = dot(e1, h);
            if (det === 0) continue;
            const s = sub(from, i), u = dot(s, h) / det, q = cross(s, e1);
            const v = dot(along, q) / det, w = dot(e2, q) / det;
            if (u > 0 && v > 0 && u + v < 1 && w > 0 && w < 1) count++;
          }
        }
      }
    }
  }
  return count;
}
