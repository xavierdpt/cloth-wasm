// Closed meshes for tests, as mergeVertices() returns them. Triangles face outward.
import { mergeVertices } from "../web/mesh.js";

// A sheet of rows x columns vertices, joined at both ends where its vertices meet.
function wrap(rows, columns, at) {
  const positions = [], triangles = [];
  for (let r = 0; r <= rows; r++) {
    for (let c = 0; c <= columns; c++) {
      positions.push(...at(r % (rows === at.closedRows ? rows : Infinity), c % columns));
      if (r < rows && c < columns) {
        const a = r * (columns + 1) + c, b = a + 1, d = a + columns + 1;
        triangles.push(a, b, d, b, d + 1, d);
      }
    }
  }
  return mergeVertices(positions, triangles);
}

// `bump` scales the radius in each direction, to make spiky shapes.
export function sphere({ x = 0, y = 0, z = 0, radius = 0.5, rings = 32, sides = 64, bump = () => 1 } = {}) {
  return wrap(rings, sides, (r, s) => {
    const down = Math.PI * r / rings, around = 2 * Math.PI * s / sides;
    const size = radius * bump(r, s), across = r % rings ? Math.sin(down) : 0;
    return [x + size * across * Math.cos(around), y + size * Math.cos(down), z + size * across * Math.sin(around)];
  });
}

// A ring lying flat around the y axis.
export function torus({ x = 0, y = 0, z = 0, radius = 0.3, thickness = 0.1, rings = 48, sides = 24 } = {}) {
  const at = (r, s) => {
    const around = 2 * Math.PI * r / rings, up = 2 * Math.PI * s / sides;
    const out = radius + thickness * Math.cos(up);
    return [x + out * Math.cos(around), y + thickness * Math.sin(up), z + out * Math.sin(around)];
  };
  at.closedRows = rings;
  return wrap(rings, sides, at);
}

// 8 vertices and 12 triangles, between two opposite corners.
export function box(low, high) {
  const frames = [], triangles = [];
  for (let i = 0; i < 8; i++) frames.push(...[0, 1, 2].map((k) => (i >> k & 1 ? high : low)[k]));
  for (const [a, b, c, d] of [[0, 4, 6, 2], [1, 3, 7, 5], [0, 1, 5, 4], [2, 6, 7, 3], [0, 2, 3, 1], [4, 5, 7, 6]]) {
    triangles.push(a, b, c, a, c, d);
  }
  return mergeVertices(frames, triangles);
}
