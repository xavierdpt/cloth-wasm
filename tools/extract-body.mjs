// Makes a small GLB file with only the shape of a character, in its original pose: no
// textures, skeleton or animation.
// Usage: node tools/extract-body.mjs <character.glb> <output.glb>
import { mkdir, writeFile } from "node:fs/promises";
import { dirname } from "node:path";
import { loadBody } from "./common.mjs";

const [input, output] = process.argv.slice(2);
if (!input || !output?.endsWith(".glb") || input === output) {
  console.error("Usage: node tools/extract-body.mjs <character.glb> <output.glb>");
  process.exit(1);
}

const { vertexCount, triangles, frames } = await loadBody(input);
const small = vertexCount < 65536; // vertex numbers then fit in 2 bytes
const indices = small ? Uint16Array.from(triangles) : triangles;
const bounds = (pick) => [0, 1, 2].map((k) => frames.reduce((best, v, i) => (i % 3 === k ? pick(best, v) : best), frames[k]));

const json = JSON.stringify({
  asset: { version: "2.0", generator: "extract-body.mjs" },
  scene: 0, scenes: [{ nodes: [0] }], nodes: [{ name: "body", mesh: 0 }],
  meshes: [{ primitives: [{ attributes: { POSITION: 0 }, indices: 1 }] }],
  accessors: [
    { bufferView: 0, componentType: 5126, count: vertexCount, type: "VEC3", min: bounds(Math.min), max: bounds(Math.max) },
    { bufferView: 1, componentType: small ? 5123 : 5125, count: indices.length, type: "SCALAR" },
  ],
  bufferViews: [
    { buffer: 0, byteOffset: 0, byteLength: frames.byteLength, target: 34962 },
    { buffer: 0, byteOffset: frames.byteLength, byteLength: indices.byteLength, target: 34963 },
  ],
  buffers: [{ byteLength: frames.byteLength + indices.byteLength }],
});

// A GLB file is a header, then the JSON and the binary data, each padded to 4 bytes.
const chunk = (type, data, padding) => {
  const padded = Buffer.alloc(Math.ceil(data.length / 4) * 4, padding), head = Buffer.alloc(8);
  data.copy(padded);
  head.writeUInt32LE(padded.length, 0);
  head.write(type, 4, "latin1");
  return Buffer.concat([head, padded]);
};
const bytes = (array) => Buffer.from(array.buffer, array.byteOffset, array.byteLength);
const content = Buffer.concat([
  chunk("JSON", Buffer.from(json), " "),
  chunk("BIN\0", Buffer.concat([bytes(frames), bytes(indices)]), 0),
]);
const header = Buffer.alloc(12);
header.write("glTF", 0, "latin1");
header.writeUInt32LE(2, 4);
header.writeUInt32LE(12 + content.length, 8);
await mkdir(dirname(output), { recursive: true });
await writeFile(output, Buffer.concat([header, content]));
console.log(`${output}: ${vertexCount} vertices, ${((12 + content.length) / 1e6).toFixed(2)} MB`);
