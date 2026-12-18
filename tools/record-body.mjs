// Simulates a cloth falling on a character and saves the recording.
// Usage: node tools/record-body.mjs [--pin] [--off=name,...] <character.glb> <output.json>
// --pin holds the two corners of the cloth's back edge where they start, so that the
// cloth hangs from them like a cape. --off turns off newer techniques that cost too much
// or cause trouble: bend-isometric, stretch-fem, impact-zones (see tools/common.mjs).
import { fabric, loadBody, parseArgs, record, squareCloth } from "./common.mjs";

const { options: { pin, off }, rest: [input, output] } = parseArgs(process.argv.slice(2));
if (!input || !output?.endsWith(".json")) {
  console.error("Usage: node tools/record-body.mjs [--pin] [--off=name,...] <character.glb> <output.json>");
  process.exit(1);
}

const body = await loadBody(input);
console.log(`body: ${body.vertexCount} vertices, ${body.triangles.length / 3} triangles`);

// Start just above the highest vertex.
let top = 0;
for (let i = 3; i < body.frames.length; i += 3) if (body.frames[i + 1] > body.frames[top + 1]) top = i;
const [x, y, z] = body.frames.subarray(top, top + 3);

const size = 101, cloth = squareCloth({ size, width: 1.4, x, y: y + 0.05, z });
// The first row of vertices is the edge with the lowest z: behind a character that faces
// +z, as glTF characters do.
if (pin) cloth.pinned = [0, size - 1];

await record(output, {
  version: 1, fps: 30, frameCount: 151,
  cloth,
  solver: { type: "xpbd" },
  colliders: [{ type: "mesh-bvh", ...body }],
  constraints: fabric(off),
}, body);
