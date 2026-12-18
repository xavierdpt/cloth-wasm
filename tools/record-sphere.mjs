// Simulates a cloth falling on a sphere and saves the recording.
// Usage: node tools/record-sphere.mjs [--off=name,...] <output.json>
// --off works as in record-body.mjs.
import { sphere as sphereMesh } from "../test/shapes.mjs";
import { fabric, parseArgs, record, squareCloth } from "./common.mjs";

const { options: { off, pin }, rest: [output] } = parseArgs(process.argv.slice(2));
if (!output?.endsWith(".json") || pin) {
  console.error("Usage: node tools/record-sphere.mjs [--off=name,...] <output.json>");
  process.exit(1);
}

const sphere = { x: 0, y: 1, z: 0, radius: 0.3 };
await record(output, {
  version: 1, fps: 30, frameCount: 121,
  cloth: squareCloth({ size: 101, width: 1.2, y: 1.6 }),
  solver: { type: "xpbd" },
  colliders: [{ type: "sphere", ...sphere }],
  constraints: fabric(off),
}, sphereMesh(sphere));
