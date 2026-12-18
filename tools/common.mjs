// Shared by the scripts that make recordings.
import { mkdir, readFile, writeFile } from "node:fs/promises";
import { basename, dirname } from "node:path";
import * as THREE from "three";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";
import { bodyFromObject } from "../web/body.js";
import { encodeRecording } from "../web/recording.js";
import { wasmBackend } from "../web/wasm-backend.js";

// Loads the body in a GLB file, in its original pose.
export async function loadBody(path) {
  // Only the shape matters here, and textures can't be loaded in Node.
  const loader = new GLTFLoader().register(() => ({
    name: "shape-only", loadMaterial: async () => new THREE.MeshBasicMaterial(),
  }));
  const { buffer, byteOffset, byteLength } = await readFile(path);
  const { scene } = await loader.parseAsync(buffer.slice(byteOffset, byteOffset + byteLength), "");
  return bodyFromObject(scene);
}

// A flat square of size x size vertices, centered on x and z.
export function squareCloth({ size, width, x = 0, y, z = 0 }) {
  const positions = [], triangles = [];
  for (let j = 0; j < size; j++) {
    for (let i = 0; i < size; i++) {
      positions.push(x + width * (i / (size - 1) - 0.5), y, z + width * (j / (size - 1) - 0.5));
      if (i && j) {
        const d = j * size + i, c = d - 1, b = d - size, a = b - 1;
        triangles.push(a, c, b, b, c, d);
      }
    }
  }
  return { positions, triangles };
}

// The newer techniques, which --off can turn off. bend-isometric and stretch-fem then
// give way to bend-xpbd and stretch-xpbd, and impact-zones is left out.
const NEWER = ["bend-isometric", "stretch-fem", "impact-zones"];

// Splits the command line into options (--pin, --off=a,b) and the other arguments.
export function parseArgs(args) {
  const options = { pin: false, off: [] }, rest = [];
  for (const arg of args) {
    if (arg === "--pin") options.pin = true;
    else if (arg.startsWith("--off=")) options.off.push(...arg.slice(6).split(","));
    else if (arg.startsWith("--")) throw new Error(`unknown option ${arg}`);
    else rest.push(arg);
  }
  const unknown = options.off.filter((name) => !NEWER.includes(name));
  if (unknown.length) throw new Error(`--off accepts ${NEWER.join(", ")}, not ${unknown.join(", ")}`);
  return { options, rest };
}

// Every technique, in the order that docs/api.md recommends, without those named in off.
// long-range does nothing unless some vertices are pinned. impact-zones must come before
// self-collision, whose untangling would otherwise see crossings that impact-zones is
// about to prevent.
export function fabric(off = []) {
  const on = (name) => !off.includes(name);
  return [
    { type: on("bend-isometric") ? "bend-isometric" : "bend-xpbd" },
    { type: on("stretch-fem") ? "stretch-fem" : "stretch-xpbd" },
    { type: "long-range" },
    ...(on("impact-zones") ? [{ type: "impact-zones" }] : []),
    { type: "self-collision" }, { type: "body-contact" },
  ];
}

// Simulates the scene, adds the body so that it shows in the viewer, and saves both.
export async function record(output, scene, body) {
  const backend = await wasmBackend(await readFile(new URL("../web/main.wasm", import.meta.url)));
  const recording = await backend.simulate(scene, {
    onProgress: (done, total) => { if (done % 10 === 0) console.log(`frame ${done} of ${total}`); },
  });
  recording.meshes.push({ name: "body", ...body });
  const binaryName = basename(output, ".json") + ".bin";
  const { json, binary } = encodeRecording(recording, binaryName);
  await mkdir(dirname(output), { recursive: true });
  await writeFile(`${dirname(output)}/${binaryName}`, binary);
  await writeFile(output, json);
  console.log(`${output}: ${(binary.length / 1e6).toFixed(1)} MB`);
}
