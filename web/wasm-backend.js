// Runs simulations in wasm, in the browser or in Node. See docs/api.md.
import { load } from "./wasm.js";
import { resolveScene } from "./scene.js";

const KINDS = ["solvers", "colliders", "constraints"]; // same order as sim_type()
const YIELD_MS = 50; // how long to simulate before letting the page respond

// `source` is the compiled module: a fetch Response, or its bytes in Node.
export async function wasmBackend(source) {
  source ??= await fetch(new URL("main.wasm", import.meta.url));
  // Simulations can take turns, so each sets this before stepping.
  let warn = () => {};
  const { exports: x } = await load(source, { warn: (...w) => warn(...w) });
  const supported = readTypes(x);

  return {
    describe: () => structuredClone(supported),

    async simulate(scene, { onProgress, signal, onWarning = console.warn } = {}) {
      signal?.throwIfAborted();
      const resolved = resolveScene(scene, supported);
      const { fps, frameCount, gravity, cloth } = resolved;
      const frames = new Float32Array(cloth.positions.length * frameCount);
      frames.set(cloth.positions); // the first frame is the starting shape

      const sim = createSim(x, supported, resolved);
      const warnings = new Warnings(onWarning);
      try {
        let lastYield = performance.now();
        for (let frame = 1; frame < frameCount; frame++) {
          warn = (message, count) => warnings.add(message, count, frame);
          x.sim_step(sim, ...gravity, 1 / fps);
          // A new view each time: the old one is detached if wasm memory grows.
          const positions = new Float32Array(x.memory.buffer, x.sim_positions(sim) >>> 0,
            cloth.positions.length);
          if (!positions.every(Number.isFinite)) {
            throw new Error(`The simulation became unstable at frame ${frame}`);
          }
          frames.set(positions, frame * positions.length);
          onProgress?.(frame + 1, frameCount);
          if (performance.now() - lastYield > YIELD_MS) {
            await new Promise((resolve) => setTimeout(resolve));
            lastYield = performance.now();
          }
          signal?.throwIfAborted();
        }
      } finally {
        x.sim_free(sim);
        warnings.finish();
      }
      return {
        version: 1, fps, frameCount,
        meshes: [{
          name: "cloth",
          vertexCount: cloth.positions.length / 3,
          triangles: cloth.triangles,
          frames,
        }],
      };
    },
  };
}

// Reports each warning in full the first time, then once more at the end with totals,
// so that a warning that comes back every frame doesn't flood the console.
class Warnings {
  #report; #seen = new Map();
  constructor(report) { this.#report = report; }

  add(message, count, frame) {
    const seen = this.#seen.get(message);
    if (seen) {
      seen.frames++;
      seen.total += count;
      seen.last = frame;
      return;
    }
    this.#seen.set(message, { frames: 1, total: count, first: frame, last: frame });
    this.#report(`cloth-wasm, frame ${frame}: ${message.replaceAll("%u", count)}`);
  }

  finish() {
    for (const [message, { frames, total, first, last }] of this.#seen) {
      if (frames < 2) continue;
      this.#report(`cloth-wasm, ${frames} frames from ${first} to ${last}, ${total} in all: ` +
        message.replaceAll("%u", total));
    }
    this.#seen.clear();
  }
}

// Read the registered techniques and their settings from wasm memory.
function readTypes(x) {
  const view = new DataView(x.memory.buffer);
  const u32 = (ptr) => view.getUint32(ptr, true);
  const f32 = (ptr) => view.getFloat32(ptr, true);
  const text = (ptr) => {
    const bytes = new Uint8Array(x.memory.buffer, ptr);
    return new TextDecoder().decode(bytes.subarray(0, bytes.indexOf(0)));
  };
  const PARAM_SIZE = 16; // sizeof(Param)
  return Object.fromEntries(KINDS.map((kind, k) => {
    const types = [];
    for (let ptr; (ptr = x.sim_type(k, types.length)); ) {
      const [name, params, count] = [u32(ptr), u32(ptr + 4), u32(ptr + 8)];
      const settings = {};
      for (let p = params; p < params + count * PARAM_SIZE; p += PARAM_SIZE) {
        settings[text(u32(p))] = { default: f32(p + 4), min: f32(p + 8), whole: u32(p + 12) !== 0 };
      }
      const type = { type: text(name), settings };
      // Only mesh colliders have the last function of ColliderType, surface().
      if (kind === "colliders") type.mesh = u32(ptr + 36) !== 0;
      types.push(type);
    }
    return [kind, types];
  }));
}

function createSim(x, supported, { cloth, solver, colliders, constraints }) {
  const vertexCount = cloth.positions.length / 3;
  const inverseMass = new Float32Array(vertexCount).fill(1);
  for (const i of cloth.pinned) inverseMass[i] = 0;

  const copies = [];
  const copyIn = (array) => {
    const ptr = x.alloc(array.byteLength) >>> 0;
    if (!ptr) throw new Error("out of wasm memory");
    copies.push(ptr);
    new array.constructor(x.memory.buffer, ptr, array.length).set(array);
    return ptr;
  };
  // A technique's position in the registry, and its settings in declared order.
  const locate = (technique, types) => {
    const index = types.findIndex((t) => t.type === technique.type);
    const names = Object.keys(types[index].settings);
    return [index, copyIn(Float32Array.from(names, (name) => technique[name]))];
  };
  let sim = 0;
  try {
    sim = x.sim_new(vertexCount, copyIn(cloth.positions), copyIn(inverseMass),
      cloth.triangles.length / 3, copyIn(cloth.triangles),
      ...locate(solver, supported.solvers), colliders.length, constraints.length);
    if (!sim) throw new Error("out of wasm memory");
    for (const collider of colliders) {
      const { vertexCount = 0, triangles = new Uint32Array(), frames = new Float32Array() } = collider;
      if (!x.sim_add_collider(sim, ...locate(collider, supported.colliders), vertexCount,
        copyIn(frames), triangles.length / 3, copyIn(triangles))) throw new Error("out of wasm memory");
    }
    for (const constraint of constraints) {
      if (!x.sim_add_constraint(sim, ...locate(constraint, supported.constraints))) {
        throw new Error("out of wasm memory");
      }
    }
    return sim;
  } catch (e) {
    x.sim_free(sim);
    throw e;
  } finally {
    copies.forEach((ptr) => x.free(ptr));
  }
}
