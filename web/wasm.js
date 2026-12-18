// Instantiate the module and wrap its exports for JS callers.
// `warn(message, count)` receives the simulation's warnings: see World.warn in src/sim.h.
export async function load(source, { log = console.log, warn = defaultWarn } = {}) {
  let x;
  const text = (ptr) => {
    const bytes = new Uint8Array(x.memory.buffer, ptr >>> 0);
    return new TextDecoder().decode(bytes.subarray(0, bytes.indexOf(0)));
  };
  const imports = { env: {
    log_i32: (v) => log(`[wasm] ${v}`),
    sim_warn: (message, count) => warn(text(message), count >>> 0),
  } };
  const { instance } = source instanceof Response
    ? await WebAssembly.instantiateStreaming(source, imports)
    : await WebAssembly.instantiate(source, imports);
  x = instance.exports;

  return {
    exports: x,
    add: x.add,
    sum(numbers) {
      if (numbers.length > x.buffer_len()) throw new RangeError("too many numbers");
      const ptr = x.buffer_ptr();
      // Create the view on each call: it is detached if wasm memory grows.
      new Int32Array(x.memory.buffer, ptr, numbers.length).set(numbers);
      return x.sum(ptr, numbers.length);
    },
    // Blur an ImageData (or { data, width, height } with RGBA bytes) in place.
    blur({ data, width, height }, passes = 1, { simd = true } = {}) {
      if (data.length !== width * height * 4) throw new RangeError("expected RGBA data");
      const ptr = x.alloc(data.length) >>> 0;
      if (!ptr) throw new Error("out of wasm memory");
      try {
        new Uint8Array(x.memory.buffer, ptr, data.length).set(data);
        if (!x.blur(ptr, width, height, passes, simd ? 1 : 0)) throw new Error("out of wasm memory");
        // blur() allocates, so memory may have grown: a new view is needed.
        data.set(new Uint8Array(x.memory.buffer, ptr, data.length));
      } finally {
        x.free(ptr);
      }
    },
  };
}

function defaultWarn(message, count) {
  console.warn(message.replaceAll("%u", count));
}
