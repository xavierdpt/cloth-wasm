import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { load } from "../web/wasm.js";

const logs = [];
const wasm = await load(await readFile(new URL("../web/main.wasm", import.meta.url)),
  { log: (m) => logs.push(m) });
assert.equal(wasm.add(2, 3), 5);
assert.equal(wasm.add(0x7fffffff, 1), -0x80000000); // i32 wraps
assert.equal(wasm.sum([]), 0);
assert.equal(wasm.sum([1, 2, 3, -10]), -4);
assert.deepEqual(logs, ["[wasm] 0", "[wasm] -4"]);
assert.throws(() => wasm.sum(new Array(1025).fill(0)), RangeError);

// Allocator: random alloc/free; live blocks must be aligned and keep their data.
const x = wasm.exports;
let seed = 1;
const random = (n) => (seed = (Math.imul(seed, 1103515245) + 12345) >>> 0, (seed >>> 8) % n);
const bytes = (ptr, size) => new Uint8Array(x.memory.buffer, ptr, size);
const live = [];
const check = ({ ptr, size, tag }) => assert(bytes(ptr, size).every((b) => b === tag));
for (let i = 0; i < 20000; i++) {
  if (live.length && random(100) < 48) {
    const [block] = live.splice(random(live.length), 1);
    check(block);
    x.free(block.ptr);
  } else {
    const block = { size: random(3000), tag: random(256) };
    block.ptr = x.alloc(block.size);
    assert(block.ptr && block.ptr % 16 === 0);
    bytes(block.ptr, block.size).fill(block.tag);
    live.push(block);
  }
}
live.forEach(check);
live.forEach(({ ptr }) => x.free(ptr));
// Everything was freed and merged: nearly the whole heap fits in one block.
const before = x.memory.buffer.byteLength;
const whole = x.alloc(before - 2 * 65536 - 8192);
assert(whole);
assert.equal(x.memory.buffer.byteLength, before);
x.free(whole);
x.free(0);
assert.equal(x.alloc(0x7fffffff), 0);
assert.equal(x.alloc(-1), 0);
assert.equal(x.alloc(0x40000000), 0);

// Blur: SIMD and scalar must both match a plain JS version.
function blurJS({ data, width, height }) {
  const pass = (src, dx, dy) => src.map((_, i) => {
    const p = i >> 2, px = p % width, py = Math.floor(p / width);
    const at = (k) => src[4 * (Math.min(height - 1, Math.max(0, py + k * dy)) * width
      + Math.min(width - 1, Math.max(0, px + k * dx))) + (i & 3)];
    return (at(-2) + 4 * at(-1) + 6 * at(0) + 4 * at(1) + at(2) + 8) >> 4;
  });
  return pass(pass(data, 1, 0), 0, 1);
}
for (const [width, height] of [[1, 1], [2, 3], [3, 2], [4, 4], [5, 7], [17, 9], [64, 1], [1, 64], [101, 53]]) {
  const data = Uint8Array.from({ length: width * height * 4 }, () => random(4) ? random(256) : 255);
  let expected = data;
  for (let i = 0; i < 2; i++) expected = blurJS({ data: expected, width, height });
  for (const simd of [true, false]) {
    const image = { data: data.slice(), width, height };
    wasm.blur(image, 2, { simd });
    assert.deepEqual(image.data, expected, `${width}x${height} simd=${simd}`);
  }
}

// Large image: memory grows once, then is reused. Also compare speed.
const big = { data: new Uint8Array(1920 * 1080 * 4).fill(200), width: 1920, height: 1080 };
wasm.blur(big, 1);
const grown = x.memory.buffer.byteLength;
const time = (simd) => {
  wasm.blur(big, 5, { simd }); // warm up
  const start = performance.now();
  wasm.blur(big, 20, { simd });
  return (performance.now() - start) / 20;
};
const simdMs = time(true), scalarMs = time(false);
assert.equal(x.memory.buffer.byteLength, grown);
assert(big.data.every((b) => b === 200));
console.log(`1080p blur per pass: SIMD ${simdMs.toFixed(2)} ms, scalar ${scalarMs.toFixed(2)} ms`);
console.log("ok");
