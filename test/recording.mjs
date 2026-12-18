import assert from "node:assert/strict";
import { decodeRecording, encodeRecording } from "../web/recording.js";
import { RecordingPlayer } from "../web/three-player.js";

// A triangle that rises by 1 m per frame, and one that stays still.
const still = [0, 0, 0, 1, 0, 0, 0, 0, -1];
const recording = {
  version: 1, fps: 10, frameCount: 3,
  meshes: [
    { name: "cloth", vertexCount: 3, triangles: Uint32Array.of(0, 1, 2),
      frames: Float32Array.from([0, 1, 2].flatMap((f) => still.map((v, i) => i % 3 === 1 ? f : v))) },
    { name: "body", vertexCount: 3, triangles: Uint32Array.of(0, 1, 2), frames: Float32Array.from(still) },
  ],
};

// Saving and loading keeps everything.
const { json, binary } = encodeRecording(recording, "test.bin");
assert.equal(JSON.parse(json).binary, "test.bin");
const loaded = decodeRecording(json, binary.buffer);
assert.deepEqual([loaded.version, loaded.fps, loaded.frameCount], [1, 10, 3]);
loaded.meshes.forEach((mesh, i) => {
  assert.equal(mesh.name, recording.meshes[i].name);
  assert.equal(mesh.vertexCount, 3);
  assert.deepEqual([...mesh.triangles], [0, 1, 2]);
  assert.deepEqual([...mesh.frames], [...recording.meshes[i].frames]);
});

// Damaged or unknown files are refused.
assert.throws(() => decodeRecording(json, binary.buffer.slice(0, -4)), /incomplete/);
assert.throws(() => decodeRecording(json.replace('"version": 1', '"version": 2'), binary.buffer), /version 2/);

// Playback, from memory and from files.
for (const source of [recording, loaded]) {
  const player = new RecordingPlayer(source);
  const [cloth, body] = player.object.children;
  const height = () => cloth.geometry.attributes.position.getY(1);
  assert.deepEqual([cloth.name, body.name, player.duration], ["cloth", "body", 0.2]);
  for (const [seconds, expected] of [[0, 0], [0.1, 1], [0.15, 1.5], [0.2, 2], [-1, 0], [9, 2]]) {
    player.setTime(seconds);
    assert(Math.abs(height() - expected) < 1e-6, `at ${seconds} s: ${height()}`);
  }
  assert(Math.abs(cloth.geometry.boundingSphere.center.y - 2) < 1e-6);
  assert.deepEqual([...cloth.geometry.attributes.normal.array.slice(0, 3)], [0, 1, 0]);
  assert.equal(body.geometry.attributes.position.getY(1), 0);
}
// Playing must not change the recording, and one frame is enough.
assert.deepEqual([...recording.meshes[0].frames.slice(0, 9)], still);
new RecordingPlayer({ ...recording, frameCount: 1,
  meshes: [{ name: "cloth", vertexCount: 3, triangles: Uint32Array.of(0, 1, 2), frames: Float32Array.from(still) }] }).setTime(1);
console.log("recording ok");
