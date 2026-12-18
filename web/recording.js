// Recordings as files: a JSON description and a binary file. See docs/api.md.
//
// A recording is { version, fps, frameCount, meshes }, and each mesh is
// { name, vertexCount, triangles, frames }. `triangles` is a Uint32Array. `frames` is a
// Float32Array of positions, one frame after another, or only one if it never moves.

// All supported platforms store numbers in the file's byte order (little-endian).

function check(condition, message) {
  if (!condition) throw new TypeError(`Invalid recording: ${message}`);
}

// Returns { json, binary }. `binaryName` is the name the binary will be saved under.
export function encodeRecording({ version, fps, frameCount, meshes }, binaryName) {
  let size = 0;
  const parts = [];
  const add = (array) => {
    const offset = size;
    parts.push([offset, array]);
    size += array.byteLength;
    return offset;
  };
  const description = {
    version, fps, frameCount, binary: binaryName,
    meshes: meshes.map(({ name, vertexCount, triangles, frames }) => ({
      name,
      vertexCount,
      triangleCount: triangles.length / 3,
      trianglesOffset: add(triangles),
      framesOffset: add(frames),
      frameCount: frames.length / 3 / vertexCount,
    })),
  };
  const binary = new Uint8Array(size);
  for (const [offset, { buffer, byteOffset, byteLength }] of parts) {
    binary.set(new Uint8Array(buffer, byteOffset, byteLength), offset);
  }
  return { json: JSON.stringify(description, null, 2), binary };
}

// `buffer` is the binary file's ArrayBuffer. The arrays are views of it, not copies.
export function decodeRecording(json, buffer) {
  const { version, fps, frameCount, meshes } = typeof json === "string" ? JSON.parse(json) : json;
  check(version === 1, `version ${version} isn't supported`);
  check(fps > 0 && frameCount > 0 && Array.isArray(meshes), "missing information");
  return {
    version, fps, frameCount,
    meshes: meshes.map((m) => {
      check(m.frameCount === frameCount || m.frameCount === 1, `"${m.name}" has ${m.frameCount} frames`);
      const trianglesSize = 3 * m.triangleCount, framesSize = 3 * m.vertexCount * m.frameCount;
      check(m.trianglesOffset + 4 * trianglesSize <= buffer.byteLength &&
        m.framesOffset + 4 * framesSize <= buffer.byteLength, "the binary file is incomplete");
      return {
        name: m.name,
        vertexCount: m.vertexCount,
        triangles: new Uint32Array(buffer, m.trianglesOffset, trianglesSize),
        frames: new Float32Array(buffer, m.framesOffset, framesSize),
      };
    }),
  };
}

export async function fetchRecording(url) {
  const get = async (address) => {
    const response = await fetch(address);
    if (!response.ok) throw new Error(`Cannot load ${address}: ${response.status}`);
    return response;
  };
  const response = await get(url);
  const description = await response.json();
  const binary = await get(new URL(description.binary, response.url));
  return decodeRecording(description, await binary.arrayBuffer());
}
