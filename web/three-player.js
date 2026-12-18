// Plays a recording in any three.js scene.
import {
  BufferAttribute, BufferGeometry, DoubleSide, Group, Mesh, MeshStandardMaterial,
} from "three";
import { fetchRecording } from "./recording.js";

export class RecordingPlayer {
  // `materials` gives a material for each mesh name. Others get a plain one.
  constructor({ fps, frameCount, meshes }, { materials = {} } = {}) {
    this.fps = fps;
    this.frameCount = frameCount;
    this.duration = (frameCount - 1) / fps; // seconds
    this.object = new Group(); // add this to a scene
    this.moving = []; // meshes with more than one frame

    for (const { name, vertexCount, triangles, frames } of meshes) {
      const stride = 3 * vertexCount;
      const geometry = new BufferGeometry();
      geometry.setIndex(new BufferAttribute(triangles, 1));
      geometry.setAttribute("position", new BufferAttribute(frames.slice(0, stride), 3));
      geometry.computeVertexNormals();
      const material = materials[name] ?? new MeshStandardMaterial({ side: DoubleSide });
      const mesh = new Mesh(geometry, material);
      mesh.name = name;
      this.object.add(mesh);
      if (frames.length > stride) this.moving.push({ geometry, frames, stride });
    }
  }

  // Show the given moment, blending the two nearest frames. Times outside the
  // recording show its first or last frame.
  setTime(seconds) {
    const position = Math.min(Math.max(seconds * this.fps, 0), this.frameCount - 1);
    const frame = Math.min(Math.floor(position), Math.max(this.frameCount - 2, 0));
    const blend = position - frame;
    for (const { geometry, frames, stride } of this.moving) {
      const { position: attribute } = geometry.attributes;
      const now = frame * stride, next = now + stride;
      for (let i = 0; i < stride; i++) {
        attribute.array[i] = frames[now + i] * (1 - blend) + frames[next + i] * blend;
      }
      attribute.needsUpdate = true;
      geometry.computeVertexNormals();
      geometry.computeBoundingSphere(); // used to skip meshes that are out of view
    }
  }

  // Free the graphics memory. Materials passed in by the caller are left alone.
  dispose() {
    this.object.traverse((child) => child.geometry?.dispose());
  }
}

export async function loadRecording(url, options) {
  return new RecordingPlayer(await fetchRecording(url), options);
}
