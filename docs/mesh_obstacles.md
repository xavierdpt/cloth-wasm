# Mesh obstacles: findings

How Swift Mode makes cloth collide with a triangle mesh, what is worth
porting to CPU-only wasm, and what to change. The body mesh is central to this
project: the goal is fabric simulated over a body ahead of time, so accuracy matters
more than speed.

The findings come from reading the code and inspecting the example body mesh. The
original was never run, because it needs CUDA.

**Status:** steps 1 to 3 below are done, as the `mesh-bvh` collider in
`src/collider_mesh_bvh.c` (see `todo.md`). See "What was built" for how it differs
from the proposed design.

## Summary

- **Portable:** the contact code is three small constraint types, about 300 lines
  of CUDA. Nothing in it needs a GPU.
- **The BVH is the bulky part,** but most of that code exists to build the tree in
  parallel. A CPU version should be much shorter.
- **Don't copy it exactly:** it has no friction, moves pinned vertices, and can
  lose a vertex that gets below a flat face.
- **The example body isn't a closed mesh,** which affects how to tell inside from
  outside.
- **Recommendation:** start with a static mesh, vertex contacts only, using a
  nearest-triangle search with a fixed radius. Add edge contacts and motion later.

## How the original works

### Each frame

`SimulateSwift` in `src/pipeline/base/ClothSolverBase.cpp`:

1. Load the obstacle's new pose and rebuild the BVH around the old one.
2. Several times per frame (10 "collision passes" by default):
   - move the obstacle part of the way to its new pose;
   - push its surface out along the vertex normals by `bvh_tolerance` (3 mm);
   - refit the BVH and find new contacts.
3. In every solver iteration, apply the latest contacts after stretch, bending and
   attachments.

Finding contacts is expensive and applying them is cheap, so contacts are reused
between passes. The SMPL and GLTF examples use 4 substeps × 10 iterations, so
contacts are refreshed every 4 iterations.

### The three contact types

All are in `src/physics/pbd_collision/PBDCollision.cu`.

| Type | Finds | Correction |
|---|---|---|
| Vertex-face, discrete (`DCD::VFConstraint`) | The nearest triangle among those whose box contains the vertex | Push along the face normal to 1 mm above the face |
| Vertex-face, continuous (`CCD::RTConstraint`) | The first triangle crossed by the vertex's path during the substep | Push back to the face's plane |
| Edge-edge, discrete (`DCD::EEConstraint`) | The nearest obstacle edge to each cloth edge | Push both cloth vertices along the normal of one adjacent face |

- The discrete test handles resting contact. The continuous test catches vertices
  that would jump through a surface in one substep.
- Obstacle edges are shared by two triangles. "Representative triangles"
  (`src/physics/representative_triangle/RTriangle.cu`) give each edge to one of
  them, so it is tested once.
- With the 3 mm offset and the 1 mm gap, cloth rests about 4 mm from the mesh. The
  1 mm is hardcoded, which assumes the scene is in metres.

### The BVH

`src/physics/broad_phase/lbvh/BVH.cu` sorts triangles along a Morton curve and
builds a binary tree in parallel (Karras 2012). Queries walk the tree without a
stack, using "escape indices" that say where to go next when a box is missed.

When refitting, boxes only grow: each one covers the triangle's old position and
every position so far in the frame. This helps catch a moving obstacle that sweeps
over a slow vertex. The tree is rebuilt on the next frame.

## Problems to avoid in the port

### Confirmed in the code

1. **No friction against meshes.** None of the three types applies any. The
   `FRICTION` setting only affects self-collision. Cloth would slide off a mesh
   much more easily than off the MVP's sphere.
2. **Pinned vertices get pushed.** None of the three types checks `inv_mass`, so a
   pin touching the obstacle moves. Skip vertices with zero inverse mass.
3. **Candidates are silently dropped** after 256 per query. On a CPU, test each
   triangle as it is found, with no buffer.
4. **Some settings break the pass schedule.** The interval is
   `substeps × iterations / passes`, in whole numbers:
   - more passes than iterations gives an interval of 0, then a modulo by zero;
   - an uneven division gives extra passes. For example, 25 iterations and 10
     passes gives 13 passes, and the obstacle overshoots its target pose.
5. **The tolerance setting in the examples is ignored.** They spell it
   `BVH_TORLENCE`, but the parser reads `BVH_TOLERANCE`. This goes unnoticed
   because the value matches the default.
6. **A one-triangle obstacle** makes the BVH build read outside its arrays.

### Likely, but worth testing

7. **A vertex below a flat face can be lost.** The discrete test only looks at
   triangles whose box contains the vertex. For a face aligned with the axes, that
   box is about 3 mm thick and lies above the surface. Once a vertex starts a
   substep below it, the continuous test sees no crossing either.
8. **Wrong push direction near sharp edges.** When the nearest point is on an edge
   or corner, the face normal may give the wrong side. The usual fix is the
   angle-weighted normal of that edge or corner.
9. **Edge contacts can push sideways.** They use only one of the two adjacent
   faces, so cloth lying over a sharp rim may be pushed along the wrong one.

## The example body mesh

Measured in `examples/gltf/jqr_dance.glb`:

- **Size:** 17,036 triangles, 1.84 m tall.
- **Vertices aren't shared:** each triangle has its own three. Merging equal
  positions reduces 51,108 vertices to 9,011. Without this, no edge has a neighbour.
- **It has openings:** 800 of its 25,954 merged edges belong to only one triangle.
- **Otherwise clean:** no triangle collapses after merging, no edge has more than
  two triangles, and neighbouring triangles face consistently.

- **It is a robot** made of 85 overlapping parts, and all of them face outward.
- **Cloth can't reach the openings.** They are the ends of joints, such as knees, wrists
  and fingers, tucked inside the neighbouring part. Of the 800 vertices around them, only
  one isn't enclosed: a small notch at the base of the neck. This is for the original pose,
  the only one used.

## Options for wasm

| Option | Good for | Drawbacks |
|---|---|---|
| **A. BVH + nearest triangle** | Any mesh, including animated ones | Needs care with inside/outside |
| **B. Distance grid** computed once from the mesh | Fast, simple queries; fits the MVP's sphere code | Rigid objects only; loses detail smaller than a cell; needs a closed mesh, which the example body isn't; memory grows with the cube of the resolution |
| **C. Several spheres or capsules** | Very simple; enough for a rough body | Not a real mesh |

**Choose A.** It is closest and is the only one that leads to animated
bodies. B and C can be added later as other `Collider` types (see `api.md`).

## Proposed design

**Tree**
- Build top-down by splitting at the median of the longest axis. Reorder triangle
  indices, not the triangles.
- Store nodes in depth-first order: the left child is always the next node, and one
  "skip" index replaces the escape tables. Each node fits in 32 bytes (box, skip
  index, triangle index).
- With one triangle per leaf, the example body needs 34,071 nodes, or about 1.1 MB.

**Vertex contacts**
- The tree is the `mesh-bvh` collider, and contacts are the `body-contact`
  constraint. They only meet through `nearest` and `sweep`.
- Speed isn't critical, so search again in every iteration instead of reusing
  contacts. This also avoids problem 4.
- Search for the nearest triangle **within a radius**, instead of testing whether
  the vertex is inside a triangle's box. This addresses problem 7 up to the chosen
  depth, and makes a 3 mm surface offset unnecessary.
- Decide inside or outside using face, edge or corner normals (problem 8).
- Keep the continuous test for fast vertices.
- `src/constraint_body_contact.c` already does friction, the gap and the
  continuous test, for any collider. The mesh only has to provide `nearest` and
  `sweep`.

**Kernels to port nearly as they are**
- `NearestPoint`, `RayIntersect` and `ClosestPtSegmentSegment` in
  `src/math/BasicPrimitiveTests.cu`. They are plain arithmetic.
- In `RayIntersect`, the fixed `1e-6` threshold depends on triangle size, so very
  small triangles can be missed. Make it relative.

**Input checks**
- Triangles must all face outward. Inverted ones pull cloth in.
- Reject triangles with no area: their normal is undefined.
- Merge duplicate vertices at texture seams, or edge and corner normals will be
  wrong.

## What was built

- **Search order:** the tree keeps a small stack and looks in the nearer box first,
  instead of using skip indices. A close triangle found early rules out most of the rest.
- **Sides and corners** use the average normal of the triangles that meet there, weighted
  by angle at corners. Tests confirm that a single face's normal gets the side wrong.
- **Openings:** behind the rim of an opening, a point is neither inside nor outside, so the
  collider finds nothing there. Cloth isn't pulled through the hole.
- **Fast vertices:** the sweep reaches past each triangle by about 1/100,000 of its size,
  so that nothing slips between two triangles.
- **Input checks** are in `web/scene.js`. `mergeVertices()` in `web/mesh.js`
  merges duplicate vertices and removes triangles without area. **Nothing checks that
  triangles face outward.**
- **Checked:** 16,212 results on five shapes match a search over every triangle that uses
  different maths. The tests are in `test/mesh-collider.mjs`.

**Sharp corners used to poke through,** because only the cloth's vertices were kept
outside: a box's corners and edges showed between them. Step 5 below fixes it.

### Sharp edges and corners (step 5, done)

Part of `body-contact`, on by default, turned off with `edges: 0` (see `todo.md` and
`api.md`). Code: `src/sharp_contact.c`.

- **Two more kinds of contact:**
  - a cloth edge against a sharp edge of the body, like `DCD::EEConstraint`;
  - a cloth triangle against a corner of the body. A corner can poke up through the middle
    of one triangle without coming near any cloth edge, so edges alone miss it. 
- **Which edges are sharp:** those where the two faces meet at more than 30°, on the outside
  of the body. Their ends are the corners. On smooth parts, vertex contacts are enough. The
  rims of openings are skipped.
- **How it works:** at the start of each substep, a grid finds the cloth edges and
  triangles within `gap` + 1 cm of a sharp edge or corner. At each iteration, the closest
  point of the cloth is pushed out to the `gap`, with friction and the same gentle recovery
  as vertex contacts. The push is shared among the cloth's vertices by where that point is
  and by mass, so pinned vertices don't move.
- **Differences from edge contacts:**
  - the push uses the average normal of the edge's two faces, not one face's, which
    fixes problem 9 above;
  - outside the body, the cloth keeps the gap from the edge itself, which rounds it over
    the edge, instead of a fixed 1 mm along one face's normal;
  - friction.
- **A point is only pulled out if it is inside the body,** as the collider's nearest
  surface says. Without this check, cloth on the far side of a thin part of the body looked
  like it was behind an edge, and was pulled through: in the body demo, the cloth then cut
  through itself in thousands of places within 20 frames.
- **Bodies stay still:** the sharp edges and corners are found once, from each mesh
  collider's `surface`.

Places where the body pokes through the cloth (a body edge passes through a cloth
triangle), every 15 frames over 3 seconds, on a 0.5 m box with a 1 m cloth:

| Scene | `edges: 0` | `edges: 1` | Time per frame, 0 → 1 |
|---|---|---|---|
| Box, cloth 21×21 | 20 to 22 | 0 | 19 → 29 ms |
| Box turned so its edges cross the cloth's grid, cloth 21×21 | 26 to 32 | 0 | 21 → 36 ms |
| Same, cloth 41×41 | 52 to 64 | 0 | 90 → 136 ms |

In the test of the catch, a narrow spike under the middle of a large triangle, the tip goes
through without corner contacts and doesn't with them.

**In the body demos:** the main demo never had the body poking through, and still doesn't;
its recording changes slightly, and its first 20 frames take 18% longer. The pinned demo
had the body through the cloth in 23 places at frame 15, while it swings; now none.

**Limits:**
- A spike much thinner than the cloth's triangles can still get through when cloth slides
  off its tip: a fold can fall around it, with no cloth edge near it and the tip already
  past, deeper than `depth`. Seen with a 6 cm spike under 25 cm triangles.
- Edges between 0° and 30° count as smooth. A body with many slightly sharp edges, such as
  a coarse low-poly model, may need a lower threshold, which is a constant in the code.

## Steps

Steps 1 to 3 and 5 are done. Steps 4 and 6 aren't needed, because the body stays still.

| Step | Build | Done when |
|---|---|---|
| 1 | BVH and nearest-triangle search | Results match brute force on random points |
| 2 | Vertex contacts and friction, static mesh | Cloth on a sphere mesh settles close to where it does on the exact sphere |
| 3 | Continuous test | A fast vertex can't cross a thin plate in one substep |
| 4 | Rigid motion | A moving mesh pushes and carries the cloth |
| 5 | Edge contacts, and corners against cloth triangles | A cloth coarser than the obstacle doesn't sink over a cube's edges |
| 6 | Deforming mesh, refitting the tree | Refitted queries match a fresh tree |

Steps 1 to 3 are enough for the MVP's still body. An animated body needs step 6,
which also covers rigid motion, so step 4 can be skipped if bodies are always
animated.

## Open questions

- **How should cloth caught between body parts behave,** such as under an arm? Both
  surfaces push on it, and no position may satisfy both.
