# after the MVP

This follows `mvp.md`. It assumes the interfaces in `api.md`, stretch, contacts with
a still body mesh, and a recording that plays in a three.js scene.

Each step is a new plug-in, so it can be added or swapped on its own. The order
favours what improves the visible result most. Simulation doesn't need to run in real
time. It stays in wasm until step 8. Steps 1, 2 and 5 are done, step 3
isn't needed, and step 7 is done: every technique in its table.

## 1. Bending (done)

The `bend-xpbd` constraint gives smooth folds instead of sharp creases. Done before MVP
step 5 (see `todo.md`). Code: `src/constraint_bend_xpbd.c`.

- **Replaces:** `SolveBend_Kernel` in `src/physics/dynamics/BasicSolverHelper.cu`. It was
  rewritten, not ported, because the original has problems:
  - it measures the rest angle and the current angle differently;
  - it treats every angle above 90° as 90°.
- **How it works:** one signed angle for each pair of triangles that share an edge. It
  works from -180° to 180° and for cloth that starts folded.
- **Put it before `stretch-xpbd` in the scene.** Bending slightly changes edge lengths. If
  stretch doesn't correct them in the same substep, stiff cloth gains energy: in the
  other order, some settings threw the cloth off the sphere.
- **`damping` matters too.** Without it, very stiff cloth never settles. The default is 0.1.
- **Checked:** cloth at rest doesn't move, flat or folded. A hinge loaded with a weight
  turns by the exact angle, within 0.0002 rad at 10 substeps per frame. At the default 50,
  rounding adds up to 0.4°.

## 2. Self-collision (done)

The `self-collision` constraint keeps the cloth from passing through itself. Done before
MVP step 5 (see `todo.md`). Code: `src/constraint_self_collision.c`.

- **Replaces:** `src/physics/broad_phase/spatial_hash/SpatialHashGPU.cu` and
  `CollideParticles_Kernel` in `src/physics/ClothSolverHelper.cu`.
- **How it works:** vertices are small balls that can't overlap. Vertices that start out
  closer than the thickness ignore each other, as in the original.
- **Differences:**
  - there is no limit of 64 neighbours;
  - the neighbour list is rebuilt when vertices have moved enough, not every 3 substeps;
  - the default thickness is the average edge length.

Places where the cloth cuts through itself after 4 seconds, for a 1.2 m cloth on a sphere
of 0.3 m radius, with the default settings:

| Vertices | Neither | Bending only | Both | Time per frame, neither → both |
|---|---|---|---|---|
| 31×31 | 327 | 0 | 0 | 8 → 27 ms |
| 61×61 | 1,809 | 16 | 0 | 33 → 119 ms |
| 101×101 | 4,503 | 1,269 | 0 | 92 → 345 ms |

**Limits:**

- It can't guarantee that cloth never passes through itself, for example if it moves
  very fast or is badly stretched.
- Layers stay about one edge length apart: 12 mm for the 101×101 demo. Thinner folds need
  a finer mesh, or contacts between vertices and triangles (step 7).

## 3. Animated body (not needed)

**Decided:** the body stays still, so this step is dropped. If that changes,
`mesh_obstacles.md` describes how a mesh collider can follow a moving body, and
`examples/gltf/jqr_dance.glb` has a skeleton and a 12-second dance.

## 4. Video output

- **Build:** play the recording in a three.js scene one frame at a time, save each
  image, and encode them with `ffmpeg`. It is already installed here, with H.264.
- **Watch:** step by frame number, not by the clock, or frames will be dropped or
  repeated.
- **Done when:** the video has exactly the expected number of frames.

## 5. Long-range attachments (done)

The `long-range` constraint keeps every vertex within a limit of each pin, so hanging cloth
stretches much less with few iterations (see `todo.md` and `api.md`). Code:
`src/constraint_long_range.c`.

- **Replaces:** `SolveGeodesicLRA_Kernel` in
  `src/physics/dynamics/LongRangeAttachments.cu`, and the shortest paths of
  `src/utils/Geodesic.cpp`.
- **How it works:** when the simulation starts, shortest paths along the edges from each
  pin (Dijkstra) give one limit for each pair of a pin and a vertex: the path's length ×
  `stretch`, 1.1 by default. At each iteration, a vertex further than its limit from a pin
  is pulled straight back onto it.
- **Differences:** vertices that a pin can't reach, such as those of a separate piece,
  get no limit. The Euclidean variant is left out: its call is commented out in the
  original.
- **Cost:** memory and time grow with pins × vertices. Two pinned corners of a 101×101
  cloth make 20,000 pairs, and add about 6% per frame. A whole pinned edge would make a
  million: if that is ever needed, keep only the nearest few pins for each vertex.
- **In the demos:** `tools/common.mjs` lists it after `stretch-xpbd`. The main demo has no
  pins, so its recording is byte for byte the same.

Worst edge stretch of a 1 m cloth hanging from two corners, over 5 seconds, without and
with attachments:

| Vertices | Substeps × iterations | Without | With | Time per frame |
|---|---|---|---|---|
| 21×21 | 50 × 2 | 2.3% | 2.3% | 2.6 → 2.7 ms |
| 51×51 | 50 × 2 | 32.6% | 12.6% | 16.3 → 17.3 ms |
| 51×51 | 4 × 10 | 545% | 38.5% | 6.4 → 6.9 ms |
| 101×101 | 50 × 2 | 174% | 23.8% | 64.9 → 68.7 ms |

On the pinned body demo (`make web/recordings/body-pinned.json`), the worst edge
stretches by 20% to 21.5% between frames 30 and 150, instead of 36% to 45%. The pinned
corners still don't move, and the cloth never cuts through itself.

**Why some stretch remains:** the limits are on distances from the pins, not on each
edge. An edge can still stretch if the cloth between it and the pin is slack, and
`self-collision` and `body-contact`, which run afterwards, can push vertices past their
limits.

## 6. Real garments

Replaces the square cloth.

- **Build:** load garment meshes from OBJ or GLB, already placed around the body.
- **Watch:** polygons need splitting into triangles, OBJ indices can be negative,
  and duplicate vertices must be merged.
- **Done when:** a garment such as a skirt stays on the body.

## 7. Better quality

Choose based on what looks wrong in real results:

| Problem seen | Technique to try |
|---|---|
| Fabric sinks over sharp edges | Edge contacts: **done**, with corners too, see `mesh_obstacles.md` |
| Stretching looks unrealistic | FEM strain (`src/physics/dynamics/FEMHelper.cu`): **done**, see below |
| Folds look unrealistic | Isometric bending (same file): **done**, see below |
| Cloth passes through itself | Impact zones (`src/physics/impact_zone/`): **done**, see below |
| Cloth stays tangled | Untangling (`src/physics/icm/`): **done**, see below |

Before these, try more substeps: it needs no new code, and time isn't critical.

### In the demos, and how to turn them off

The recording scripts (`tools/common.mjs`) use the three newer techniques by default:
`bend-isometric` instead of `bend-xpbd`, `stretch-fem` instead of `stretch-xpbd`, and
`impact-zones`. Each can be turned off if it misbehaves or costs too much:

- **Recording scripts:** `--off=impact-zones,stretch-fem,bend-isometric`, or any of
  them. The older technique takes over for the first two.
- **Make:** `make -B web/recordings/body.json OFF=impact-zones`.
- **Scenes:** they are ordinary constraints, so swap the `type` or leave it out.

On the body demos (101×101 vertices, 5 seconds), measured every 15 frames:

| Demo | Techniques | Cuts through itself | Body pokes through | Worst stretch, frames 30 to 150 | Time |
|---|---|---|---|---|---|
| Main | older | 0 | 0 | 11.3% to 11.7% | about 3 min |
| Main | newer | 0 | 0 | 10.8% to 11.5% | 4 min 18 s |
| Pinned | older | 0 | 0 | 19.4% to 21.4% | |
| Pinned | newer | 0 | 0 | 14.0% to 15.5% | 3 min 17 s |

No warnings, and the pinned corners don't move. The time comes from impact zones: during
the first second, they add about 50% per frame, `bend-isometric` saves about 9%, and
`stretch-fem` costs the same as `stretch-xpbd`. Impact zones change nothing visible here,
because self-collision already keeps these cloths apart: they are a safety net, and the
first to turn off if time matters.

### FEM strain (done)

The `stretch-fem` constraint resists stretching, shearing and change of area inside each
triangle. Code: `src/constraint_stretch_fem.c`.

- **Replaces:** `SolveStrain_Kernel` in `src/physics/dynamics/FEMHelper.cu`, a
  Saint Venant-Kirchhoff material.
- **Differences:**
  - the same in every direction: the original's separate stiffness along x and y is
    measured along each triangle's first edge, which points anywhere;
  - XPBD with a compliance, so the result doesn't depend on the number of iterations. The
    original projects the energy straight to zero, so its stiffness values only set
    ratios. A soft cloth stretched 104.2%, 103.3% and 103.4% with 1, 2 and 8 iterations.
- **Measured:** worst stretch of a cloth hanging from two corners, over 5 seconds, against
  `stretch-xpbd`: 1.5% instead of 2.2% at 21×21, and 23.5% instead of 32.7% at 51×51, at
  50 × 2. Same time. On a sphere drape it was slightly worse, 2.6% instead of 1.8%.

### Isometric bending (done)

The `bend-isometric` constraint resists bending with the energy of a flat elastic shell.
Code: `src/constraint_bend_isometric.c`.

- **Replaces:** `SolveIsometricBending_Kernel` in the same file, after Bergou et al.
  (2006).
- **How it works:** for each pair of triangles, a weighted sum of their four vertices,
  with weights fixed at the start, is zero when flat and grows with the angle. That
  vector is the constraint. It is linear, so it needs no angle and one step solves it.
- **Differences:** the constraint is that vector, not the energy, whose push fades with
  the square of the angle; damping as in `bend-xpbd`.
- **Measured:** a hinge turns by the exact angle within 0.00004 rad. On a 41×41 drape, the
  whole frame takes 31 ms instead of 52 ms with `bend-xpbd`, with the same result.
- **Limit:** it bends cloth back towards flat. Real garments, whose rest shape wraps
  around the body (step 6), need `bend-xpbd`.

### Impact zones (done, on in the demos, the first to turn off)

The `impact-zones` constraint keeps the cloth from passing through itself during each
substep, whatever self-collision misses. Code: `src/constraint_impact_zones.c`.

- **Replaces:** `src/physics/impact_zone/` (`CollisionStep` in `Entry.cu`), after
  Harmon et al. (2008).
- **How it works:** at the end of each substep, each vertex against each triangle, and
  each edge against each edge, is followed along its straight path. Where they meet, an
  impact keeps the two sides apart along that moment's normal. All impacts are solved
  together, moving the vertices as little as possible, then the paths are checked again,
  for up to 100 rounds. If some remain, their vertices stay where they started the
  substep, with a warning.
- **Differences:**
  - it runs each substep, not each frame, and asks for a gap no larger than the two sides
    had at the start, so that impacts never throw the cloth apart;
  - Hildreth's method instead of an augmented Lagrangian per zone: same result, and zones
    don't need finding;
  - paths are checked in double precision, and only real crossings count;
  - only the cloth against itself; a grid replaces the BVH, and nearby pairs are listed
    again only when a vertex has moved a quarter of an edge.
- **Measured** on a 41×41 drape on a sphere:

| Self-collision | Impact zones | Cuts through itself, frames 10 to 120 | Time per frame |
|---|---|---|---|
| None | Off | 202 to 528 | 45 ms |
| None | On | 0 | 156 ms |
| Default | Off | 0 | 55 ms |
| Default | On | 0 | 97 ms |
| Thickness 3 mm | Off | 25 to 298 (untangling acts) | 478 ms |
| Thickness 3 mm | On, listed before it | 0 (untangling never acts) | 164 ms |

- **Order:** list it before `self-collision`. Listed after, untangling saw crossings that
  impact zones were about to prevent, moved the cloth, and let 18 to 37 through.
- **Limits:** it can't untangle cloth that is already tangled, only keep it from getting
  so. It is expensive: about +45% on the body demo, for no visible change there.

### Untangling (done, on by default, little tested)

Part of `self-collision`, on by default, turned off with `untangle: 0` (see `todo.md` and
`api.md`). It warns whenever it acts, with instructions to turn it off. Code:
`src/untangle.c`.

- **Replaces:** `src/physics/icm/`, the version that `GIADetangleStep` in
  `src/pipeline/base/ClothSolverBase.cpp` uses. It is off by default.
- **How it works:** each edge that passes through a triangle gives a direction that
  shortens the line where the two layers meet. Crossings linked through their vertices
  form one tangle and all move along the tangle's summed direction, by at most 0.1 mm per
  iteration, for up to 100 iterations per frame.
- **Differences:**
  - it runs once per frame instead of once per substep;
  - a grid replaces the BVH, and crossings are found again at every iteration;
  - tangles are found with a union-find instead of a flood fill on one GPU thread with
    a fixed stack;
  - the original drops a term of the direction whenever the edge points away from the
    triangle's normal; here the test uses the absolute value;
  - its moves add no speed: it moves `x0` along with `x`.
- **Limits:**
  - It can only shorten a closed loop, such as a bump poking through a layer. A cut that
    runs off the cloth's border can't be shortened by small moves, so it stays: the
    directions along a straight cut add up to zero.
  - Cloth whose rest shape is already tangled jitters: the other constraints pull it
    back through every frame, and untangling pushes it out again at the end.
  - Stopping early when the iterations stop helping made it useless: progress is slow
    and uneven from one iteration to the next.

Measured on a 41×41 cloth draped on a sphere for 4 seconds, with `bend-xpbd` at compliance
10:

| Self-collision | Untangling | Crossings, frames 30 to 120 | Fastest vertex at the end | Time per frame |
|---|---|---|---|---|
| Default thickness | Off | 0 | 0.02 m/s | 52 ms |
| Default thickness | On | 0, and never acts | 0.02 m/s | 56 ms |
| Thickness 3 mm, so some cloth gets through | Off | 363 to 472 | 0.01 m/s | 63 ms |
| Thickness 3 mm | On | 133 to 254 | 0.07 m/s | 481 ms |

In the test scene, a bump through a sheet, every crossing is gone after the first frame.
The body demo (`make serve`) never gets tangled: its recording is byte for byte the same
as without untangling, and takes as long.
**Next, if real garments get tangled:** check whether it helps on them, and make it
cheaper when it acts, for example by searching only around the tangles.

## 8. Simulation speed and GPU server

Only needed if waiting for results slows down the work. From least to most effort:

1. **Run several simulations at once,** in separate Web Workers or processes.
2. **SIMD** in the wasm backend.
3. **GPU server:** a second backend that takes the same scenes and returns the same
   recording format.
   - **Build:** kernels for each technique, plus a service that accepts scenes,
     reports progress and can cancel.
   - **Start from:** CUDA code, with the problems listed in these
     documents fixed. Keep its graph coloring, which a GPU needs.
   - **Watch:** access control, upload size limits and server cost.
   - **Done when:** it passes the shared test scenes in `api.md`, and changing the
     backend needs no other change.

## Not planned

| Feature | Why |
|---|---|
| Real-time simulation | Results are recorded ahead of time |
| SMPL bodies | Needs separately licensed model files; possible later as another body loader |
| Alembic export | Heavy native dependency; the recording replaces it |
| The original OpenGL interface | three.js replaces it |

## Open questions

- Which garments and bodies should the final scenes use?
- How long are the recordings, and how large a download is acceptable for three.js?

