# MVP path

**Goal:** a square cloth falls onto a still body mesh. The simulation runs ahead of
time in wasm on the CPU, and the result plays back as 3D geometry in a three.js
scene.

**Priorities:**

1. Clear interfaces, so techniques can be swapped later, and so the simulation can
   later run on a GPU server. See `api.md`.
2. Believable results. Simulating in real time is not a goal.
3. Few features.

**Constraint:** the MVP runs in wasm only, in the browser or in Node. Anything that
requires CUDA or a GPU for simulation is ported to plain wasm. The code is freestanding C17, built
with clang. three.js is used only to display the result, and is the only new
dependency.

## Why start from Swift Mode

- **Small core:** it needs only a few short kernels. Quality Mode adds FEM, impact
  zones and untangling, which is thousands of lines of CUDA.
- **Simpler on a CPU:** constraints can be solved one after another, so graph
  coloring, atomics and the `thrust` library all go away.
- **Not a dead end:** Quality Mode's techniques fit the same interface and can be
  added one at a time.

## MVP steps

| Step | What to build | Ported from | Done when |
|---|---|---|---|
| 1 | The API, the `wasm` backend and the `xpbd` solver | `SimulateSwift`, `PredictPositions`, `Finalize` | Free fall is correct and pins don't move |
| 2 | `stretch-xpbd` constraint | `SolveStretch_Kernel` | A hanging cloth keeps its edge lengths within a few percent |
| 3 | `sphere` collider and `body-contact` constraint with friction | `SDFCollider::ComputeSDF`, `ComputeFriction` | No vertex ends up inside the sphere |
| 4 | Recording and three.js playback | new code | You can orbit around a cloth draped on a sphere |
| 5 | `mesh-bvh` collider | `BVH.cu`, `BasicPrimitiveTests.cu`; see `mesh_obstacles.md` | It replaces `sphere` with no change to the solver or constraints |
| 6 | Body mesh loaded from a GLB file | new code | The cloth drapes over the body in the three.js scene |

Step 4 comes early so that problems can be seen. Step 5 is the real test of the API.

**Test body:** `examples/gltf/jqr_dance.glb`, in its original pose. It is 1.84 m tall
with 17,036 triangles. Its vertices are stored separately for each triangle, so they
must be merged first: 51,108 become 9,011.

Source files in the other repository:

- `src/pipeline/base/ClothSolverBase.cpp`: `SimulateSwift`
- `src/physics/ClothSolverHelper.cu`: `PredictPositions`, `Finalize`, `ComputeFriction`
- `src/physics/dynamics/BasicSolverHelper.cu`: `SolveStretch_Kernel`
- `physics/sdf/SDFCollider.cuh`: `ComputeSDF`
- `src/physics/broad_phase/lbvh/BVH.cu` and `src/math/BasicPrimitiveTests.cu`

## After the MVP

Bending, self-collision, untangling, long-range attachments, contacts with sharp edges
and the rest of step 7 (FEM strain, isometric bending, impact zones), which are already done,
then video output and real garments. The body stays still. See `after_mvp.md`.

## Findings in the original code

- **SDF colliders look unused:** they are collected (`UpdateColliders`), but
  nothing was found that applies them to the cloth. Step 3 reuses their maths;
  calling it from the solver loop is new.
- **The bend solver looks wrong:** it measures the rest angle one way and the
  current angle another. The port uses a new one. Details are in `after_mvp.md`.
- **Iteration count:** the built-in default is 1 substep × 200 iterations, and the
  Swift Mode examples use 4 × 10. The port uses 50 × 2, based on the measurements
  above.

## Status

- **Step 1 is done** (see `todo.md`): scenes run in Node and in Chromium. After one
  second, free fall is within 1.6 cm of the exact 4.9 m with 10 substeps per frame,
  and 0.8 cm with 20. Pinned vertices don't move. Run the tests with
  `make test`.
- **Step 2 is done** (see `todo.md`): with the default settings, a 1 m cloth of
  21×21 vertices hanging from two corners never stretches any edge by more than 2.3%.
- **Step 3 is done** (see `todo.md`): a cloth dropped on one or two spheres drapes
  over them, and every vertex stays 4 mm from the surface, the default gap. Friction
  holds a vertex on slopes up to the expected angle.
- **Step 4 is done** (see `todo.md`): the sphere scene is simulated, saved and shown in
  a three.js page where you can orbit, play and pause. To see it, run
  `make web/recordings/sphere.json`, then `make serve`, and open
  <http://127.0.0.1:8000/viewer.html?recording=recordings/sphere.json>. The 4-second recording, with 101×101 vertices, takes 15 MB and about
  40 seconds to simulate.
- **Bending and self-collision are done early** (see `todo.md`), because without them
  folds collapsed into sharp creases and the cloth passed through itself. They needed no
  change to the C interface or the solver. Details and measurements are in
  `after_mvp.md`. The tables below were measured without them.
- **Step 5 is done** (see `todo.md`): cloth drapes over a mesh sphere, a ring and a box,
  and every vertex stays 4 mm from the surface, as on the exact sphere. Switching
  from `sphere` only changes the scene. The solver and the constraints stayed the same.
- **Known flaw, now fixed:** a sharp corner, such as a box's, could poke through between
  the cloth's vertices. Contacts with sharp edges and corners fix it: see below and
  `mesh_obstacles.md`.
- **Step 6 is done** (see `todo.md`), **so the MVP is complete:** `make serve` now
  shows a 1.4 m cloth falling over the example body. The first run simulates it, which
  takes about 3 minutes for 5 seconds of motion; the recording takes 19 MB.
  - At the 8 moments checked, no vertex was inside the body and the cloth never cut
    through the body or itself.
  - The worst single edge stays stretched by 11%, because the head carries almost the
    whole cloth. More substeps should reduce that.
- **The demo uses a small copy of the body** (see `todo.md`): `models/robot.glb` holds
  only the shape of `jqr_dance.glb`, with duplicate vertices merged: 0.2 MB instead of
  11.5 MB. It was made with `tools/extract-body.mjs` and gives the same recording. It
  has no skeleton or animation, because only a still body is needed.
- **Untangling is done** (see `todo.md`): it is part of `self-collision`, on by default
  and little tested, and warns whenever it acts. The demo recording is unchanged, because
  the cloth never gets tangled. Details are in `after_mvp.md`.
- **Long-range attachments are done** (see `todo.md`): the `long-range` constraint. It
  changes nothing without pins, so the main demo is unchanged. On the pinned body demo, the
  worst edge stretches by about 20% instead of up to 45%. Details are in `after_mvp.md`.
- **Sharp edges and corners are done** (see `todo.md`): `body-contact` keeps them out of
  the cloth, on by default, turned off with `edges: 0`. On a box, the body poked through a
  coarse cloth in 20 to 64 places; now none. Details are in `mesh_obstacles.md`.
- **Step 7 of `after_mvp.md` is done** (see `todo.md`): FEM strain, isometric bending and
  impact zones, each its own constraint. The demos use all three; each can be turned off
  with `--off` or `OFF=`. The pinned demo's worst stretch drops from about 20% to 15%, and
  the main demo takes about 40% longer. Details are in `after_mvp.md`.
- **Next:** choose from `after_mvp.md`. Video output and real garments come first there.

### Measured: substeps matter more than iterations

Worst stretch of any edge after 5 seconds, for a 1 m cloth hanging from two corners.
The three middle rows do the same amount of work.

| Substeps × iterations | 31×31 vertices | 51×51 vertices | Time per frame (51×51) |
|---|---|---|---|
| 4 × 10 | 66% | 271% | 6 ms |
| 10 × 10 | 13.8% | 52% | 16 ms |
| 20 × 5 | 7.3% | 30% | 16 ms |
| **50 × 2 (our default)** | 3.1% | 12.8% | 16 ms |
| 100 × 1 | 1.7% | 15.8% | 17 ms |

These are at 30 frames per second. The worst stretch is next to the pins; the average
at 50 × 2 is about 0.2% or less. Finer cloth needs more substeps.

**Upper limit:** stay below about 3,000 substeps per second (100 per frame at 30 frames
per second). Beyond that, rounding adds drag to sliding contacts: a frictionless
vertex was 0.8% too slow at 5,000 and 4% at 10,000. Going further would need
double-precision numbers.

### Measured: cost of a mesh body

Time per frame with bending, self-collision and the default settings, during the first
second of a drape on a sphere of 0.3 m radius:

| Cloth vertices | Exact sphere | Mesh, 960 triangles | Mesh, 17,108 triangles |
|---|---|---|---|
| 61×61 | 144 ms | 289 ms | 456 ms |
| 101×101 | 441 ms | 802 ms | 1,279 ms |

The last column is about the size of the example body. At 101×101, a 4-second recording
would take about 2.5 minutes.

### Measured: cloth draped on a sphere

A 1 m cloth on a sphere of 0.3 m radius, after 5 seconds with the default settings:

| Vertices | Time per frame | Worst stretch | Closest edge midpoint to the surface |
|---|---|---|---|
| 31×31 | 8 ms | 2.7% | 3.1 mm |
| 51×51 | 24 ms | 2.7% | 3.7 mm |
| 101×101 | 96 ms | 4.2% | 3.9 mm |
