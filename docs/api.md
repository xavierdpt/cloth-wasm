# Cloth simulation API

**Goal:** simulate fabric falling over a still body mesh ahead of time, and save the
moving cloth as 3D geometry so that a three.js scene, a video or another tool can use it.
Simulation techniques can be swapped without touching the rest of the code.

**Status:** the MVP, bending, self-collision, untangling, long-range attachments,
contacts with sharp edges, FEM strain, isometric bending and impact zones are done (see
`todo.md`). They cover scene checking
(`web/scene.js`), the wasm backend (`web/wasm-backend.js`), the C interface
(`src/sim.h`), the `xpbd` solver, the `bend-xpbd`, `bend-isometric`,
`stretch-xpbd`, `stretch-fem`, `long-range`, `impact-zones`, `self-collision` and
`body-contact` constraints, the `sphere` and `mesh-bvh` colliders, recording files (`web/recording.js`) and the
three.js player (`web/three-player.js`). Not built yet: other
outputs. Bodies stay still, so moving colliders aren't planned; the interface leaves room
for them.

## Overview

The API has two levels:

1. **The portable level:** a scene goes in, a recording comes out. It is the same
   wherever the simulation runs.
2. **The plug-in level:** how techniques fit together inside one backend. Each
   backend has its own version.

```
scene ──> backend ──> recording ──> three.js scene, video, other outputs
             │
             ├─ browser or Node: wasm (first version)
             └─ server: GPU (later)
```

| Plug-in | Level | Answers | First version | Possible later versions |
|---|---|---|---|---|
| **Backend** | Portable | Where does the simulation run? | `wasm` | GPU server |
| **Output** | Portable | What is made from the recording? | three.js scene | video, OBJ sequence, GLB |
| **Solver** | Inside a backend | How does one frame advance? | `xpbd` | another time-stepping loop |
| **Constraint** | Inside a backend | How should the cloth's vertices move? | `bend-xpbd`, `bend-isometric`, `stretch-xpbd`, `stretch-fem`, `long-range`, `impact-zones`, `self-collision`, `body-contact` | strain limiting, contacts between cloth vertices and triangles |
| **Collider** | Inside a backend | Where is the body's surface? | `sphere`, `mesh-bvh` | distance grid, capsules |

Plug-ins never call each other by name. A contact constraint asks "what is the
nearest surface point?" and works with any collider that answers.

## The portable level

### Scene

Swapping a technique means changing a `type`. Swapping where it runs means changing
the backend.

```js
const scene = {
  version: 1,
  fps: 30,
  frameCount: 360,
  gravity: [0, -9.8, 0],
  cloth: { positions, triangles, pinned: [] },
  solver: { type: "xpbd", substeps: 50, iterations: 2, damping: 0.98 },
  colliders: [
    // body is { vertexCount, triangles, frames }, like a mesh in a recording.
    // frames holds its positions. The body stays still, so there is only one frame.
    { type: "mesh-bvh", ...body },
  ],
  constraints: [                        // applied in this order
    { type: "bend-xpbd", compliance: 0.3 },
    { type: "stretch-xpbd", compliance: 0 },
    { type: "long-range", stretch: 1.1 },  // only does something with pins
    { type: "impact-zones" },             // before self-collision: see Limits
    { type: "self-collision" },
    { type: "body-contact", gap: 0.004, friction: 0.3 },
  ],
};

const backend = await wasmBackend();    // later: gpuBackend(serverUrl)
const recording = await backend.simulate(scene, { onProgress, signal });
```

- **Characters:** `bodyFromObject(object)` in `web/body.js` turns a loaded three.js
  object into a `body`, in its current pose. `tools/record-body.mjs` shows how to use
  it with a GLB file in Node.
- **Body meshes** must have their duplicate vertices merged, and triangles facing
  outward. `mergeVertices(positions, triangles)` in `web/mesh.js` merges them and
  returns a `body` ready to use. The scene check reports duplicates, but not triangles
  that face inward.
- **A scene is only data:** plain values and typed arrays, with no functions or
  pointers. It can be sent to a Web Worker or a server, or saved to repeat a run.

The techniques built so far, with their defaults:

| Type | Settings |
|---|---|
| `xpbd` | `substeps` 50, `iterations` 2, `damping` 0.98 (speed lost per second) |
| `stretch-xpbd` | `compliance` 0 (metres per newton) |
| `stretch-fem` | `compliance` 0 (metres per newton, for each triangle's shape), `area` 0.43 (how much more a change of area resists than a change of shape; 0.43 is a Poisson's ratio of 0.3). Use instead of `stretch-xpbd` |
| `long-range` | `stretch` 1.1 (how far a vertex may get from a pin, as a multiple of the shortest path between them along the cloth; at least 1). Does nothing without pins |
| `bend-xpbd` | `compliance` 0.3 (radians per newton metre; lower is stiffer), `damping` 0.1 (how long a fold takes to open, in seconds) |
| `bend-isometric` | `compliance` 1 (about the same folds as `bend-xpbd`'s 0.3 on a square grid), `damping` 0.1. Use instead of `bend-xpbd`. Bends cloth back towards flat, so not for cloth whose rest shape is curved, such as a garment placed around a body |
| `impact-zones` | `gap` 0.001 (metres between the two sides after an impact, at most). Keeps the cloth from passing through itself within a substep |
| `self-collision` | `thickness` 0 (distance to keep between vertices; 0 means the average edge length), `friction` 0.1, `untangle` 1 (0 turns untangling off; see below) |
| `body-contact` | `gap` 0.004, `friction` 0.3, `depth` 0.05 (how deep a vertex can be and still get out), `edges` 1 (also keeps sharp edges and corners of mesh bodies out of the cloth; 0 turns that off, see `mesh_obstacles.md`) |
| `sphere` | `x`, `y`, `z` 0, `radius` 0.5 |
| `mesh-bvh` | no settings; takes `vertexCount`, `triangles` and `frames` |

### Backend

| Function | Purpose |
|---|---|
| `describe()` | Lists the supported solvers, constraints and colliders, with their settings and defaults. Colliders that need a mesh have `mesh: true` |
| `simulate(scene, options)` | Returns a promise for the recording. `onProgress` reports finished frames, `signal` cancels, and `onWarning` receives warnings (default `console.warn`) |

- **Everything is asynchronous,** even in the browser, so code written for wasm also
  works with a server.
- **Backends may support different techniques.** Asking for one that is missing
  fails before the simulation starts and names it. It is never replaced silently.
- **Unknown setting names are errors.** 
- **Warnings** tell you when a technique had to repair something, and how to turn it
  off. Each one is reported in full the first time, then once more at the end of the
  simulation with the number of frames and the total, so that it doesn't flood the
  console.

### Untangling

`self-collision` keeps the cloth from passing through itself, but can't undo it once it
has happened. Untangling does: once per frame, it finds every edge that passes through
a triangle and moves the vertices around them apart. It is ported from  Quality Mode (see `after_mvp.md`).

It is **on by default but new and little tested.** Whenever it acts, it warns:

```
cloth-wasm, frame 12: self-collision found 25 places where the cloth passes through
itself, and moved it to untangle them. Untangling is new and little tested: if the
cloth jumps or jitters, turn it off with { type: "self-collision", untangle: 0 } in the
scene's constraints.
```

If it couldn't undo every crossing by the end of the frame, a second warning says how
many are left. To turn it off:

```js
constraints: [ ..., { type: "self-collision", untangle: 0 }, ... ]
```

When the cloth isn't tangled, it changes nothing in the result and costs one search per
frame, 5 to 10% more time in the measured scenes. When it acts, it can make each frame several times slower.

### What the same scene means on different backends

A `type` name means the same technique, with the same settings and units, on every
backend. Results should **look alike, but won't be identical**: a GPU solves
constraints in a different order from a CPU, and small differences grow over time.

Compare backends with measurements, such as stretch, depth of penetration and resting
shape, not vertex by vertex.

## The recording

The recording is what every backend returns. Outputs read only
the recording and never call the simulation, so one slow simulation can feed many
outputs.

It holds 3D geometry, not images, so a three.js scene can light it, move the camera
around it and combine it with other objects.

In memory it is `{ version, fps, frameCount, meshes }`, where each mesh has a `name`,
a `vertexCount`, its `triangles`, and its `frames`: all positions, one frame after
another. The first frame is the starting shape. Backends return only the cloth; add
other meshes, such as the body, to show them too. Saved, it is two files:

- **`recording.json`**: format version, frames per second, frame count, and for each
  mesh its name, vertex count, triangle count and byte offsets.
- **`recording.bin`**: for each mesh, its triangles (`Uint32`), then its positions
  frame by frame (`Float32`, x y z). A mesh that never moves has one frame.

Details:

- **Axes and units** match three.js and glTF: metres, with Y up.
- **Normals** aren't stored. The viewer computes them from the positions.
- **Playback** copies a frame into the geometry's position attribute. Blending two
  neighbouring frames keeps motion smooth at any display rate.
- **Size:** 12 bytes per vertex per frame. A 5,000-vertex cloth for 12 seconds at
  30 fps takes about 22 MB. Storing 16-bit positions would halve that; do it when
  size becomes a problem.

```js
import { loadRecording } from "./three-player.js";

const player = await loadRecording("recording.json", { materials: { cloth: redFabric } });
scene.add(player.object); // an ordinary three.js Group
player.setTime(seconds);  // call from the scene's animation loop
```

**Why not GLB directly?** glTF has no simple way to store changing vertices. It
would need one morph target per frame, which is awkward for hundreds of frames.
GLB export can still be added as an output for other tools.

**Video** is made by playing the recording in a three.js scene one frame at a time
and encoding the images, so it needs no renderer of its own.

## The plug-in level: C interface

This is `src/sim.h`, used by the wasm backend. A backend's JS side
reads the scene, creates the plug-ins it names, and steps through the frames.

```c
#pragma once
#include <stddef.h>
#include <stdint.h>

typedef struct { float x, y, z; } Vec3;

/* ---- Shared data ---- */

/* Vertices that share a position must already be merged. */
typedef struct {
    uint32_t vertex_count, triangle_count;
    const Vec3 *positions;
    const uint32_t *triangles; /* 3 per triangle, facing outward */
} Mesh;

typedef struct {
    uint32_t count;
    Vec3 *x0;              /* position at the start of the substep */
    Vec3 *x;               /* position being solved */
    Vec3 *v;               /* velocity */
    const float *inv_mass; /* 0 means pinned */
} Particles;

typedef struct {
    float dt; /* length of a substep, in seconds */
    uint32_t substep, substeps;
    uint32_t iteration, iterations;
} Step;

/* A setting. A type's settings reach it as an array of floats, already checked, in
 * the order the type declares them. */
typedef struct {
    const char *name;
    float value;    /* default */
    float min;      /* smallest value allowed */
    uint32_t whole; /* 1 if it must be a whole number */
} Param;

/* ---- Collider: where is the body's surface? ---- */

typedef struct {
    Vec3 point;     /* nearest point, or point of impact, on the surface */
    Vec3 normal;    /* unit length, pointing out of the body */
    Vec3 motion;    /* how far this surface point moved during the substep */
    float distance; /* nearest: negative inside the body. sweep: from the start */
} Hit;

typedef struct {
    const char *name;
    const Param *params;
    uint32_t param_count;

    /* mesh is NULL for shapes such as spheres. It is only valid during this call, so
     * copy what you need. Returns NULL on failure. */
    void *(*create)(const Mesh *mesh, const float *params);
    void (*destroy)(void *self);

    /* Once per frame: the body's vertices at its end. The previous call gives
     * the start. Optional: NULL if this collider can't change shape. */
    void (*move)(void *self, const Vec3 *positions);
    /* Once per substep: the part of the frame it covers, from 0 to 1.
     * Optional: NULL if this collider never moves. */
    void (*seek)(void *self, float start, float end);

    /* Both return 1 and fill *hit, or return 0 if nothing is found.
     * nearest: the closest surface point within radius, from inside or outside.
     * sweep: where a path first enters the body; leaving it doesn't count. */
    int (*nearest)(const void *self, Vec3 point, float radius, Hit *hit);
    int (*sweep)(const void *self, Vec3 from, Vec3 to, Hit *hit);

    /* Optional: the current triangles, for techniques that need them, such as
     * edge contacts. NULL if this collider isn't a mesh. */
    const Mesh *(*surface)(const void *self);
} ColliderType;

typedef struct { const ColliderType *type; void *self; } Collider;

/* ---- World: everything a technique can see ---- */

typedef struct {
    Particles cloth;
    Mesh rest; /* the cloth's original shape */
    const Collider *colliders;
    uint32_t collider_count;
    /* Tells the user something they should know, such as a technique repairing a
     * problem. message must stay valid; each %u in it is replaced by count. Call it at
     * most once per frame for each message. */
    void (*warn)(const char *message, uint32_t count);
} World;

/* ---- Constraint: how should the vertices move? ---- */

typedef struct {
    const char *name;
    const Param *params;
    uint32_t param_count;

    void *(*create)(const World *world, const float *params);
    void (*destroy)(void *self);

    /* All optional. Each call handles the whole cloth. */
    void (*begin)(void *self, World *world, const Step *step); /* each substep */
    void (*solve)(void *self, World *world, const Step *step); /* each iteration */
    void (*end)(void *self, World *world, const Step *step);   /* each substep */
} ConstraintType;

typedef struct { const ConstraintType *type; void *self; } Constraint;

/* ---- Solver: how does one frame advance? ---- */

typedef struct {
    const char *name;
    const Param *params;
    uint32_t param_count;
    void (*step)(World *world, const Constraint *constraints, uint32_t count,
                 const float *params, Vec3 gravity, float frame_dt);
} SolverType;

/* ---- Registry: the only file to edit when adding a technique ---- */

extern const ColliderType *const collider_types[];     /* each ends with NULL */
extern const ConstraintType *const constraint_types[];
extern const SolverType *const solver_types[];
```

### What the `xpbd` solver does

```
for each substep:
    seek every collider
    predict x from x0, v and gravity
    begin every constraint
    for each iteration:
        solve every constraint, in order
    end every constraint
    add the constraints' corrections to v, apply damping, copy x to x0
```

### Adding a technique

Write one file and add one line to the registry. This is a complete constraint:

```c
#include <float.h>
#include "sim.h"
#include "alloc.h"

/* Keeps the cloth above a height. */
typedef struct { float height; } Floor;

static void *floor_create(const World *world, const float *params) {
    (void)world;
    Floor *self = wasm_alloc(sizeof *self);
    if (self) self->height = params[0];
    return self;
}

static void floor_solve(void *data, World *world, const Step *step) {
    const Floor *self = data;
    Particles *p = &world->cloth;
    (void)step;
    for (uint32_t i = 0; i < p->count; i++)
        if (p->inv_mass[i] > 0 && p->x[i].y < self->height) p->x[i].y = self->height;
}

static const Param floor_params[] = {{"height", 0, -FLT_MAX, 0}};

const ConstraintType floor_constraint = {
    .name = "floor",
    .params = floor_params,
    .param_count = 1,
    .create = floor_create,
    .destroy = wasm_free,
    .solve = floor_solve,
};
```

### How this relates to a GPU backend

A GPU backend would **not** implement this header. It relies on one processor calling
functions with pointers, such as `nearest` for each vertex. A GPU runs one kernel over
all vertices, with data in its own memory.

What carries over is the structure: the same technique names, the same split into
solver, constraints and colliders, and the same order of phases.  CUDA code
is the natural starting point for those kernels.

This C code can also be compiled for a server's CPU. To keep that possible, only the
allocator and the exported functions may contain anything specific to wasm.

## Rules for plug-ins

1. **Pinned vertices don't move.** Only the solver or the caller may move them.
2. **Constraints change `x` only,** not `v` or `x0`. The solver works out velocities afterwards.
   The one exception is untangling, which moves `x0` along with `x` so that its repairs
   add no speed.
3. **No hidden inputs.** No clock and no unseeded randomness: the same input on
   the same backend must give the same recording.
4. **Allocate in `create`, free in `destroy`.** If `create` fails, it frees what it
   allocated and returns NULL.
5. **Units are metres, seconds and kilograms,** with Y up. For now every free vertex
   weighs 1 kg, so a compliance above 0 gives different results on a
   finer mesh. Adding a fabric weight to the scene would fix that.

## Tests

Every backend runs the same small set of scenes, checked by measurements: free fall,
a hanging cloth, and a cloth on a sphere. These tests use only the portable level.

Inside the wasm backend, the same tests run on every registered type, so a
replacement is checked automatically:

- **Constraints:** pinned vertices stay put, results stay finite, and two runs give
  identical results.
- **Colliders:** on random points, a sphere mesh gives nearly the same answers as
  the exact sphere, and `mesh-bvh` matches a brute-force search.
- **Solvers:** free fall matches the exact solution within a tolerance.

## Where  techniques fit

| technique | Plug-in | Uses |
|---|---|---|
| Stretch, dihedral bending | Constraint | `solve` |
| Long-range attachments | Constraint (`long-range`) | `solve` |
| Binding to the body | Constraint | `solve` |
| Self-collision with a spatial hash | Constraint | `begin` finds neighbours, `solve` separates them |
| Vertex contacts with the body | Constraint | `nearest` and `sweep` |
| Edge contacts with the body | Constraint | `surface` |
| FEM strain, isometric bending (Quality Mode) | Constraint (`stretch-fem`, `bend-isometric`) | `solve` |
| Repulsion (Quality Mode) | Constraint | `begin`, `solve` |
| Impact zones (Quality Mode) | Constraint (`impact-zones`, cloth against itself only) | `end` |
| Untangling (Quality Mode) | Inside `self-collision` | `end`, once per frame |
| BVH | Collider | all |
| Sphere, plane and cube shapes | Collider | `nearest`, `sweep` |
| `SimulateSwift`, `SimulateQuality` loops | Solver | both follow the loop above |

So Quality Mode's techniques can be added later without changing the interface.

## Limits

- **Implicit solvers don't fit as they are.** They need forces and their
  derivatives, not position corrections. They would need a new kind of constraint
  as well as a new solver.
- **Cloth that changes topology** (tearing, remeshing) isn't supported, because
  the vertex count is fixed.
- **Order matters.** Constraints run one after another, so later ones win. Use bending,
  stretch, long-range, impact zones, self-collision, then body contact. Bending after stretch can make stiff cloth
  unstable. Impact zones must come before self-collision: both act at the end of the
  substep, and untangling would otherwise see, and move, crossings that impact zones are
  about to prevent, which lets the cloth through.
- **No separate plug-in for neighbour search yet.** It stays inside self-collision
  until a second technique needs it.
