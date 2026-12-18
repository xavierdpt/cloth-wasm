# To do

New items are added at the top of this file. When an item is done, it must be
referenced in the other `.md` files that it concerns.

- [x] **Better quality (step 7):** FEM strain, isometric bending and impact zones, each
  as its own constraint, used by the demos, and each easy to turn off. Done when each
  passes its own test and the demos show no new problem. See `after_mvp.md`, `api.md` and
  `mvp.md`.
- [x] **Sharp edges and corners:** keep a mesh body's sharp edges and corners out of the
  cloth, including a corner that pokes through the middle of a triangle, with a setting to
  turn it off. Done when a box no longer pokes through a coarse cloth. See
  `mesh_obstacles.md`, `api.md` and `mvp.md`.
- [x] **Long-range attachments:** the `long-range` constraint.
  Done when, at the same iteration count, a hanging cloth stretches less than without it,
  and no vertex ends a frame past its limit. See `after_mvp.md` and `api.md`.
- [x] **Untangling:**  intersection contour minimization, on by default
  with a setting to turn it off, and a warning whenever it acts that says how. Done when
  a bump pushed through a sheet comes back out. See `after_mvp.md` and `api.md`.
- [x] **Smaller body file:** keep only the shape of the example body, inside this project. Done
  when it gives the same recording as the original file. See `mvp.md`.
- [x] **MVP step 6:** the body mesh loaded from a GLB file. Done when the cloth drapes over
  the body in the three.js scene. See `mvp.md`, `mesh_obstacles.md` and `api.md`.
- [x] **MVP step 5:** the `mesh-bvh` collider. Done when it matches a brute-force search
  and replaces `sphere` with no change to the solver or constraints. See `mvp.md`,
  `mesh_obstacles.md` and `api.md`.
- [x] **Self-collision:** the `self-collision` constraint. Done when a draped cloth no
  longer cuts through itself. See `after_mvp.md` and `api.md`.
- [x] **Bending:** the `bend-xpbd` constraint. Done when flat cloth at rest doesn't move
  and a fold bends as much as its stiffness predicts. See `after_mvp.md` and `api.md`.
- [x] **MVP step 4:** recording files and three.js playback. Done when you can orbit
  around a cloth draped on a sphere. See `mvp.md` and `api.md`.
- [x] **MVP step 3:** the `sphere` collider and the `body-contact` constraint with
  friction. Done when no vertex ends up inside the sphere. See `mvp.md` and `api.md`.
- [x] **MVP step 2:** the `stretch-xpbd` constraint. Done when a hanging cloth keeps
  its edge lengths within a few percent. See `mvp.md` and `api.md`.
- [x] **MVP step 1:** the API, the `wasm` backend and the `xpbd` solver. Done when
  free fall is correct and pins don't move. See `mvp.md` and `api.md`.
