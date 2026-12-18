# cloth-wasm

Simulates fabric falling over a still body, ahead of time, and plays the result as 3D
geometry in a three.js scene. The simulation is written in C, compiled to WebAssembly,
and runs in Node or in the browser.

## Try it

You need `clang-18`, `wasm-ld-18`, Node.js 18 or later, Python 3 and `make`.

```
make serve
```

Then open <http://127.0.0.1:8000/viewer.html>. The first run downloads three.js and
simulates the demo, which takes about 4 minutes.

| Command | What it does |
|---|---|
| `make` | Compiles the simulation to `web/main.wasm` |
| `make test` | Runs all the tests, in about two minutes |
| `make serve` | Shows a cloth falling on a body. Add `PORT=8001` to change the port |
| `make clean` | Removes everything that can be regenerated |

To use another character, whose triangles must face outward:

```
node tools/record-body.mjs character.glb web/recordings/mine.json
```

Then open `viewer.html?recording=recordings/mine.json`. Add `--pin` before the character
to hold the cloth by the two corners of its back edge, so that it hangs like a cape. For
the demo character, `make web/recordings/body-pinned.json` does that; then open
`viewer.html?recording=recordings/body-pinned.json`.

The demos use some newer techniques that can be turned off if they cause trouble or take
too long: add `--off=impact-zones` (or `stretch-fem`, `bend-isometric`, comma-separated)
to the script, or `OFF=impact-zones` to `make -B ...`. Impact zones cost the most, about
40% of the time.

## Where things are

| Folder | Contents |
|---|---|
| `src/` | The simulation: solver, constraints and colliders. `sim.h` is their interface |
| `web/` | The JavaScript API, the three.js player and the viewer page |
| `tools/` | Scripts that make recordings and extract a body from a GLB file |
| `test/` | Tests |
| `models/` | The body used in the demo |
| `docs/` | Design and plans |

`web/index.html`, `src/main.c` and `src/blur.c` are a separate small example of C compiled
to WebAssembly, from which this project started.

## Documents

- [api.md](docs/api.md): how to describe a scene, and how to add a technique
- [mvp.md](docs/mvp.md): what was built, with measurements
- [after_mvp.md](docs/after_mvp.md): possible next steps
- [mesh_obstacles.md](docs/mesh_obstacles.md): how cloth collides with a mesh
- [todo.md](docs/todo.md): the work list

## Origin and license

Parts of the simulation are from a GPU cloth simulator, and
`models/robot.glb` is extracted from one of its example files.
