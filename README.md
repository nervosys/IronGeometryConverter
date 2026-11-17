# IronGeometryConverter

**An agentic-first, fully differentiable 3D geometry storage and processing
engine.**

IronGeometryConverter is the mid-level glue between 3D model data at rest and the
programs that compute with it — CAD, physics engines, FEA/FEM, CFD and other
multiphysics. It reads and writes the formats those programs speak, keeps what
each of them cares about, streams models too large to hold in memory, and
differentiates everything it does so that geometry can be *optimised* rather
than only converted.

```
                        CAD · scans · sensors
                                 │
        ┌────────────────────────┴────────────────────────┐
        │              IronGeometryConverter              │
        │  24 formats · repair · tiling · encodings ·     │
        │  gradients                                      │
        └──────┬──────────────────────────────────┬───────┘
               │                                  │
   renderers · physics · FEA/CFD          models and their harnesses
   slicers · simulators                   ▲                        │
                                          └── gradients ───────────┘
                                              come back
```

Models sit on the *consumer* side, not only the input side. They read encodings
rather than meshes, and because every encoding is differentiable, what they say
about the geometry comes back as vertices to move.

---

## Performance

On a 200,000-triangle mesh, release build, twelve-core desktop. Every figure is
the **fastest of interleaved runs**: contention only ever adds time, so the
minimum is the closest estimate of the work itself.

| Stage | Cost | Scaling |
|---|---|---|
| sum of face areas *(the control)* | 2.4 ns/tri | ×1.12 |
| element quality | 27 ns/tri | ×0.88 |
| topology (`Adjacency::build`) | 144 ns/tri | ×0.98 |
| mass properties | 167 ns/tri | ×0.97 |
| BVH build | 621 ns/tri | ×1.78 — as `O(n log n)` declares |
| repair | 716 ns/tri | ×1.12 |

The control comes first on purpose: it says what linear work costs on this
hardware, so the other rows mean something. Everything except the BVH is meant
to be linear and measures that way. The BVH sorts, so it is allowed the log
factor — ×1.47 across this range — and comes in at 1.08× that allowance.

Encoding costs, from `workflow_bench` rather than the controlled probe, so read
them as indicative:

| | Cost |
|---|---|
| signed-distance grid | ~5,400 ns/cell, flat in resolution |
| ...truncated to a band | ~1,700 ns/cell |

Truncation helps more the larger the model, because the cells it skips are the
ones that became expensive: **2.1× faster on a 4k-triangle mesh, 3.6× at 40k,
5.6× at 200k**. Growth across that range falls from ×8.9 to ×3.4.

Two recent changes, each verified to produce byte-identical output:

- **Truncated distance fields.** A model learning a level set trains on a
  truncated field, so the engine no longer computes exact distances deep inside
  a solid and then discards them. Fitting a mesh to a field — `fit_to_field` —
  went from **13.45 s to 4.25 s**, every reported number unchanged.
- **Flat adjacency storage.** Connectivity was held in a `HashMap<Edge,
  Vec<EdgeUse>>` plus two `Vec`s per vertex: half a million small allocations on
  the mesh above. Stored flat, the build is **6.7× faster and linear again**,
  carrying topology, mass properties and repair with it.

### Reproducing these, and reading them honestly

```bash
cargo run --release -p iron-agent --example workflow_bench   # the stages
cargo run --release -p iron-agent --example scaling_probe    # is it really linear?
cargo run --release -p iron-agent --example bvh_query_cost   # where a query's cost goes
```

`scaling_probe` carries a control — a plain sum over face areas, unarguably
linear in the faces — and judges every other stage against it, which turns an
absolute the machine can distort into a ratio it mostly cannot.

It also lets a run **invalidate itself**. A sum over faces is flat by
construction, so if the control grows, the measurement is contaminated and the
probe says so. Of three consecutive attempts that produced this table, one was
rejected that way and two passed.

The direction of that failure is worth knowing, because it is the opposite of
the instinct. A slow control *inflates* every allowance derived from it, so a
contaminated run reports every stage as comfortably within budget. One measured
at ×3.49, on a machine at 100% CPU, rated all six stages between 0.38× and 0.59×
of allowance: uniformly excellent, and meaningless. **A busy machine does not
make defects look worse. It hides them.**

Two limits on the method, both observed rather than assumed:

- *Within* a validated run the instrument is good to about 1%: `topology` and
  `adjacency` measure the same work by different routes and agreed to 0.7%.
  *Between* runs the absolutes move far more — the control has read 2.4 and 4.1
  ns per triangle on the same binary — so figures from different runs should
  never be compared directly.
- The control does not correct for load uniformly. Rescaling a busier run by the
  control's ratio predicts `element quality` almost exactly (26.7 against 27.0)
  and misses `adjacency` badly (83.8 against 143.8). Allocation-bound and
  compute-bound stages degrade differently under contention, and one control
  cannot stand in for both.

## The five claims, and what backs each

### 1. Fully differentiable

Nothing in the engine mentions `f64` directly. Every position, normal, weight
and knot is a [`Scalar`](crates/iron-autodiff/src/scalar.rs), so the *same* code
serves an ordinary pipeline and a differentiable one:

```rust
// A box whose volume is differentiated with respect to its own dimensions.
// There is no separate "differentiable box" implementation anywhere.
let _tape = Tape::scope();
let (w, d, h) = (Var::variable(2.0), Var::variable(3.0), Var::variable(4.0));
let solid = primitives::box_mesh(Vec3::new(w, d, h));

let g = solid.signed_volume().backward();
assert!((g.wrt(w) - 12.0).abs() < 1e-9);   // dV/dw = d·h
```

The same property holds for surface area, NURBS evaluation, Laplacian energy,
Chamfer distance, **mass properties**, **Loop subdivision** and **element
quality** — so an inertia tensor can be an optimisation target, a coarse cage can
drive a smooth surface inside the loop, and a mesh can be reshaped until a solver
will accept it. No hand-derived gradient anywhere.

Decimation is the deliberate exception: it changes topology based on *values*,
so its derivative is zero almost everywhere. It is documented as something you
do before optimising, not inside the loop.

Reverse mode ([`Var`]) for one loss over a million coordinates; forward mode
([`Dual`]) for a handful of CAD parameters over a whole surface; nested for
Hessian-vector products.

### 2. Agentic-first

The [ontology](crates/iron-agent/src/schema.rs) is the source of truth, not
documentation *about* the source of truth. Operations declare their parameter
types and ranges, their preconditions, their effects on the object population,
whether they mutate and whether they can be undone.

Everything else is a client of it: the CLI, the C ABI, the MCP server and all
six plugins construct the same `Action` an agent does. There is no capability
reachable only through a menu. Adding the three encoding operations to the
schema made them callable from every one of those without a line of binding
code.

`iron serve` speaks the Model Context Protocol proper — a negotiated handshake,
silence on notifications, capabilities limited to what is implemented — so an
MCP client connects to it unmodified.

That declaration also makes the engine **test itself**. The conformance harness
generates action sequences that are guaranteed legal — without knowing anything
about geometry — and uses the same declarations as the oracle:

| The ontology says | So the harness checks |
|---|---|
| a parameter is `float > 0` | a generated radius is never zero or NaN |
| an operation needs two bodies | it is only attempted when two exist |
| it destroys two and creates one | the body count really fell by one |
| it is reversible | undo restores the prior state exactly |
| an invariant holds | it is re-checked after every single action |

A refusal of an action the ontology *permits* is itself a reported defect. That
check found a real design flaw during development: a sandboxed world was
advertising file operations it would always decline.

### 3. Formats that keep what matters

Twelve formats read and written, three more read (3MF, Gaussian `.splat`, SPZ), and twelve native CAD formats read, with a
`Document` in the middle so N formats need N readers and N writers rather than
N² converters.

| Format | Keeps |
|---|---|
| STL (ASCII, binary) | loose triangles |
| OBJ + MTL | n-gons, per-corner UVs, materials |
| PLY (ASCII, binary) | **arbitrary declared per-vertex fields** |
| OFF | n-gons |
| glTF / GLB | scene graph, instancing, PBR, point clouds |
| USDA | stage units, up-axis, mesh prims |
| STEP (AP203/214) | **exact analytic surfaces, units, B-rep topology, assembly placements** |
| DXF | 3-D faces, polylines, `$INSUNITS` |
| XYZ / PCD | points with intensity and colour |
| IGX | everything, tiled and streamable |
| 3MF | **read**: meshes, component assemblies, build transforms, materials and colours |
| `.splat`, SPZ | **read**: 3D Gaussian splats as a point cloud with the 3DGS PLY attributes |
| IGES, ACIS, Rhino, SolidWorks, CATIA V5, NX, Creo, Inventor, Fusion 360, FreeCAD, Creo View, USDC/USDZ | **read**: bodies meshed watertight from exact geometry, assemblies as scenes, in millimetres |

The native CAD formats are decoded by
[cadmpeg](https://github.com/cadmpeg/cadmpeg), a clean-room Apache-2.0
library, and are read-only. How much of a file arrives depends on how far
cadmpeg's decoder for that format has come — IGES and STEP are mature, NX and
Creo are early — and every import records the support level and what was lost.
See [docs/FORMATS.md](docs/FORMATS.md#native-cad-formats).

The part most converters get wrong is not the triangles — it is the *context*.
[`CoordinateFrame`](crates/iron-core/src/units.rs) carries units, up-axis and
handedness together, and conversions between programs are computed rather than
hand-written per pair:

```rust
let m = CoordinateFrame::BLENDER.conversion_to::<f64>(&CoordinateFrame::UNREAL);
assert_eq!(m.transform_vector(Vec3::unit_z()), Vec3::new(0.0, 0.0, 100.0));
assert!(m.flips_orientation());   // so importers know to reverse winding
```

A file that declares its own units is authoritative; `assume_frame` is a
*fallback* for formats like STL that declare nothing, never an override.

### 4. A model is a consumer, not only a source

A neural network is also a program that computes with geometry, and increasingly
it is the program on the *other* end — the thing being handed a part to judge,
complete or redesign. It cannot read a mesh. `iron-encode` is the boundary:

| Encoding | Shape | Differentiable |
|---|---|---|
| area-weighted surface points and normals | `n × 3` | yes |
| signed distance on a regular grid | `r × r × r` | yes |
| occupancy on a regular grid | `r × r × r` | no, by construction |

Putting that step in the engine is not deduplication. It is what makes the
traffic go both ways:

```rust
// The loss is measured on the encoding. Nothing in it mentions a vertex.
let field = SignedDistance::build(&candidate)?;
let grid = sdf_grid(&candidate, spec, &frame, &field)?;
let loss: Var = grid.values.iter().zip(&target)
    .map(|(got, want)| { let d = *got - Var::from_f64(*want); d * d })
    .sum();

// The gradient finds them anyway.
let g = loss.backward();
```

Three rules hold throughout. **Reproducible** — every draw is a pure function of
`(seed, index)` in integer arithmetic, so the same request gives the same bytes
on any machine. **Fixed shape** — ask for `n` samples and get exactly `n`,
because batched training cannot use a ragged array. **The choice is constant and
the geometry is differentiable** — which triangle a sample came from and which
side of the surface a point is on are discrete and held in `f64`; what the
geometry *is* at that choice is evaluated in `S`.

The arrays leave as `.npy` with a JSON manifest rather than through the ontology.
A 64³ field is 262,144 floats; as JSON that is megabytes of text an agent cannot
use and precision lost on the way through. The numbers are for the model behind
the agent. The manifest — shapes, the seed, and the transform back to real units
— is for the agent.

Signs are computed with the angle-weighted pseudonormal, not by comparing
against the nearest face's normal. The naive test is wrong at exactly the places
geometry is interesting: at a concave edge the nearest point is *on* the edge,
whose two faces disagree, so the sign flips along a surface that does not exist.

### 5. Streaming and chunking

Splitting a vertex buffer into blocks is easy and useless — a face in block 40
can reference a vertex in block 3. `iron-store` splits by *position* into
self-contained tiles, so one tile can be decoded and used with nothing else
resident. Buffers are named by the hash of their contents, which gives
deduplication, integrity checking and safe caching without any of them being a
feature anyone had to build. The `.igx` container puts its index at the front,
so a reader knows what a model contains — and where each part of it is in
space — before fetching any of it.

---

## Quick start

```bash
cargo build --release                 # engine, CLI and shared library
cargo test --workspace                # 709 tests

# The plugins run against the real engine with their hosts stubbed; the FreeCAD
# workbench and the Unreal subsystem additionally run inside the real
# applications, and the C ABI is compiled and linked from a real C program.
python -m unittest discover plugins/tests   # 31 tests
python plugins/tests/run_in_hosts.py   # and inside the hosts that are installed
#   FreeCAD 1.1.3: 14 checks | Unreal 5.8: 21 checks, building the plugin first
# Link the *import* library, not the static one: `-lirongeometryconverter` would pick
# `irongeometryconverter.lib`, which on Windows is the staticlib and pulls in all of std.
clang -I crates/iron-ffi/include crates/iron-ffi/examples/abi_smoke.c   target/release/irongeometryconverter.dll.lib -o abi_smoke && ./abi_smoke     # Windows
clang -I crates/iron-ffi/include crates/iron-ffi/examples/abi_smoke.c   -L target/release -lirongeometryconverter -o abi_smoke && ./abi_smoke        # Linux/macOS

iron ontology                         # everything the engine can do
iron info bracket.step --topology     # what a file holds, and whether it is sound
iron convert bracket.step out.glb --prepare simulation --frame isaac_sim
iron repair scan.stl solid.stl        # weld, de-degenerate, orient outward
iron optimize rough.ply smooth.ply --smoothness 1.0 --hold-volume 10
iron quality mesh.stl                 # is this fit to hand to a solver?
iron quality mesh.stl --output fixed.stl   # ...and make it so
iron tile city.obj city.igx           # streamable archive
iron serve                            # an MCP server on stdin/stdout

# Encodings for a model. The arrays land as .npy; the command prints the
# manifest, which is what an agent needs and the arrays are not.
iron call sample_surface '{"mesh":1,"directory":"out/","count":16384}' --input part.step
iron call distance_field '{"mesh":1,"directory":"out/","resolution":64}' --input part.step

# Mass properties, decimation, subdivision and element quality are ontology
# operations, so they are reachable through `call` — and through every plugin,
# with no extra binding.
iron call mass_properties '{"mesh":1,"density":2.7}' --input bracket.step
iron call decimate '{"mesh":1,"target_faces":5000}' --input scan.ply --output lod.ply
iron call mesh_quality '{"mesh":1,"threshold":0.4}' --input bracket.step
```

A conversion reports what it cost:

```
$ iron convert bracket.step part.stl
read as step (Certain: starts with the ISO 10303-21 header); 1 mesh(es) ... in millimetre
lost in conversion: the node hierarchy will be flattened and instancing baked;
  normals, texture coordinates, colours and material assignments will be dropped;
  the target format records no unit, so the receiving program will have to be told
  what the numbers mean
```

## From Python

```python
import irongeometryconverter as ig

with ig.World() as w:
    w.load("bracket.step")          # units come from the file
    w.prepare(target="simulation")  # bake, weld, split bodies, orient outward
    w.to_host(frame="isaac_sim")    # metres, Z-up, winding handled
    w.save("bracket.usda")

    print(w.measure(mesh=w.mesh_ids()[0])["data"]["volume"])
```

`w.tools()` returns JSON Schema tool definitions, ready to hand straight to an
agent runtime.

## Plugins

| Host | Path | Language |
|---|---|---|
| Blender | [`plugins/blender`](plugins/blender) | Python add-on |
| FreeCAD | [`plugins/freecad`](plugins/freecad) | Python workbench |
| Isaac Sim / Omniverse | [`plugins/isaacsim`](plugins/isaacsim) | Kit extension |
| Unreal Engine | [`plugins/unreal`](plugins/unreal) | C++ subsystem |
| SolidWorks | [`plugins/solidworks`](plugins/solidworks) | C# add-in |
| AutoCAD | [`plugins/autocad`](plugins/autocad) | C# commands |

All six go through one C function. `iron_call` takes the same JSON request the
RPC server takes, so adding an operation to the ontology makes it callable from
every host with no binding work at all. See [docs/PLUGINS.md](docs/PLUGINS.md).

## Crates

| Crate | Role |
|---|---|
| `iron-autodiff` | Reverse-mode tape, forward-mode duals, the `Scalar` trait |
| `iron-core` | Ids, units, tolerances, linear algebra generic over `Scalar` |
| `iron-geom` | Mesh, point cloud, NURBS, B-rep, scene, document |
| `iron-store` | Content-addressed chunks, tiling, the `.igx` container |
| `iron-formats` | Detection, twelve readers and writers plus twelve native CAD readers, the post-process pipeline |
| `iron-ops` | Repair, smoothing, mass properties, element quality, decimation, subdivision, BVH queries, losses, the optimiser |
| `iron-encode` | Surface sampling, signed distance, occupancy, fitting losses, `.npy` — geometry as a model reads it |
| `iron-ontology` | Schema, actions, the world trait, the conformance harness |
| `iron-agent` | The engine's own ontology, implemented; the RPC server |
| `iron-ffi` | The C ABI |
| `iron-cli` | The `iron` binary |

## Worked examples

A generative model hands over geometry that is approximately right. Fitting it
exactly is usually done by regenerating and re-measuring, which converges badly
because the generator has no gradient. Here, eight cage vertices drive a
subdivided surface and the gradient flows back through the subdivision:

```
$ cargo run --release -p iron-ops --example fit_cage_to_scan
cage            8 vertices (24 parameters)
driven surface  192 faces
scan            1106 points
worst deviation 0.7649 before fitting

loss 1.093859 -> 0.047726 (95.6% better) in 120 iteration(s)
worst deviation 0.7649 -> 0.0875  (89% closer)
120 iterations in 0.85s
```

Twenty-four parameters instead of 294, because the loss is measured on the fine
surface and differentiated back to the cage. No hand-derived gradient anywhere:
subdivision, Chamfer distance and the smoothness term are ordinary geometric
functions written once, generic over the scalar type.

### Fitting geometry to a model's output

The example above fits to measured *points*, which is the inspection problem. A
generative model does not emit points; it emits a **field** — a signed distance
per query — and turning that into something manufacturable is usually done by
marching cubes and repaired by hand afterwards.

Because the encoding is differentiable, the mesh can be fitted to the field
directly, and stays a valid mesh the whole way:

```
$ cargo run --release -p iron-encode --example fit_to_field
target field   24^3 cells over +/-1.25 canonical units, truncated at +/-0.25
candidate      266 vertices (798 parameters), 528 faces
worst deviation 0.2488 before fitting

loss 0.002956 -> 0.000168 (94.3% better) in 300 iteration(s)
worst deviation 0.2488 -> 0.0212 after fitting
300 iterations in 13.45s
the fitted mesh is still closed and outward-wound
```

The loss mentions no vertex anywhere — it is a difference of two encodings. The
gradient finds them because the encoding is built from ordinary geometric
functions written once, generic over the scalar type.

Two things the example documents rather than hides, because both cost real time
to learn and neither is obvious:

- **A field fit is a refinement, not a search.** A truncated field has no
  gradient beyond its band, so the starting surface has to be within the band
  already. Asked to turn a unit sphere into an ellipsoid four band-widths away,
  the fit improved the loss by 32.8% and the worst deviation not at all. No step
  size fixes that; raising it only diverges.
- **A field loss needs a regulariser.** It is sparse per vertex — each cell
  measures its one nearest triangle — so a vertex gets a gradient only when it
  owns the nearest triangle for some cell. Adam normalises per parameter, turns
  those intermittent gradients into full-size steps, and the surface roughens
  until the run climbs away from the answer: 0.0028 to 0.1218 over 300
  iterations. With the Laplacian term above, the same run converges.

## Documentation

- [Architecture](docs/ARCHITECTURE.md) — how the layers fit, and why
- [Formats](docs/FORMATS.md) — what each reader keeps and what it cannot
- [Ontology](docs/ONTOLOGY.md) — the agent interface and the conformance harness
- [Plugins](docs/PLUGINS.md) — building and installing each integration
- [Plugin tests](plugins/tests/README.md) — how the integrations are verified
  without their hosts, and what that cannot catch
- [Security audit](docs/SECURITY-AUDIT.md) — the threat model, what was found,
  and what is still open
- [Fuzzing](fuzz/README.md) — running the importer fuzz targets, and what
  counts as a finding
- [Scripts](scripts/README.md) — `verify.sh`, every gate in one command, and
  the opt-in pre-push hook that runs it
- [Security policy](SECURITY.md) — how to report a vulnerability

## Lineage

Two debts, both deliberate.

**[assimp](https://github.com/assimp/assimp)** contributed the post-processing
pipeline: importers stay faithful, and each consumer's adaptation is a declared,
inspectable sequence of steps. Two things are done differently, both learned
from where the original is awkward — step order is *checked* rather than left to
the caller, and every step reports what it actually changed.

**AGAMEMNON** contributed the ontology-first design: the agent surface is
primary, the schema declares preconditions and effects, and the test harness
derives itself from that declaration.

## Licence

MIT OR Apache-2.0.
