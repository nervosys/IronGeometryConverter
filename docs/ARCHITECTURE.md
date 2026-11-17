# Architecture

How the layers fit together, and the reasoning behind the choices that are not
obvious.

## The stack

```
  iron-cli            iron-ffi            (plugins: 6 hosts)
      │                   │                        │
      └───────────────────┴────────────────────────┘
                          │
                     iron-agent          the engine's ontology, implemented
                          │
      ┌──────────────┬────┴─────────┬──────────────────┐
      │              │              │                  │
 iron-ontology  iron-formats    iron-ops          iron-encode
 schema,        detection, 12   repair,           surface samples,
 actions,       readers and     smoothing, mass   signed distance,
 conformance    writers, post-  properties,       occupancy, .npy
 harness        processing      decimation,       — geometry as a
                                subdivision,      model reads it
                                BVH, optimiser
      │              │              │                  │
      └──────────────┴────┬─────────┴──────────────────┘
                          │
              iron-store  ·  iron-geom
        chunks, tiling,     mesh, cloud, NURBS,
        the .igx container  B-rep, scene, document
                          │
                     iron-core
              ids, units, tolerances,
         linear algebra generic over Scalar
                          │
                   iron-autodiff
            the Scalar trait, tape, duals
```

Dependencies point downward only. `iron-ontology` knows nothing about geometry —
which is exactly what lets its conformance harness test the geometry engine, a
plugin bridge and a remote service with the same code.

---

## Why differentiability is at the bottom

Most geometry libraries pick `f32` or `f64` and bake it into every buffer and
every algorithm. Adding gradients afterwards means rewriting the algorithms,
which is why differentiable geometry usually lives in a separate, much smaller
library that can only do the handful of operations someone bothered to port.

IronGeometryConverter inverts that. `Scalar` is the bottom layer, and everything above it
is generic. A subdivision routine written once is differentiable for free, and
cannot drift out of sync with a non-differentiable twin, because there isn't
one.

Two properties make this affordable rather than merely elegant:

**Constants never reach the tape.** A `Var` built from a literal carries a
sentinel index, and an operation whose operands are all sentinels produces
another sentinel. So arithmetic that does not descend from a declared variable
records nothing at all — running an ordinary, gradient-free algorithm at `Var`
costs a little arithmetic and *zero* tape.

**Branching is a comparison, not a recording.** Comparing tracked scalars
compares their values, so a branch picks a branch. The derivative is that of the
branch taken, which is correct everywhere except on the measure-zero set where
the branch flips — the same compromise every AD framework makes for `min`,
`max` and `abs`.

### The two modes

| | `Var` (reverse) | `Dual` (forward) |
|---|---|---|
| cost | one pass per *output* | one pass per *input direction* |
| for | a scalar loss over a whole mesh | sensitivity to one design parameter |
| memory | a tape proportional to the op count | none |

Generative 3D modelling wants reverse mode: one loss, a million coordinates.
Parametric CAD wants forward mode: three parameters, a whole surface. Nesting
them — `Dual<Var>` — gives Hessian-vector products.

### Bounded tape

The tape grows for as long as you record, which is a problem for the workload
this engine cares most about: differentiating a loss over a mesh too large to
hold, chunk by chunk. `TapeScope` bounds it — a scope remembers the tape length
at entry and truncates back to it on drop, so a per-chunk scope keeps peak tape
proportional to the chunk. The optimiser opens one per iteration; a test asserts
that a fifty-iteration run leaves the tape exactly as it found it.

---

## Why linear algebra is hand-written

Every established Rust linear-algebra crate is generic over `RealField` or
similar, and those traits demand `num-traits` conversions, `Ord`-like totality
and lattice operations that have no derivative — so `Var` cannot implement them.
Owning three hundred lines of vector algebra is a much smaller cost than losing
differentiability everywhere above it.

---

## Why coordinate frames get a type

Very little is lost translating triangles between formats. What is lost is
*context*: how long a unit is, which way is up, and whether the system is right-
or left-handed. Every target program answers those differently, and most formats
record at most one of the answers.

A `CoordinateFrame` names where each of the three semantic directions — right,
up, forward — points in that program's own numeric axes. Handedness then follows
from the triple rather than being a fourth field that can contradict the other
three, and conversions are computed:

```
M = B_target · B_sourceᵀ · unit_factor
```

Both bases are orthonormal, so the inverse is a transpose and the result is
exact: entries are only `0`, `±1` and a power of ten. The matrix reports
`flips_orientation()` when handedness differs, which is the signal importers use
to reverse winding — and the step whose omission produces the mirrored,
inside-out part that every pipeline has seen.

### Fallback, never override

A file that declares its own units is authoritative. `assume_frame` applies only
when the format declares nothing — STL, OBJ, raw point clouds. This distinction
was got wrong first time: the ontology gave the parameter a default, which was
then applied unconditionally and silently discarded the unit a STEP file had
declared. Fixing it required a third state on `ParamDef` — *optional with no
default* — because "optional" and "has a default" are not the same thing.

---

## Why tolerances are relative

A fixed epsilon is wrong in both directions at once. `1e-9` is below the noise
floor of a bridge measured in metres, so a weld using it merges nothing; it is
enormous next to a MEMS feature in micrometres, so the same weld collapses the
part. Both arrive through the same importer on the same day.

`Tolerance::for_bounds` derives thresholds from the model's own bounding
diagonal — the one length every model has, scaling exactly as the model does.

---

## Why topology is derived, never stored

A half-edge structure is roughly six times the size of the index buffer it
describes, and every edit invalidates it. Storing one inside `Mesh` would mean
either rebuilding it constantly or letting it go stale — and a stale adjacency
structure does not fail loudly, it reports neighbours that no longer exist.

`Adjacency` is built on demand from an immutable borrow and dropped. The cost is
paid only by operations that need it.

That said, *within* one build it precomputes per-vertex neighbour lists. Deriving
them per query means scanning every edge — `O(E)` per vertex, `O(V·E)` to visit
them all, and visiting them all is exactly what a Laplacian does once per
iteration inside an optimisation loop. This was found by the conformance
campaign taking minutes instead of seconds.

### What deriving it costs

A design defended on correctness is easier to hold to when the bill is written
down. Measured by `scaling_probe`, against a control that is unarguably linear
in the faces, on runs whose control validated as flat:

| | 4k tri | 40k tri | 200k tri | growth |
|---|---|---|---|---|
| sum of face areas (control) | 2.4 ns/tri | 2.5 | 2.7 | ×1.12 |
| `Adjacency::build` | 117 ns/tri | 123 | 144 | ×1.23 |
| the same, reached via `topology` | 148 ns/tri | 132 | 145 | ×0.98 |

About 145 nanoseconds per triangle at the largest size — 29 milliseconds for a
200,000 triangle mesh. That is the price of never holding a stale adjacency, and
it is low enough that the question does not arise.

The last two rows are the same work measured by two routes in the same run, and
they agree to 0.7% at 200k. That is worth stating because it is the honest
measure of this instrument's precision *within* a validated run. Between runs it
is far looser: the control itself has read 2.4 and 4.1 nanoseconds per triangle
on the same binary, so figures from different runs must not be compared.

It was not always. The structure previously held a `HashMap<Edge, Vec<EdgeUse>>`
and two `Vec<u32>` per vertex, which is one heap allocation per edge and two per
vertex — around half a million on that mesh. It cost 1,118 ns/tri and grew
×3.15, and because `mass_properties`, `repair` and `volume` all build one, that
growth was reaching most of the engine. Storing the three collections flat, as a
sparse matrix stores its rows, made the build 6.7× faster and linear again.

The lesson is narrower than "use flat arrays". The map was not the wrong data
structure for the job it was asked to do; it was the wrong one for a job done
once per operation on every triangle of a model. Nothing about that is visible
by reading it, and it survived a long time in a codebase that is careful.

### Measuring it honestly

Two things about the measurement are worth repeating wherever performance is
claimed here.

Every figure above is the **fastest** of several interleaved runs, not the mean.
Contention only ever adds time, so the minimum is the closest estimate of the
work and the only figure stable on a shared machine.

And the control is not decoration, it is the run's validity check. A sum over
faces is flat by construction, so if it grows, the machine distorted the
measurement. The direction of that failure is the counterintuitive part: a slow
control *inflates* every allowance derived from it, so a contaminated run
reports every stage as comfortably within budget. One measured here at ×3.49, on
a machine at 100% CPU, rated all six stages between 0.38× and 0.59× of
allowance — uniformly excellent, and meaningless. A busy machine does not make
defects look worse. It hides them.

---

## Why streaming needs self-contained tiles

Splitting a vertex buffer into blocks is easy and useless: a face in block 40 can
reference a vertex in block 3, so nothing can be drawn until everything is
resident. That is chunking for storage, not for streaming.

A tile is instead *self-contained*: faces are partitioned by position, each tile
carries its own copy of the vertices its faces use, and indices are local. One
tile can be fetched, decoded and used with nothing else present.

The cost is stated rather than hidden: vertices on a tile boundary are
duplicated into each tile that touches them. Duplication is bounded by the
surface area of the cuts, so it falls as tiles grow — a few per cent at the
default size — and `TileSet::duplication_ratio()` reports it so the trade can be
chosen rather than assumed. It also means a tiled model is *not* vertex-identical
to its source, which is why `reassemble()` documents that welding it back
together is a real operation with a tolerance, not a concatenation.

---

## Why content addressing

Naming a block of bytes by its own hash gives three things this engine needs
anyway, none of which had to be built:

- **Deduplication.** An assembly with a thousand identical bolts stores one
  vertex buffer. A version history that changed one face stores one changed
  chunk.
- **Integrity.** A chunk read back either hashes to its own name or it does not.
  Silent bit-rot in a 200 GB scan archive is otherwise undetectable until
  something downstream produces a wrong answer.
- **Caching.** A chunk is immutable, so there is no invalidation problem and two
  processes can share a store with no coordination.

---

## Why the ontology comes first

A conventional application exposes its behaviour through a GUI, and an agent
interface is bolted on afterwards — usually a thin subset, usually drifting out
of date. Inverting that is what "agentic-first" means here: the `Action` surface
is primary and everything else is a client of it.

The payoff is not only interface parity. Because operations declare their
parameter types, preconditions and effects, the conformance harness can generate
*guaranteed-legal* action sequences knowing nothing about geometry, and use the
same declarations as the oracle. That turns the usual hard part of property
testing — writing an oracle — into something the schema already answers.

The projection onto JSON Schema is deliberately one-way. The ontology is richer
than a tool schema can express, so what does not survive — preconditions,
effects, reversibility — is folded into each tool's description, where an agent
will actually read it.

---

## Where differentiability stops, and why

Most of `iron-ops` is generic over the scalar type. Two things are not, and the
line between them is worth stating because it is not arbitrary.

**Loop subdivision is generic.** Its topology depends only on the mesh's
*connectivity* — every triangle becomes four, whatever the vertices are doing —
and the positions are weighted averages. So the recorded computation is
identical for any input with the same connectivity, and the gradient flows
straight through to the control cage. That is what lets a coarse cage with a few
dozen vertices drive a smooth surface inside an optimisation loop, which is the
standard way to make a generative shape search tractable.

**Decimation is `f64`.** Its topology depends on the *values*: which edge is
cheapest. The recorded computation would therefore differ between otherwise
identical calls, and the derivative of "which vertices survived" is zero almost
everywhere and undefined at the collapses. Decimation is something you do to a
mesh before optimising it; the optimiser then moves the survivors.

**Eigendecomposition is `f64`.** `principal_axes` iterates until convergence, so
its iteration count depends on the values. The inertia *tensor* is differentiable;
diagonalising it is a numerical routine, not part of the model.

**Occupancy is `f64`.** `occupancy_grid` asks a yes-or-no question of every
cell, and the answer is a step function of the geometry: a vertex can move a
long way without changing a single cell, and then flip one entirely. Its
derivative is zero almost everywhere and undefined on the rest. It is offered
because voxel consumers want it, and typed so that it cannot end up in a loss by
accident. `sdf_grid` is the differentiable field, and is the one to train
against — it holds the same information with a usable gradient.

## Why a model is a consumer, not only a source

The engine's original picture had generative models on the input side: something
produces geometry, IronGeometryConverter cleans it up and hands it to a renderer or a
solver. That is half the traffic. A neural network is also a program that
computes with geometry, and it is increasingly the program on the *other* end —
the thing being handed a part to judge, complete or redesign.

It cannot read a mesh. It reads fixed-shape arrays of numbers, and the step from
one to the other — which points, in what frame, as what field — is where most of
the information is won or lost. Left to each consumer, that step gets written
once per project, subtly differently each time, and the resulting datasets are
silently incomparable: one normalised by bounding box and one by centroid, one
sampling vertices and one sampling area, both called "the point cloud".

`iron-encode` puts the step in the engine. That is not just deduplication. It is
what makes the traffic go both ways, because the engine's geometry is generic
over `Scalar` and an encoding computed here is therefore *differentiable*. A
loss measured on the arrays differentiates back to the vertices that produced
them. A model can do more than look at a part; it can say where the part should
have been, and the engine knows which vertices to move. That is the difference
between a model that inspects geometry and a model that edits it.

### The split that makes it work

Every encoding is chosen in two stages, and only the second is differentiable.

| Stage | Held in | On the tape |
|---|---|---|
| which triangle a sample came from, and where in it | `f64` | no |
| which grid cell a value belongs to | `f64` | no |
| which side of the surface a point is on | `f64` | no |
| what the geometry *is* at that choice | `S` | yes |

So `∂p/∂vertex` for a surface sample is just its barycentric weight. Holding the
choice fixed also buys stability: `chamfer_distance` documents why it measures
at vertices rather than sampling — a loss that redraws its own sample set every
iteration jitters for reasons unrelated to the parameters, and an optimiser
cannot converge against a moving target. A *seeded* sampler is faithful and
stable at once, so `SurfaceSamples::reproject` re-reads the same points on the
surface as the surface deforms underneath them.

That trade-off was worth measuring rather than merely removing. Vertex density
records a mesh's *history*, not its shape, so averaging over vertices weights
the tessellation. `iron_encode::sampled_chamfer` exists because the error is not
marginal: over two halves of equal area, one subdivided 8x8 and one left as two
triangles, with a cloud lying on the coarse half, the true area-weighted mean
distance is exactly 0.25 — and the vertex-weighted mean is above 0.45, because
81 of the 85 vertices sit on the half that is far away. An optimiser given that
loss pulls hardest wherever the mesh happens to be dense.

`chamfer_distance` itself is unchanged. It has callers and tests, and a loss
that silently changes value between releases is its own kind of defect; the
sampled version is offered alongside it, from the crate that can depend on
both.

The same reasoning governs `Normalization`: captured once from the values,
never differentiable. A normaliser derived from the thing being optimised is a
normaliser the optimiser can cheat — with a differentiable scale, a model could
reduce any distance-based loss by shrinking the geometry. This is the rule
`iron_ops::Norm` already follows, for the same reason.

And because the transform is *recorded* rather than applied and forgotten, a
prediction can come home. The engine's position everywhere else is that a file
which declares its units is authoritative; silently normalising and discarding
the transform would throw that away at exactly the boundary where it is hardest
to notice. The manifest carries it.

### Why the arrays do not go through the ontology

Everything else an agent asks for comes back as JSON, and for every other
operation that is right — a mass-properties report is a dozen numbers an agent
can reason about. An encoding is not that. A 64³ distance field is 262,144
floats: megabytes of text that would fill an agent's context with digits it
cannot use, parse slower than it computed, and lose the last bits of every value
on the way through. The numbers are not for the agent. They are for the model
behind it.

So the operation returns a manifest — where the arrays are, their shapes, the
transform home, the seed — and the arrays land beside it as `.npy`, which
`numpy`, `torch` and `jax` all open with no adapter. The engine already has
`.igx` for geometry that must round-trip; this is the case where it must *leave*.

Those operations write files, so they join `import`, `export` and `tile` in
`FILE_OPERATIONS` and a sandboxed world does not offer them. That rule exists
because the conformance harness once caught the engine advertising file
operations it would always refuse.

### The ontology forcing a better API

`sample_surface`, `distance_field` and `occupancy_field` could have been one
`encode` operation with a `kind` parameter. The ontology rules that out, and is
right to. A signed distance field needs a closed surface — "inside" is otherwise
undefined — and surface sampling does not; scanned input is usually open. A
combined operation could not declare that. Stating the watertight precondition
would refuse surface sampling on an open shell, and omitting it would leave the
implementation refusing an action the ontology permits, which is the one failure
the harness treats as a defect in itself.

Preconditions that differ have to be different operations. The schema is not
documentation about the design; it is a constraint on it.

## The objective's weights are scale-free

An optimisation objective is a weighted sum, and its terms do not naturally share
a dimension: a Laplacian energy is a sum of squared *lengths*, a volume error is
a squared *volume*. Written directly, their ratio scales as the fourth power of
the model's size — so a weight tuned on a part in metres is wrong by a factor of
10^12 on the same part in millimetres.

That was not hypothetical. A 40 mm CAD bracket with `hold_volume = 50` could not
be smoothed at all, because the volume term outweighed everything else by orders
of magnitude. The identical shape written in metres smoothed by 61%. In
micrometres the objective became stiff enough that the optimiser diverged
outright, and the report described the result as `-684382676.6% better`.

Each built-in term now divides by the appropriate power of the model's own size,
captured once at the start of the run (`iron_ops::Norm`). Every term measures a
*fraction* — squared relative displacement, squared relative volume error — so a
weight means the same thing at any scale. The same comparison now gives 32.1%,
31.9% and 31.9%, and `hold_volume = 50` holds the volume to 0.1% while still
allowing real smoothing.

The normaliser is captured once and never carries a gradient, and both halves
matter. Recomputed each iteration, the loss would not be comparable between
iterations and the convergence test would be meaningless. Differentiable, the
optimiser could lower the loss by shrinking the model to make its own errors look
small — which is the exact failure the volume term exists to prevent.

This is the same reasoning as `Tolerance::for_bounds` and
`AdamSettings::relative_step`, applied to the objective. A run that ends worse
than it started is now reported as having diverged, rather than as a negative
percentage improvement.

## Where the engine deliberately stops

**It is not a solid-modelling kernel.** `iron-geom::brep` is a faithful
*container* for B-rep topology with the checks that say whether what was read is
self-consistent. There is no boolean operation, no filleting, no surface-surface
intersection. Those are years of work and several existing implementations do
them well; this engine's job is to be the layer *between* such a kernel and
everything else.

**Its surface trimming is a tessellator, not a kernel.** `Brep::tessellate` (in
`iron-geom::tessellate`) meshes each face clipped to its boundary loops, with
winding and per-corner normals taken from the underlying surface, and welds the
result so faces that share an edge share its vertices. It is built for display and
conversion, not for geometry that has to be exact:

- Plane, cylinder, cone, sphere, torus and NURBS faces are trimmed in the surface's
  `(u, v)` domain, with holes, seams, poles and cone apexes handled. Chord and
  angle tolerances come from `TessellationOptions`; `tessellate_untrimmed(samples)`
  is the same call with an angular density.
- It trusts the loops it is given only as far as it can check. A NURBS surface or
  curve that fails validation, a closed or periodic NURBS patch (whose seam it does
  not unwrap), a loop that does not lie on its NURBS surface, a hole it cannot
  join to its outer boundary, and a face too complex for the work allowance are
  each skipped and listed in `TessellationReport::skipped` with the reason; a
  skipped NURBS face is drawn untrimmed instead, and says so. A face never leaves
  a half-drawn result behind.
- Work is bounded: every face has a fixed allowance for ear clipping, hole bridging,
  point location and NURBS evaluation, and the whole model has a larger one, so
  hostile or degenerate input degrades to a coarser mesh or a skipped face rather
  than a hang.
- Trimming curves are polylines sampled once per edge, so a loop is as accurate as
  that sampling; a wrapped loop is cut for its seam only at an existing sample, so
  the cut never invents a vertex the neighbouring face lacks.
- It does not heal: gaps, overlaps and a face whose loops disagree with its
  surface are reported or skipped, not repaired.

**It does not read binary USD.** `.usdc` is a versioned, compressed,
internal-layout format with no published stable specification. Approximating it
would produce files that appear to work and then fail inside the runtime.

**It meshes nothing, and it measures only surface elements.** `iron-ops::quality`
reports triangle quality and can improve it by moving vertices, which is what
makes a surface fit to hand to a solver. It does not generate a mesh, and it does
not build the *volume* mesh — the tetrahedra or hexahedra — that a structural or
thermal FEA solve actually runs on. Surface quality is a necessary condition for
a good volume mesh and a tetrahedraliser's usual first complaint, so measuring it
here catches the problem at the point where it is cheap to fix; but the volume
mesher itself is a separate tool, and this engine feeds it rather than replacing
it.

**It improves element quality by moving vertices, not by remeshing.**
`improve_quality` holds the topology and the boundary fixed. That is the right
default — it cannot change the shape behind your back — but it also means it
cannot fix a mesh whose connectivity is simply wrong for the geometry. When the
report still shows poor elements after it converges, the answer is subdivision or
a remesher, and the operation's own description says so.

**It writes faceted STEP, not exact STEP.** A faceted b-rep is a legitimate
AP203 solid that opens in any CAD system, and it is emphatically not a
reconstruction of exact surfaces. The engine does not have a kernel and will not
pretend the tessellated cylinder it writes is a cylinder.
