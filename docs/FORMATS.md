# Formats

Fifteen formats, read and written or read. What each keeps, what it cannot, and where the
traps are.

## Capability table

| Format | Read | Write | Units | Hierarchy | Carries |
|---|:--:|:--:|:--:|:--:|---|
| STL (ASCII) | yes | yes | — | — | loose triangles |
| STL (binary) | yes | yes | — | — | loose triangles |
| OBJ + MTL | yes | yes | — | groups | n-gons, per-corner UVs, materials |
| PLY (ASCII) | yes | yes | — | — | arbitrary declared per-vertex fields |
| PLY (binary LE) | yes | yes | — | — | arbitrary declared per-vertex fields |
| OFF | yes | yes | — | — | n-gons |
| glTF | yes | yes | metres | yes | scene graph, instancing, PBR |
| GLB | yes | yes | metres | yes | scene graph, instancing, PBR |
| USDA | yes | yes | declared | yes | stage units, up-axis, mesh prims, preview-surface materials, face subsets |
| STEP | yes | faceted | declared | yes | exact surfaces, B-rep topology, assembly placements |
| DXF | yes | yes | `$INSUNITS` | — | 3-D faces, polylines, face colours |
| XYZ | yes | yes | — | — | points, inferred columns |
| PCD (ASCII) | yes | yes | — | — | points with declared fields |
| IGX | yes | yes | yes | yes | everything, tiled |
| 3MF (`.3mf`) | yes | — | declared | yes | meshes, component assemblies, build transforms, base materials and colour groups |
| Gaussian splat (`.splat`) | yes | — | — | — | 3DGS splats as a point cloud |
| SPZ (`.spz`) | yes | — | — | — | 3DGS splats as a point cloud, with SH |
| COLLADA (`.dae`) | yes | — | declared | yes | meshes, instancing, node transforms, `profile_COMMON` materials and textures |
| 3DS (`.3ds`) | yes | — | — | yes | meshes, smoothing groups, materials and textures, keyframer hierarchy |
| VTK (`.vtk` `.vtp` `.vtu`) | yes | — | — | — | surfaces and volume-cell boundaries, point and cell data |
| FBX (`.fbx`, 7.x binary and ASCII) | yes | — | declared | yes | bind-pose meshes, the Model hierarchy, materials and textures |
| IGES | yes | — | mm | yes | exact solids, meshed on read |
| ACIS (`.sat` `.sab` `.smt` `.smb`) | yes | — | mm | yes | exact solids, meshed on read |
| Rhino (`.3dm`) | yes | — | file's unit, as mm | yes | exact solids, meshes, block instances |
| SolidWorks (`.sldprt`) | yes | — | mm | yes | exact solids, meshed on read |
| CATIA V5 (`.CATPart`) | yes | — | mm | yes | exact solids, meshed on read |
| Siemens NX (`.prt`) | yes | — | mm | yes | display meshes where exact geometry is not decoded |
| PTC Creo (`.prt`) | yes | — | mm | yes | display meshes where exact geometry is not decoded |
| Inventor (`.ipt` `.iam`) | yes | — | mm | yes | exact solids, meshed on read |
| Fusion 360 (`.f3d` `.f3z`) | yes | — | mm | yes | exact solids, meshed on read |
| OpenCascade BREP (`.brep` `.brp`) | yes | — | mm | — | exact solids |
| FreeCAD (`.FCStd`) | yes | — | mm | yes | exact solids, placed and coloured |
| Creo View (`.pvz`) | yes | — | mm | yes | product structure, exact solids or display meshes |
| USD binary (`.usdc` `.usdz`) | yes | — | `metersPerUnit` | yes | meshes, Xform hierarchy, preview-surface materials, face subsets, package textures as embedded images |

`iron formats` prints this from the live registry, so it is never out of date.

## Detection

Decided from the bytes, with the extension as a tiebreaker, and reported with a
confidence:

| Confidence | Means |
|---|---|
| `Certain` | the contents carry an unambiguous signature |
| `Likely` | the contents are consistent with what the extension names |
| `Extension` | only the extension supports the conclusion |

Two cases make this worth doing properly.

**STL.** ASCII and binary share an extension. An ASCII file opens with `solid`,
but so does the 80-byte *name field* of a binary STL written by several tools.
The distinguishing test is whether `facet` appears in the text. This engine's
own writer starts its header with `IronGeometryConverter` rather than `solid`, so it does
not lay that trap for others.

**PLY.** Announces its own encoding on line two, which is the only reliable way
to tell ASCII from binary.

## Units are the thing that goes wrong

Very little is lost translating triangles. What is lost is context.

A file that declares its own units is **authoritative**, and `assume_frame` is a
*fallback* for formats that declare nothing — never an override. STEP says
millimetres; that means millimetres whatever the caller guessed.

`unitless` is a real value, distinct from metres. STL and raw point clouds
declare nothing, and recording "unknown" means a later conversion declines to
rescale rather than multiplying by a factor nobody checked.

## Per-format notes

### STL

The worst format still in daily use and the most important to get right. No
units, names, colours, hierarchy or vertex sharing.

Two decisions. The file's stated per-facet normals are **ignored** — they are
redundant with the winding and wrong in a large fraction of real files, and a
reader that trusts them produces geometry whose shading disagrees with its own
topology. And the mesh is left **unwelded**, because welding is a lossy decision
with a tolerance, and doing it silently on import would make two files that
differ only in tessellation compare equal. Weld explicitly with
`postprocess weld_vertices` or `prepare_for printing`.

### OBJ

Indexes positions, texture coordinates and normals *separately*: a face corner
is `v/vt/vn`, and the three indices are unrelated. That is strictly more
expressive than a GPU vertex buffer, and converting between them is where most
readers go wrong — either discarding the UVs or duplicating every vertex. This
reader keeps positions shared and stores UVs and normals **per corner**, which
is exactly what the format means and loses nothing, texture seams included.

Negative indices — counting backwards from the end, used exclusively by several
CAD exporters — are handled.

MTL round-trips base colour, transparency, index of refraction, emission,
roughness and texture slots. `Tr` and `d` are the same quantity written the
opposite way round, which is how models import fully invisible; both are read
correctly.

`illum 0` (colour without lighting) is recorded as the `unlit` extra, the same
way glTF's `KHR_materials_unlit` is, and written back as `illum 0`.

### PLY

The only widely supported format whose header declares its own schema, which
makes it the natural carrier for per-vertex data the engine cannot anticipate.

The reader is driven by that header. Recognised names become typed attributes,
and **anything unrecognised is still read, still typed, and still carried
through** — a scan pipeline's custom confidence or classification column is
often the entire reason the file exists.

Both `vertex_indices` and `vertex_index` are accepted, because files in the wild
use both. Binary big-endian is declined loudly rather than misread.

### glTF / GLB

The closest thing to a universal runtime format, and the only one here carrying
a scene graph, instancing, PBR materials *and* a declared unit at the same time.

Specified as Y-up, right-handed, metres — and, unusually, it means it. So an
export **converts** rather than writing as-is. That conversion is where the
engine earns its keep: sending a Z-up millimetre CAD part to a Y-up metre
runtime is exactly the trip that otherwise produces a model lying on its side at
a thousand times its size.

The reader implements the whole glTF 2.0 accessor model — interleaved views read
with their `byteStride`, `sparse` substitution, `normalized` integers, and the
four-byte column padding of small matrices — with every read bounded by its
buffer view as well as its buffer.

| glTF | Document | |
|---|---|---|
| node hierarchy, TRS or matrix | scene nodes | both ways |
| a mesh used by several nodes | one mesh, several nodes | both ways |
| `TRIANGLES`, `TRIANGLE_STRIP`, `TRIANGLE_FAN` | triangle mesh | strips and fans unrolled on read |
| `POINTS` | point cloud | both ways |
| `NORMAL`, `TANGENT`, `TEXCOORD_n`, `COLOR_n` | `normal`, `tangent`, `uv`/`uvN`, `color`/`colorN` | both ways |
| `_NAME` application attributes | attribute `NAME` | both ways |
| primitives sharing vertex data | one mesh with a per-face `material` | both ways |
| primitives with their own vertex data | a child node per material | read |
| metallic-roughness PBR, alpha mode, texture URIs | `Material` | both ways |
| `KHR_materials_emissive_strength`, `KHR_materials_ior`, `KHR_mesh_quantization` | folded into the values | both ways |
| `KHR_texture_transform` | material extra `<slot>_transform`, the extension's JSON | both ways |
| `extras` on nodes and materials | node metadata, material extras | both ways |

Four decisions worth knowing:

- **Corner and face attributes split vertices on export.** glTF attributes are
  per vertex, so an OBJ's UV seams, a flat normal or a solver's per-face result
  would otherwise be dropped — which this writer used to do. A vertex is split
  once per distinct combination of values its corners carry, and no further.
- **The scene graph is written as it is.** One glTF node per document node, with
  its local transform, and one glTF mesh per distinct geometry-and-material
  combination. A part placed a thousand times is stored once.
- **A required extension the reader lacks is refused by name.** Draco and
  meshopt compression are the cases that matter: their accessors carry no
  buffer view, which the specification defines as zeros, so reading past the
  extension would not fail — it would put every vertex at the origin.
- **The default scene is the one `scene` names**, and with no scene at all the
  roots are the nodes no other node claims as a child.

Read and reported in the provenance, never dropped silently: lines (the
document's curves cannot be placed in a scene), skins and `JOINTS_n`/`WEIGHTS_n`,
animations, morph targets, cameras, extensions used but not implemented, and
images embedded in the file's buffers — a `Material` holds texture references,
so an image beside the file keeps its URI and one inside it does not.

The writer's output is checked against the specification's structural rules by
[`scripts/gltf_check.py`](../scripts/gltf_check.py), written from the
specification rather than from the writer — 156 files across every format the engine reads, and their re-exports,
all clean. The same checker finds the empty top-level arrays the previous
writer produced for a document with no meshes.

### USDA

What Omniverse and Isaac Sim are built on. It states its own `metersPerUnit` and
`upAxis`, so a file is self-describing in the way STL is not; both are read and
written.

Exported meshes carry `subdivisionScheme = "none"`. Without it USD renderers
subdivide them, and a CAD part arrives visibly rounded off at every edge.

Materials are read as the binary reader reads them, so the two give equal
materials for the same stage. A `Material` whose `outputs:surface` reaches a
`UsdPreviewSurface` shader becomes a document material: `diffuseColor`,
`opacity`, `metallic`, `roughness`, `emissiveColor` and `ior` as linear values
(USD stores them linear), and each input that connects to a `UsdUVTexture`
(through the interface inputs of materials and node graphs) as a texture slot
named by its file: `base_color`, `opacity`, `metallic`, `roughness`, `emissive`,
`normal`, `occlusion`, with one image driving both metallic and roughness
stored as `metallic_roughness`. A texture's `inputs:scale` is the factor, and an
`opacityThreshold` makes the material a `MASK`. A mesh takes the material of the
nearest `rel material:binding` on itself or an ancestor as its node's material;
`GeomSubset` children of faces with a binding become the per-face
`names::MATERIAL` attribute (indices into the document's materials, -1 for the
node's). Materials are made where they are used, so one nothing binds is not
read. Surfaces that are not `UsdPreviewSurface` and shader nodes other than
`UsdUVTexture` are counted in the provenance. Texture paths stay as the layer
states them, except in a package (below). The writer writes materials back:
a `UsdPreviewSurface` per material with its constants and texture files, the
mesh's binding and one `GeomSubset` per material of a per-face binding. A
texture that is an `embedded:<n>` reference has no file to name and is not
written.

Binary `.usdc` (and `.usd` files that are binary) and packaged `.usdz` are
read by `iron-cad`'s own port of cadmpeg 0.6.12's USD decoder (Apache-2.0),
always built in: crate versions 0.0.1 to 0.9.0, with USD's LZ4 framing and
integer compression. The document is the one the USDA reader gives for the same
stage, in the stage's own `metersPerUnit` and `upAxis`: meshes with normals,
`st` and display colours, the Xform hierarchy (first time sample of animated
ops), `UsdPreviewSurface` materials and `GeomSubset` face bindings. A package
whose root layer is text goes to the USDA reader. Not read, and listed in the
provenance: skeletons and skinning (bind pose is read), animation beyond the
first sample, lights, cameras, and references, payloads and sublayers to other
files. Writing the binary forms is not implemented:
the crate format is versioned and compressed, and an approximation would
produce files that appear to work and then fail inside the runtime.

In a package, a texture path that names a member of the zip, resolved against
the root layer's directory with `./` and `..` folded, is carried as an embedded
image, as glTF's are: the material reads `embedded:<n>` and
`UsdBinaryImporter::read_with_images` returns the member's still-encoded bytes
as entry `n` (with a mime type from the bytes' signature), for a crate root and
a text root alike. A path with no member keeps its path and the provenance says
so; every member read is size-limited. `Importer::read` returns the same
document without the bytes.

### STEP

The one format here carrying exact geometry, real units and assembly structure
together. The reader parses the Part 21 entity graph, recovers the declared
unit, and builds B-rep topology preserving analytic surfaces **as analytic** — a
hole recognised as a cylinder can be drilled; the same hole delivered as a
spline patch has to be machined.

What the reader keeps of the topology, so that nothing downstream has to guess it:

- `EDGE_CURVE.same_sense` is built into the curve: a circle an edge runs against
  has its axis reversed, so every arc runs counter-clockwise about its stored
  axis from its start vertex to its end vertex, and a spline is reversed.
- Circle and ellipse edges cover the arc between their vertices, not the whole
  curve. An ellipse becomes an exact rational quadratic NURBS arc.
- `FACE_BOUND` / `FACE_OUTER_BOUND` orientation flags are applied: a bound marked
  `.F.` has its loop reversed, and the face is marked `loops_oriented`, which
  tells the tessellator to trust the loops' direction instead of inferring it. A
  face with any bound that gives no flag keeps the inference.
- `B_SPLINE_CURVE_WITH_KNOTS` and `B_SPLINE_SURFACE_WITH_KNOTS` are read, as are
  the Bezier, uniform and quasi-uniform forms and the rational variants written
  as complex entities. A spline that does not validate is left unread.
- `SURFACE_CURVE`, `SEAM_CURVE` and `TRIMMED_CURVE` are unwrapped to the 3-D
  curve they carry.
- **Colours.** `STYLED_ITEM` and `OVER_RIDING_STYLED_ITEM` are followed through
  `PRESENTATION_STYLE_ASSIGNMENT`, `SURFACE_STYLE_USAGE`, `SURFACE_SIDE_STYLE`,
  `SURFACE_STYLE_FILL_AREA`, `FILL_AREA_STYLE` and `FILL_AREA_STYLE_COLOUR` to a
  `COLOUR_RGB` or a `DRAUGHTING_PRE_DEFINED_COLOUR` (red, green, blue, yellow,
  magenta, cyan, black, white); `SURFACE_STYLE_RENDERING` and a
  `SURFACE_STYLE_TRANSPARENT` give the alpha. The most specific item wins: a face's
  own colour, then its shell's, then its solid's, then its shape
  representation's; among items naming the same thing, the last in the file. A
  part's colour is the same in every instance of it: a styled item that colours
  one placed instance differently (through a `MAPPED_ITEM` or an assembly
  representation) is not applied, and colours on products are not read. STEP
  colours are sRGB and become the document's linear `Material`s, one per distinct
  colour. A coloured face carries its material index (`Face.material`), which
  tessellation turns into the mesh's per-face `material` attribute (`-1` for an
  uncoloured face); a coloured faceted solid puts the material on its node.
- **Assemblies.** Each `NEXT_ASSEMBLY_USAGE_OCCURRENCE` becomes a scene node
  placed by its `CONTEXT_DEPENDENT_SHAPE_REPRESENTATION` /
  `ITEM_DEFINED_TRANSFORMATION`, and `MAPPED_ITEM`s are placed by their
  representation map. A part used twice is two nodes sharing one B-rep. A file
  with no product structure is one B-rep at the origin, as before. Cycles and
  absurd depth are cut.

`FACETED_BREP` is read into a mesh directly, and faceted b-rep is what export
writes: a legitimate AP203 solid that opens in any CAD system, and emphatically
not a reconstruction of exact surfaces. This engine has no kernel and will not
pretend the tessellated cylinder it writes is a cylinder.

### 3MF

A zip package whose `3D/3dmodel.model` is XML. Each mesh object is stored once and
instanced by every use; `<components>` become child nodes with their 3x4
transforms and `<build>` items place objects in the scene. The `unit` attribute
sets the document's length unit (default millimetre). Base materials and colour
groups are kept, with colours converted from sRGB to the linear values the
document holds. Texture groups, composite and multi-properties materials, the
slice and beam-lattice extensions and production-extension components in other
package parts are recorded in the provenance rather than dropped silently. A
transform with shear is decomposed the way every reader here decomposes one,
which drops the shear. Read only. Needs the default-on `threemf` feature; without
it the format is still detected and says that this build cannot read it.

### Gaussian splats: `.splat` and SPZ

Both are carried as a point cloud with exactly the attributes of a 3DGS PLY
(`f_dc_*`, `opacity` as a logit, `scale_*` as a log, `rot_*` as w,x,y,z, and
`f_rest_*` for higher-order SH), and the document is tagged in its metadata
(`gaussian_splats`, `sh_degree`), so one splat consumer handles every source.

`.splat` is the antimatter15 layout, 32 bytes per splat with no header, so there
is no signature and the extension decides. SPZ is Niantic's gzip-compressed
format (versions 2 and 3 checked against a reference reader, version 1 not against a real file), detected by its magic; it needs the default-on `spz`
feature. Both are read only.

### COLLADA

XML, 1.4.1 and 1.5. Triangles, polylists, polygons, fans and strips are all
triangulated, with per-corner normals, the lowest texture-coordinate set and
colours. A mesh whose primitives use different materials keeps one mesh with
the per-face `material` attribute. The node hierarchy composes `<matrix>`,
`<translate>`, `<rotate>`, `<scale>` and `<lookat>` in file order; `instance_node`
and repeated `instance_geometry` share one mesh; `instance_controller` gives the
unskinned bind-pose geometry. `profile_COMMON` phong, blinn, lambert and
constant effects become materials: diffuse colour or texture, emission,
transparency in all four `opaque` modes, shininess as a roughness estimate,
`double_sided`; constant shading is tagged `unlit`. The asset's `meter` and
`up_axis` set the document's unit and frame. Animations, cameras, lights, skin
weights, morph targets, lines and polygon holes are noted in the provenance, not
read. Shear in a node transform is lost, as for 3MF. Read only.

### 3DS

The 3D Studio chunk format, every chunk length checked against its parent.
Meshes keep their per-face materials and per-vertex texture coordinates;
smoothing groups split vertices by group and give area-weighted normals.
`MASTER_SCALE` scales positions; the format declares no unit. Vertices are
stored in world space, as the file has them, so nodes carry identity
transforms; the keyframer's hierarchy arranges the nodes, and each object's mesh
matrix, pivot and first position key are kept in node metadata. Instances in
the keyframer are empty marker nodes, not shared meshes. Materials carry
diffuse (as the base colour), ambient and specular, transparency, shininess,
self-illumination, two-sidedness and diffuse, bump and self-illumination map
names. 3DS writes each colour twice, in a main chunk and a "linear" twin that
real files fill with the same display values; both are read as sRGB and
converted to linear, the main chunk winning. Lights, cameras and
animation beyond the first position key are noted in the provenance. Read only.

### FBX

Binary FBX 7.0 to 7.7, with both the 32-bit and the 64-bit (7500 and later)
record layouts and raw or zlib-compressed arrays, and ASCII FBX 7.x; FBX 6 and
earlier is refused with a request to re-export. Meshes are fan-triangulated;
normal, UV (every set: `uv`, `uv1`, ...) and colour layers are read in all four
mapping modes, and a layer that cannot be applied is noted. Material layers
become the per-face `material` attribute. A geometry used by several models is
one mesh placed by several nodes. Node transforms follow the full FBX chain
(offsets, pivots, pre- and post-rotation, every rotation order, defaults from
the property templates); the geometric transform is baked into the mesh, with
winding reversed when it mirrors. `GlobalSettings` gives the axes and unit.
Materials take diffuse and emissive colour times their factors, alpha from
`Opacity` or `TransparencyFactor`, shininess as a roughness estimate, and
texture file names for ten slots. Animation, skinning, blend shapes, cameras
and lights (kept as empty nodes), curves and embedded media are noted in the
provenance, not read. Every array length and decompressed size is checked before
anything is allocated. Read only.

### DXF

A stream of group-code and value pairs. Reads `3DFACE`, `LINE`,
`POLYLINE`/`VERTEX`, `LWPOLYLINE` and `POINT`, and **reports what it skipped** —
dimensions, hatches and text have no geometric meaning here, and dropping them
without saying so would make a converted drawing look complete when it is not.

A triangular `3DFACE` repeats its third corner as the fourth; treating that
literally would put a zero-area corner on every triangle in the file.

Face colours are read: an entity's true colour (group 420), else its AutoCAD
Color Index (group 62) in the standard palette, where `BYLAYER` (or no index)
takes the colour from the `LAYER` table. Each distinct colour becomes a linear
material named `dxf-RRGGBB`; one colour throughout goes on the node, several go
in the per-face `material` attribute. `BYBLOCK`, and a layer the drawing does
not colour, leave the face without a material rather than guessing one.
Colours are not written back yet.

### VTK

Legacy `.vtk` (ASCII and big-endian binary) `POLYDATA` and
`UNSTRUCTURED_GRID`, and XML `.vtp` and `.vtu` with ASCII, base64 or appended
data, raw or compressed with zlib, LZMA (xz) or LZ4, with 32- or 64-bit headers, in either byte order;
multi-piece files are concatenated. Surface cells are fan-triangulated; volume
cells (tetrahedra, hexahedra, voxels, wedges, pyramids and the corners of their
quadratic forms) give their outer boundary, faces shared by two cells dropped.
Point data is carried on vertices and cell data on faces, repeated for every
triangle a cell produced; normals, 2-D texture coordinates and colours become
the engine's own attributes. A file with no surface cells is a point cloud.
Lines, polyhedra, field data and lookup tables are noted in the provenance.
Refused, with a message: structured, rectilinear and image data, other
compressors, and bit and string arrays. Read only.

### XYZ and PCD

XYZ has no header at all, so the column layout is inferred and the inference is
**reported** in the provenance. Six columns are genuinely ambiguous —
`x y z r g b` and `x y z nx ny nz` are both common — and are told apart by
whether the trailing three values look like a unit vector, which a normal is and
a colour essentially never is. A ragged file is refused rather than guessed at.

PCD has a real header naming its fields. `NaN` rows are how PCD marks a sample
the sensor did not get, so they are dropped rather than treated as corruption.

### IGX

The engine's own tiled container. The manifest sits at the front, so a reader
knows the model's bounds, unit, tile count and each tile's position in space
before fetching any payload. See [ARCHITECTURE.md](ARCHITECTURE.md) for why
tiles are self-contained and what that costs.

### IGES

Read by `iron-cad`, the engine's own port of cadmpeg 0.6.12's IGES decoder
(Apache-2.0, see `docs/PORTING.md`), always built in. The exact B-rep goes into
`iron-geom` and is tessellated on read: one mesh per body, in millimetres
(`CAD_MM`) from the Global section's unit flag and model scale.

- Curves: lines, arcs, ellipses, copious data, splines (112, 126), composite
  curves, and 124 transforms chained through their own matrix pointers. Reals
  keep the precision of the digits written, so rotation matrices printed to a
  few digits are still accepted as rotations.
- Surfaces: planes, ruled, revolved and swept (kept analytic when they are
  really a plane, cylinder, cone, sphere or torus; otherwise exact NURBS),
  NURBS (128) and the analytic 190–198.
- Faces and solids: trimmed (144, holes included) and bounded (143) surfaces,
  141/142 boundaries, 186 manifold solids with 502–514 topology; subfigures
  (308/408) and groups (402) are expanded.
- Orientation: trimmed faces take their side from their own loops, are made to
  agree across shared edges, and a closed shell with negative volume is turned
  inside out.
- Colour: 314 colour definitions and directory colours, as linear materials;
  an open body's materials are two-sided.
- Not read, and listed with counts in an `import_iges_skipped` provenance
  record: 104 hyperbolas and parabolas, 130 offset curves, 140 offsets of
  non-analytic surfaces, 412/414 CSG, views and annotation. Binary and
  compressed IGES are refused, as is a file with no Terminate section.

Metadata records `cad_format` = `iges` and the IGES version. Read only.

### ACIS (SAT, SAB)

Read by `iron-cad`, the engine's own port of cadmpeg 0.6.12's ACIS decoder
(`cadmpeg-asm` and `cadmpeg-codec-sat`; Apache-2.0), always built in. Text
(`.sat`, `.smt`) and binary (`.sab`, `.smb`) streams, ACIS and ASM branches,
legacy (below 700), 700+ and extended save formats. The exact B-rep goes into
`document.breps`, in millimetres from the header's scale.

- Topology: bodies, lumps, shells and subshells, faces, loops, coedges, edges,
  vertices, including the tolerant forms. Face and coedge senses are honoured;
  a closed shell with negative volume is turned over (or, beside an outer
  shell, kept as a void).
- Surfaces: planes, cones and cylinders (elliptic ones as exact NURBS),
  spheres, tori, and splines through their stored B-spline. Curves: lines,
  ellipses and circles, intcurves through their stored B-spline.
- Body transforms (rotation, reflection, uniform scale, translation); colour
  attributes (`rgb_color`, Autodesk true colour, `entatt_color`) as linear
  materials, face before body.
- Not read, and counted in an `import_sat_skipped` record: wires, pcurves,
  other attributes, procedural splines with no stored approximation, and
  sheared or unevenly scaled bodies. Compressed streams, unknown save formats
  and streams with no terminator are refused.

No real ACIS files were available, so the port is checked against hand-written
streams, where it reads everything cadmpeg reads and is exact where cadmpeg is
not. Until real files have been through it, a file the port refuses is offered
to cadmpeg when the `native-cad` feature is on, and the provenance says so.
Read only.

### OpenCascade BREP and FreeCAD

Read by `iron-cad`'s own port of cadmpeg 0.6.12's FreeCAD decoder
(Apache-2.0), always built in.

**BREP** (`.brep`, `.brp`; recognised by its `CASCADE Topology` banner): text
V1–V3 and binary V1–V4. Planes, cylinders, cones, spheres, tori,
Bezier/B-spline surfaces (rational and periodic), trimmed surfaces, offsets of
analytic surfaces, extrusions and revolutions (analytic where they are, exact
NURBS otherwise); lines, circles, ellipses, parabolas, Bezier/B-spline and
trimmed curves (hyperbolas and offset curves as polylines). Orientations and
locations compose down the compound/solid/shell/face/wire/edge tree; closed
shells are made outward, voids kept. Parameter curves and stored
triangulations are not read. OpenCascade stores no unit, so millimetres are
assumed and said. F3D's `cheese.brep` matches the STEP reader's area and
volume exactly; cadmpeg refused it, and every real binary BREP, over OCCT's
9-byte root record.

**FreeCAD** (`.FCStd`): each visible object's shape, placed by its containers
(App::Part, Assembly, groups, link groups) and `App::Link`s, coloured from
`ShapeAppearance`, `DiffuseColor` (per face where it lists one per face) or
`ShapeColor`, as linear materials. PartDesign body members and tool shapes are
hidden. Sketches, drawings, feature trees, transparency, link arrays and links
to other documents are not read, and are counted in an
`import_freecad_skipped` record. No real FCStd files were to hand, so the port
is checked on hand-built packages; until real files have been through it, one
the port refuses is offered to cadmpeg when `native-cad` is on, and the
provenance says so.

### Creo View (PVZ)

Read by `iron-cad`'s own port of cadmpeg 0.6.12's Creo View decoder
(Apache-2.0), always built in. A `.pvz` package's structure (binary PVS
0301–0305, or XML) becomes scene nodes with their placements (metres into
millimetres) and property metadata. Each part brings its exact B-rep where the
package stores one (planes, cylinders, cones, spheres, tori and NURBS; lines,
circles and NURBS edges; closed shells as solids, open ones as sheets) and its
`.ol` display mesh otherwise. Appearances become linear materials: one shared
appearance as the node's colour, differing ones per face. Not read: texture
coordinates, patch groups, illustrations and palettes; edge polylines are only
counted. No real Creo View files were to hand, so the port is checked on
cadmpeg's own test packages, where it reads everything cadmpeg reads and puts
cones on the right side of their apex, which cadmpeg does not. Until real files
have been through it, one the port refuses is offered to cadmpeg when
`native-cad` is on, and the provenance says so.

### Rhino (3DM)

Read by `iron-cad`'s own port of cadmpeg 0.6.12's openNURBS decoder
(Apache-2.0), always built in: archive versions 2–5 and 50–90 (version 1 is
refused). The file's unit is baked into millimetres (`CAD_MM`); a file with no
unit keeps its values, unitless. B-rep objects become exact B-reps (planes,
NURBS surfaces, and revolutions and sums recognised as cylinders, cones,
spheres and tori where they are), with the object's cached render mesh used
for a face that cannot be built, and said; extrusions become B-reps with their
caps and holes; mesh objects (raw or compressed) become meshes with normals,
UVs and vertex colours. Block instances are nodes placing one shared geometry.
Colour comes by layer, object or material, as linear materials; hidden objects
and layers stay as hidden nodes. Not read, and counted in the provenance: SubD,
points and point clouds, loose curves, annotations, hatches, history, and the
pre-2002 B-rep layout. No real Rhino files were to hand, so the port is checked
on hand-built archives, where it matches cadmpeg on boxes in every archive
version and also places instances and reads the extrusions, cylinders and
spheres cadmpeg refuses. Until real files have been through it, one the port
refuses is offered to cadmpeg when `native-cad` is on, and the provenance says
so.

### Native CAD formats

SolidWorks, CATIA V5, Siemens NX, PTC Creo, Inventor,
Fusion 360 is read through
[cadmpeg](https://github.com/cadmpeg/cadmpeg) 0.6.12, under the default
`native-cad` feature of `iron-formats`. Most of these formats are proprietary
and undocumented; cadmpeg decodes them under clean-room rules, from legally
possessed files and public documentation, never from vendor SDKs. Building with
`--no-default-features` drops the dependency; the formats are still recognised
and named, and reading one says no reader is built in.

What arrives:

| cadmpeg model | Document |
|---|---|
| a body | one mesh, tessellated face by face and welded at shared edge samples, so a solid is closed and has a volume |
| a body's placement and colour | applied to the mesh; colour as a linear `Material` |
| a face's colour | a linear `Material`, one per distinct colour, indexed by the mesh's per-face `material` attribute (`-1` where a face has none and takes its body's) |
| an open body (surfaces with no closed shell, as IGES trimmed surfaces often are) | its materials are two-sided, and an uncoloured one gets a neutral two-sided material: a sheet has no inside, so nothing says which side faces the viewer |
| a product occurrence | a scene node with its placement relative to its container, and a child per body |
| a part used by several occurrences | one mesh, several nodes |
| a reference to another file | a node with `external_reference` metadata; not followed |
| a body with no decodable exact geometry | the display tessellation the CAD system saved, if any |
| each reported loss | an `import_cad_loss` provenance record (the first 25) |

Units are always millimetres: cadmpeg normalises every format to them, so the
file's own unit is honoured and `assume_frame` is not consulted. The document's
metadata records `cad_format` (what the contents turned out to be) and
`cad_support_level` (cadmpeg's L0–L9 rating for that format).

**The extension proposes; the contents decide.** `.prt` is offered to both the
NX and the Creo decoders, and a file whose bytes belong to another format is
read as that format, with a provenance record saying so. IGES, Rhino, ACIS
binary and USD crate files are recognised from their first bytes alone.

**Support varies by format**, because the decoders are at different stages.
At 0.6.12, cadmpeg rates Fusion 360 L5;
CATIA, Inventor and SolidWorks L3; NX and
Creo L1. A file that opens but yields nothing meshable is refused with an error
naming the format and level reached, rather than returned empty. STEP itself
stays with the engine's own reader, which keeps exact analytic surfaces in its
B-rep.

**Read-only.** cadmpeg's encoders start from an exact B-rep, and the engine's
documents are meshes; writing a SolidWorks or CATIA file from triangles would
be a different project.

**Containment.** These decoders are third-party code parsing undocumented
binaries. Each decode runs on its own thread with a 64 MiB stack inside
`catch_unwind`, so a decoder panic becomes an error rather than a crashed host.
An abort — allocation failure, or a stack overflow beyond that depth — cannot be
caught in-process; for hostile input, run the conversion in a separate process.

## Conversion warnings

Most conversions succeed while discarding the point of the model.
`Registry::conversion_warnings` answers *before* doing it:

```
$ iron convert bracket.step part.stl
lost in conversion: the node hierarchy will be flattened and instancing baked, so
  a repeated part is written once per placement; normals, texture coordinates,
  colours and material assignments will be dropped; the target format records no
  unit, so the receiving program will have to be told what the numbers mean
```

## Post-processing

Readers stay faithful; adaptation is a declared, inspectable pipeline.

Steps are **reordered into a working sequence automatically**, because they
depend on each other: welding must precede degenerate removal (a crack's faces
are not degenerate until the crack is closed), orientation needs a closed mesh,
and normal generation must come last because anything that moves or merges
vertices invalidates it.

| Preset | For |
|---|---|
| `rendering` | triangulate, drop degenerates, smooth normals, reorder vertices |
| `printing` | weld, repair, triangulate, unify winding, orient outward |
| `simulation` | bake transforms, weld, repair, split bodies, orient outward |
| `faithful` | change nothing; only check soundness |

Every step reports what it changed. A pipeline that silently deleted 40% of a
model is otherwise indistinguishable from one that did nothing, until much later.
