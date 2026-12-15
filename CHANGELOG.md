# Changelog

All notable changes to this project are recorded here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and versions follow
[Semantic Versioning](https://semver.org/). Before 1.0, a minor version may
break the public API.

## [0.2.0] - 2026-12-15

### Breaking

- `igc_geom::brep::BrepEdge` has a new field, `material: Option<u32>`: the
  edge's colour, as an index into the document's material table, like
  `Face::material`. Code that builds a `BrepEdge` with a struct literal adds
  `material: None`. Serialised B-reps without the field still read.
- `igc_formats::step::Arg` has a new variant, `Typed(name, value)`, for typed
  values such as `LENGTH_MEASURE(1.5)`. `Arg::as_number` reads through it.

### Fixed

- The STEP reader lost every argument after a typed value: the value's `)`
  closed the list it was in. A `CURVE_STYLE` lost its colour that way, and so
  did any entity with a measure before its last argument.

### Added

- STEP curve colours (`CURVE_STYLE`) now reach the B-rep's edges, most specific
  first, as OCCT's XCAF and F3D apply them: an edge's own colour, then its
  face's, shell's, solid's and representation's.
- A STEP file of several products with no assembly over them reads as one
  named scene node per product, each with its own B-rep, rather than one B-rep
  named after the file. A file of one product reads as before, and so do
  products that share a solid, which would otherwise be drawn twice.

## [0.1.0] - 2026-12-14

First release. The crates are named `igc-*`, because several `iron-*`
names on crates.io belong to other projects; the `iron` command and the
`irongeometryconverter` shared library keep their names.

- An engine in thirteen crates: identifiers, units and tolerances
  (igc-core); forward- and reverse-mode differentiation (igc-autodiff);
  meshes, point clouds, NURBS, B-rep and scenes (igc-geom); content-addressed
  storage, streaming and level-of-detail tiling (igc-store); repair,
  smoothing, subdivision, decimation, measurement and optimisation (igc-ops);
  differentiable encodings for machine-learning consumers (igc-encode); a
  machine-readable ontology and the agent-facing world over it (igc-ontology,
  igc-agent); in-house DEFLATE, ZIP and XML (igc-codec); a C ABI (igc-ffi)
  and the `iron` command line (igc-cli).
- Reading and writing STL, OBJ, PLY, OFF, glTF/GLB, USDA, DXF, XYZ, PCD and
  IGX; faceted STEP export.
- Reading STEP, 3MF, Gaussian splats (`.splat`, SPZ), COLLADA, 3DS, VTK, FBX
  and binary USD (`.usdc`, `.usdz`).
- Native CAD reading in igc-cad (Apache-2.0), ported from cadmpeg onto the
  engine's own B-rep: IGES, ACIS, Rhino, OpenCascade BREP, FreeCAD and Creo
  View. SolidWorks, CATIA V5, Siemens NX, PTC Creo, Inventor and Fusion 360
  are read through cadmpeg.
- `VtkImporter::read_with_grid`, which hands the caller the validated VTK
  cells and point and cell arrays alongside the imported document, through
  `VtkGrid` and `VtkArray`.
- Host plugins for Blender, FreeCAD, Unreal, Isaac Sim, SolidWorks, AutoCAD,
  Python and .NET, all driving the engine through the C ABI.

See [docs/FORMATS.md](docs/FORMATS.md) for what each format carries.

Built from this repository, cadmpeg's `encoding_rs` is replaced by
[IronWebCharCoding](https://github.com/nervosys/IronWebCharCoding), which
builds its tables from Unicode/ICU data. Cargo does not carry that
replacement into published crates, so a project depending on the `igc-*`
crates from crates.io gets upstream `encoding_rs`, whose WHATWG index data is
BSD-3-Clause, unless it applies the same `[patch.crates-io]` itself.

[0.2.0]: https://github.com/nervosys/IronGeometryConverter/releases/tag/v0.2.0
[0.1.0]: https://github.com/nervosys/IronGeometryConverter/releases/tag/v0.1.0
