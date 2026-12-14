# Changelog

All notable changes to this project are recorded here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and versions follow
[Semantic Versioning](https://semver.org/). Before 1.0, a minor version may
break the public API.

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

[0.1.0]: https://github.com/nervosys/IronGeometryConverter/releases/tag/v0.1.0
