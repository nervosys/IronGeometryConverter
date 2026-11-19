# Porting, not importing

IronGeometryConverter ports what it needs from third-party libraries into its
own crates instead of depending on them. Ported code can be read, fixed and
bounded here. A bug in an imported crate, like cadmpeg 0.6.12 rejecting
ordinary IGES rotations, waits on someone else's release.

The workspace's original foundations predate this rule: serde, serde_json,
thiserror, clap, blake3 and lz4_flex. Anything else is ported.

## Licences

| Source | Licence | Where its port lives | Port's licence |
|---|---|---|---|
| miniz_oxide, flate2 | MIT (chosen from MIT / Zlib / Apache-2.0) | `iron-codec::inflate` | MIT OR Apache-2.0, with the MIT notice in `THIRD-PARTY-NOTICES.md` |
| zip | MIT | `iron-codec::zip` | same |
| roxmltree | MIT (chosen from MIT / Apache-2.0) | `iron-codec::xml` | same |
| ego-tree (inside roxmltree) | ISC | `iron-codec::xml` | same, with the ISC notice |
| lzma-rs 0.3.0 | MIT | `iron-codec::lzma` | same |
| cadmpeg 0.6.12 | Apache-2.0 | `iron-cad` | **Apache-2.0 only**: a derivative of Apache-2.0 code cannot be offered under MIT, so the crate carries cadmpeg's licence and NOTICE, and states its changes |

A port records its origin in its module documentation: crate, version and the
files it follows. The licence text it owes goes in `THIRD-PARTY-NOTICES.md`.
Code under BSD-3-Clause or other licences whose obligations flow to
dependents is not ported. That is why IronWebCharCoding exists.

## Phases

| # | Work | Replaces | Status |
|---|---|---|---|
| 1 | `iron-codec`: inflate and deflate (+ zlib, gzip), ZIP reader and writer, XML parser | flate2, miniz_oxide, zip, roxmltree | done: 3MF and SPZ use them; the crates stay in the tree only through cadmpeg |
| 2 | Readers for VTK (legacy, XML), COLLADA, 3DS, FBX | (new formats) | done (VTK, COLLADA, 3DS, FBX); LZMA- and LZ4-compressed VTK XML read through `iron-codec::lzma` and `iron-codec::lz4` |
| 3 | `iron-cad`: IGES and SAT readers onto the engine's own B-rep and tessellator | cadmpeg-codec-iges, cadmpeg-codec-sat, cadmpeg-tessellate | done: IGES (`iron_cad::iges`) and ACIS (`iron_cad::acis`, `iron_cad::sat`) are the registry's readers, compared against cadmpeg in `iron-formats/tests/{iges,sat}_port.rs`; SAT falls back to cadmpeg for a file the port refuses until real ACIS files have been through it |
| 4 | `iron-cad`: the proprietary decoders (SolidWorks, Fusion 360, Inventor, CATIA V5, NX, Creo, Creo View, FreeCAD, Rhino, binary USD) | the remaining cadmpeg codecs | in progress: binary USD (`iron_cad::usd`) and FreeCAD with OpenCascade BREP (`iron_cad::freecad`, `iron_cad::brep`) Creo View (`iron_cad::pvz`) and Rhino (`iron_cad::rhino`) done, compared in `iron-formats/tests/{usd,freecad,pvz,rhino}_port.rs`; Inventor, NX, Creo, CATIA, SolidWorks and Fusion 360 remain |
| 5 | Remove cadmpeg | cadmpeg-* | planned |

cadmpeg stays until each format's port reads the reference files at least as
well as cadmpeg does. The switch happens format by format.
