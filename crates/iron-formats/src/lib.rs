// Every unsafe block in IronGeometryConverter lives in `iron-ffi`, where the C ABI
// requires it. This makes that confinement a compiler guarantee rather than an
// observation that holds until someone adds a block here.
#![forbid(unsafe_code)]

//! # iron-formats
//!
//! Getting 3D data in and out, without losing what matters.
//!
//! ## The three parts
//!
//! - [`format`] — what a file *is*, decided from its bytes rather than its
//!   extension, with a stated confidence.
//! - [`registry`] — one table of readers and writers, and a `Document` in the
//!   middle so that N formats need N readers and N writers rather than N²
//!   converters.
//! - [`postprocess`] — assimp's idea, restated: readers stay faithful, and the
//!   adaptation each consumer wants is a declared, inspectable pipeline.
//!
//! ## The formats
//!
//! | Format | Reads | Writes | Carries |
//! |---|---|---|---|
//! | STL (ASCII and binary) | yes | yes | loose triangles |
//! | OBJ + MTL | yes | yes | n-gons, per-corner UVs, materials |
//! | PLY (ASCII and binary) | yes | yes | arbitrary declared per-vertex fields |
//! | OFF | yes | yes | n-gons |
//! | glTF / GLB | yes | yes | scene graph, instancing, PBR |
//! | USDA | yes | yes | stage units, up-axis, mesh prims |
//! | STEP (AP203/214) | yes | faceted | exact surfaces, units, B-rep topology |
//! | DXF | yes | yes | 3-D faces, polylines, drawing units |
//! | XYZ / PCD | yes | yes | points with intensity and colour |
//! | IGX | yes | yes | everything, tiled and streamable |
//! | 3MF | yes | — | meshes, components, build transforms, units, base materials, colours |
//! | IGES | yes | — | exact solids, meshed on read ([`iges`], the engine's own port) |
//! | ACIS (SAT/SAB) | yes | — | exact solids ([`sat`], the engine's own port) |
//! | Rhino 3DM | yes | — | exact solids, meshes, block instances ([`rhino`], the engine's own port) |
//! | SolidWorks, CATIA V5, NX, Creo, Inventor | yes | — | exact solids, meshed on read |
//! | OpenCascade BREP, FreeCAD | yes | — | exact solids ([`brep`], [`freecad`], the engine's own ports) |
//! | Creo View | yes | — | product structure, exact solids or display meshes ([`creo_view`], the engine's own port) |
//! | Fusion 360 | yes | — | solids, meshed on read |
//! | USDC / USDZ | yes | — | meshes, hierarchy, materials ([`usdc`], the engine's own port) |
//!
//! The last three rows are the [`cad`] module, read through
//! [cadmpeg](https://github.com/cadmpeg/cadmpeg) under the default
//! `native-cad` feature. How much of each arrives depends on how far cadmpeg's
//! decoder for it has come; every import records cadmpeg's support level and
//! its list of what was lost.
//!
//! ## Example
//!
//! ```no_run
//! use iron_formats::{Registry, postprocess::Pipeline};
//! use iron_core::CoordinateFrame;
//! use std::path::Path;
//!
//! let registry = Registry::with_builtins();
//! let (mut document, detection) = registry.read_path(Path::new("bracket.step"))?;
//! println!("read as {} ({:?})", detection.format.name(), detection.confidence);
//!
//! // Adapt it for a simulator, and say what that cost.
//! for warning in registry.conversion_warnings(detection.format, iron_formats::Format::Glb) {
//!     eprintln!("note: {warning}");
//! }
//! Pipeline::for_simulation()
//!     .into_frame(CoordinateFrame::ISAAC_SIM)
//!     .apply(&mut document)?;
//! registry.write_path(&document, Path::new("bracket.glb"))?;
//! # Ok::<(), iron_core::IronError>(())
//! ```

pub mod brep;
#[cfg(feature = "native-cad")]
pub mod cad;
pub mod collada;
pub mod creo_view;
pub mod dxf;
mod fallback;
pub mod fbx;
pub mod format;
pub mod freecad;
pub mod gltf;
pub mod iges;
pub mod igx;
pub mod obj;
pub mod off;
pub mod ply;
pub mod points;
pub mod postprocess;
pub mod registry;
pub mod rhino;
pub mod sat;
pub mod splat;
pub mod spz;
pub mod step;
pub mod stl;
pub mod three_ds;
pub mod threemf;
pub mod usda;
pub mod usdc;
pub mod vtk;

pub use format::{Carries, Confidence, Detection, Format, detect, detect_path};
pub use postprocess::{Pipeline, PipelineReport, Step};
pub use registry::{Capabilities, ExportContext, Exporter, ImportContext, Importer, Registry};

use std::sync::Arc;

impl Registry {
    /// Every reader and writer this build ships with.
    pub fn with_builtins() -> Self {
        let mut registry = Self::empty();

        registry.register_importer(Arc::new(stl::StlBinaryImporter));
        registry.register_importer(Arc::new(stl::StlAsciiImporter));
        registry.register_importer(Arc::new(obj::ObjImporter));
        registry.register_importer(Arc::new(off::OffImporter));
        registry.register_importer(Arc::new(points::XyzImporter));
        registry.register_importer(Arc::new(points::PcdImporter));
        registry.register_importer(Arc::new(gltf::GltfImporter::json()));
        registry.register_importer(Arc::new(gltf::GltfImporter::glb()));
        registry.register_importer(Arc::new(step::StepImporter));
        registry.register_importer(Arc::new(usda::UsdaImporter));
        registry.register_importer(Arc::new(dxf::DxfImporter));
        registry.register_importer(Arc::new(igx::IgxImporter));
        registry.register_importer(Arc::new(threemf::ThreeMfImporter));
        registry.register_importer(Arc::new(splat::SplatImporter));
        registry.register_importer(Arc::new(spz::SpzImporter));
        registry.register_importer(Arc::new(vtk::VtkImporter::legacy()));
        registry.register_importer(Arc::new(vtk::VtkImporter::poly_data()));
        registry.register_importer(Arc::new(vtk::VtkImporter::unstructured()));
        registry.register_importer(Arc::new(collada::ColladaImporter));
        registry.register_importer(Arc::new(three_ds::ThreeDsImporter));
        registry.register_importer(Arc::new(fbx::FbxImporter));
        registry.register_importer(Arc::new(iges::IgesImporter));
        registry.register_importer(Arc::new(sat::SatImporter));
        registry.register_importer(Arc::new(brep::OcctBrepImporter));
        registry.register_importer(Arc::new(freecad::FreeCadImporter));
        registry.register_importer(Arc::new(creo_view::CreoViewImporter));
        registry.register_importer(Arc::new(rhino::RhinoImporter));
        registry.register_importer(Arc::new(usdc::UsdBinaryImporter));
        #[cfg(feature = "native-cad")]
        for &format in cad::FORMATS {
            registry.register_importer(Arc::new(cad::CadImporter::new(format)));
        }

        // PLY reads both encodings through one importer, but the registry is
        // keyed by format, so it is registered under both.
        registry.register_importer(Arc::new(PlyAscii));
        registry.register_importer(Arc::new(PlyBinary));

        registry.register_exporter(Arc::new(stl::StlBinaryExporter));
        registry.register_exporter(Arc::new(stl::StlAsciiExporter));
        registry.register_exporter(Arc::new(obj::ObjExporter));
        registry.register_exporter(Arc::new(off::OffExporter));
        registry.register_exporter(Arc::new(ply::PlyExporter::ascii()));
        registry.register_exporter(Arc::new(ply::PlyExporter::binary()));
        registry.register_exporter(Arc::new(points::XyzExporter));
        registry.register_exporter(Arc::new(points::PcdExporter));
        registry.register_exporter(Arc::new(gltf::GltfExporter::json()));
        registry.register_exporter(Arc::new(gltf::GltfExporter::glb()));
        registry.register_exporter(Arc::new(step::StepExporter));
        registry.register_exporter(Arc::new(usda::UsdaExporter));
        registry.register_exporter(Arc::new(dxf::DxfExporter));
        registry.register_exporter(Arc::new(igx::IgxExporter::default()));

        registry
    }
}

/// PLY under its ASCII format key. The reader is encoding-agnostic; it reads
/// whichever the header declares.
struct PlyAscii;
impl Importer for PlyAscii {
    fn format(&self) -> Format {
        Format::PlyAscii
    }
    fn read(
        &self,
        bytes: &[u8],
        context: &ImportContext,
    ) -> iron_core::Result<iron_geom::Document<f64>> {
        ply::PlyImporter.read(bytes, context)
    }
}

/// PLY under its binary format key.
struct PlyBinary;
impl Importer for PlyBinary {
    fn format(&self) -> Format {
        Format::PlyBinary
    }
    fn read(
        &self,
        bytes: &[u8],
        context: &ImportContext,
    ) -> iron_core::Result<iron_geom::Document<f64>> {
        ply::PlyImporter.read(bytes, context)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use iron_core::{CoordinateFrame, Vec3};
    use iron_geom::{Document, primitives};

    fn cube_document() -> Document<f64> {
        let mut doc = Document::new(CoordinateFrame::CAD_MM);
        doc.add_mesh_node(
            primitives::box_mesh::<f64>(Vec3::new(20.0, 10.0, 5.0)).with_name("part"),
            None,
        )
        .unwrap();
        doc
    }

    #[test]
    fn every_declared_format_has_a_reader() {
        let registry = Registry::with_builtins();
        for format in Format::ALL {
            if format.is_native_cad() && !cfg!(feature = "native-cad") {
                continue;
            }
            assert!(
                registry.can_read(*format),
                "{} has no importer",
                format.name()
            );
        }
    }

    #[test]
    fn every_declared_format_has_a_writer() {
        let registry = Registry::with_builtins();
        for format in Format::ALL
            .iter()
            .filter(|f| !f.is_native_cad() && !f.is_read_only())
        {
            assert!(
                registry.can_write(*format),
                "{} has no exporter",
                format.name()
            );
        }
    }

    #[test]
    fn a_cube_survives_a_round_trip_through_every_mesh_format() {
        // The property the whole crate exists for: the same solid, the same
        // volume, whichever format it travels through.
        let registry = Registry::with_builtins();
        let source = cube_document();
        let expected = 20.0 * 10.0 * 5.0;

        let mesh_formats = [
            Format::StlBinary,
            Format::StlAscii,
            Format::Obj,
            Format::PlyAscii,
            Format::PlyBinary,
            Format::Off,
            Format::Gltf,
            Format::Glb,
            Format::Usda,
            Format::Step,
            Format::Dxf,
        ];

        for format in mesh_formats {
            let bytes = registry
                .write_as(format, &source, &ExportContext::default())
                .unwrap_or_else(|e| panic!("writing {}: {e}", format.name()));

            let mut back = registry
                .read_as(format, &bytes, &ImportContext::default())
                .unwrap_or_else(|e| panic!("reading {}: {e}", format.name()));

            // Formats that do not share vertices need welding before a volume
            // is defined — which is exactly what the pipeline is for. The
            // placement is baked in too, because glTF keeps its unit conversion
            // on the node rather than in the vertex buffer, and the comparison
            // below is of world-space size.
            let mut pipeline = Pipeline::for_printing();
            pipeline.steps.push(Step::PreTransformVertices);
            pipeline
                .apply(&mut back)
                .unwrap_or_else(|e| panic!("repairing {}: {e}", format.name()));

            let mesh = &back.meshes[0];
            let scale = match format {
                // glTF is metres by specification, so a 20 mm part is 0.02 m and
                // its volume is smaller by a factor of a thousand cubed.
                Format::Gltf | Format::Glb => 1e-9,
                _ => 1.0,
            };
            let volume = mesh.volume().unwrap_or_else(|e| {
                panic!("{} did not produce a closed solid: {e}", format.name())
            });
            assert!(
                (volume - expected * scale).abs() < expected * scale * 1e-4,
                "{}: volume {volume}, expected {}",
                format.name(),
                expected * scale
            );
        }
    }

    #[test]
    fn a_point_cloud_survives_the_point_formats() {
        let registry = Registry::with_builtins();
        let mut doc = Document::new(CoordinateFrame::UNITLESS_Z_UP);
        let id = doc.add_cloud(iron_geom::PointCloud::from_points(vec![
            Vec3::new(1.0, 2.0, 3.0),
            Vec3::new(-4.0, 5.0, 6.0),
            Vec3::new(0.5, 0.25, 0.125),
        ]));
        let mut node = iron_geom::Node::new("scan");
        node.geometry.push(iron_geom::GeometryRef::PointCloud(id));
        doc.scene.add(node, None).unwrap();

        for format in [Format::Xyz, Format::Pcd, Format::PlyAscii] {
            let bytes = registry
                .write_as(format, &doc, &ExportContext::default())
                .unwrap();
            let back = registry
                .read_as(format, &bytes, &ImportContext::default())
                .unwrap();
            let points = back
                .clouds
                .first()
                .map(|c| c.positions.clone())
                .unwrap_or_default();
            assert_eq!(points, doc.clouds[0].positions, "{}", format.name());
        }
    }

    #[test]
    fn detection_identifies_everything_this_build_writes() {
        let registry = Registry::with_builtins();
        let source = cube_document();

        for format in [
            Format::StlAscii,
            Format::Obj,
            Format::PlyAscii,
            Format::PlyBinary,
            Format::Off,
            Format::Gltf,
            Format::Glb,
            Format::Usda,
            Format::Step,
        ] {
            let bytes = registry
                .write_as(format, &source, &ExportContext::default())
                .unwrap();
            let path = std::path::PathBuf::from(format!("model.{}", format.extension()));
            let detection = detect(&bytes, Some(&path)).unwrap();
            assert_eq!(
                detection.format,
                format,
                "{} was detected as {}",
                format.name(),
                detection.format.name()
            );
        }
    }

    #[test]
    fn a_cad_to_simulator_conversion_lands_at_the_right_size_and_orientation() {
        // The headline case: a Z-up millimetre STEP part into a Y-up metre
        // runtime, with the winding and the scale both handled.
        let registry = Registry::with_builtins();
        let step_bytes = registry
            .write_as(Format::Step, &cube_document(), &ExportContext::default())
            .unwrap();

        let (mut document, _) = registry
            .read(&step_bytes, &ImportContext::default())
            .unwrap();
        Pipeline::for_simulation().apply(&mut document).unwrap();

        let glb = registry
            .write_as(Format::Glb, &document, &ExportContext::default())
            .unwrap();
        let back = registry
            .read_as(Format::Glb, &glb, &ImportContext::default())
            .unwrap();

        let extents = back.bounds().extents();
        // 20 x 10 x 5 mm, Z-up, becomes 0.02 x 0.005 x 0.01 m, Y-up.
        assert!((extents.x() - 0.02).abs() < 1e-9, "{extents:?}");
        assert!((extents.y() - 0.005).abs() < 1e-9, "{extents:?}");
        assert!((extents.z() - 0.01).abs() < 1e-9, "{extents:?}");
    }
}
