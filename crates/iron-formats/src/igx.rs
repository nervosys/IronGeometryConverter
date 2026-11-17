//! The native `.igx` container, as an importer and exporter.
//!
//! A thin bridge onto `iron_store`, so that the engine's own tiled format takes
//! part in format detection, the registry and the CLI like any other. The
//! interesting machinery — content-addressed chunks, spatial tiling, the
//! front-loaded manifest — lives in [`iron_store`], not here.
//!
//! Note the asymmetry with every other writer in this crate: the others
//! serialise into memory, because that is how a reader wants them and how an
//! FFI boundary wants them. An `.igx` archive is written for the case where the
//! model does *not* fit in memory, so its writer streams to a path.

use crate::format::Format;
use crate::registry::{ExportContext, Exporter, ImportContext, Importer};
use iron_core::{IronError, Result};
use iron_geom::{Document, GeometryRef, Mesh};
use iron_store::{IgxReader, IgxWriter, WriteOptions, tile};

/// How many faces a tile holds by default.
///
/// Large enough that boundary-vertex duplication stays around a per cent, small
/// enough that a viewer fetching one tile fetches something useful. The value is
/// a starting point, not a law; [`IgxExporter::faces_per_tile`] overrides it.
pub const DEFAULT_FACES_PER_TILE: usize = 8192;

/// Reads `.igx`.
pub struct IgxImporter;

impl Importer for IgxImporter {
    fn format(&self) -> Format {
        Format::Igx
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        // Read straight from memory. This used to stage the bytes to
        // `irongeom-import-{pid}-{len}.igx` in the shared temp directory, a
        // name two same-size imports in one process share (each could read the
        // other's data) and any local user could pre-plant.
        Self::read_reader(IgxReader::from_bytes(bytes.to_vec())?, context)
    }
}

impl IgxImporter {
    /// Read an archive from a path, without staging.
    pub fn read_path(path: &std::path::Path, context: &ImportContext) -> Result<Document<f64>> {
        Self::read_reader(IgxReader::open(path)?, context)
    }

    fn read_reader(mut reader: IgxReader, context: &ImportContext) -> Result<Document<f64>> {
        let manifest = reader.manifest().clone();

        let mut document = Document::new(manifest.frame);
        for (key, value) in &manifest.metadata {
            document.metadata.insert(key.clone(), value.clone());
        }

        // Tiles are reassembled into one mesh. The tiled form is available to
        // callers that want it through `iron_store` directly; a `Document` is
        // by definition the in-memory form.
        let mut combined = Mesh::<f64>::new();
        for index in 0..reader.tile_count() {
            combined.append(&reader.read_tile(index)?.mesh);
        }
        combined.name = context.object_name();

        if combined.num_vertices() > 0 {
            // Every other importer in this crate validates before handing the
            // mesh over; this one did not, and `add_mesh_node` does not do it
            // for them. An `.igx` is this engine's own format, which is exactly
            // why the omission was easy to miss — but a file being ours says
            // nothing about who wrote the copy now being opened. A tile whose
            // indices point past its vertices would reach the document
            // unchecked and panic in whatever touched it first.
            combined.validate()?;
            document.add_mesh_node(combined, None)?;
        }
        document.record(
            "import_igx",
            format!(
                "{} tile(s), {} vertices, {} faces; boundary vertices remain duplicated across tile seams",
                manifest.tiles.len(),
                manifest.total_vertices,
                manifest.total_faces
            ),
        );
        Ok(document)
    }
}

/// Writes `.igx`.
pub struct IgxExporter {
    pub faces_per_tile: usize,
    /// Quantise positions to 16 bits per tile. Lossy; see
    /// [`iron_store::PositionEncoding`].
    pub quantize: bool,
}

impl Default for IgxExporter {
    fn default() -> Self {
        Self {
            faces_per_tile: DEFAULT_FACES_PER_TILE,
            quantize: false,
        }
    }
}

impl Exporter for IgxExporter {
    fn format(&self) -> Format {
        Format::Igx
    }

    fn write(&self, document: &Document<f64>, context: &ExportContext) -> Result<Vec<u8>> {
        let path = context
            .base_dir
            .as_ref()
            .map(|dir| dir.join(format!("{}.igx", context.object_name())))
            .ok_or_else(|| {
                IronError::refused(
                    "an .igx archive is written to a path, because it exists for models too large to hold in memory; no output directory was given",
                )
            })?;

        self.write_path(document, &path)?;
        // The bytes are returned as well, so the registry's uniform
        // write-to-memory contract still holds for archives small enough to
        // care. For a large one the caller should use `write_path`.
        std::fs::read(&path).map_err(|e| IronError::io("reading back archive", &path, e))
    }
}

impl IgxExporter {
    /// Write an archive directly to `path`, without materialising the bytes.
    pub fn write_path(&self, document: &Document<f64>, path: &std::path::Path) -> Result<()> {
        let mut combined = Mesh::<f64>::new();
        for (geometry, matrix) in document.scene.flatten() {
            if let GeometryRef::Mesh(id) = geometry
                && let Some(mesh) = document.mesh(id)
            {
                let mut placed = mesh.clone();
                placed.transform(&matrix);
                combined.append(&placed);
            }
        }
        if combined.num_faces() == 0 {
            return Err(IronError::precondition(
                "igx export",
                "at least one mesh face to tile",
                "the document contains no mesh geometry",
            ));
        }

        let tiles = tile::partition(&combined, self.faces_per_tile, 12)?;
        let options = if self.quantize {
            WriteOptions::quantized()
        } else {
            WriteOptions::default()
        };

        let mut writer = IgxWriter::new(path, document.frame).with_options(options);
        for (key, value) in &document.metadata {
            writer = writer.with_metadata(key.clone(), value.clone());
        }
        // The provenance travels with the archive, so a conversion chain stays
        // auditable across a save.
        for (i, entry) in document.provenance.iter().enumerate() {
            writer = writer.with_metadata(
                format!("provenance.{i:03}.{}", entry.operation),
                entry.detail.clone(),
            );
        }
        writer.write(&tiles, None)?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use iron_core::CoordinateFrame;
    use iron_geom::primitives;

    fn document() -> Document<f64> {
        let mut doc = Document::new(CoordinateFrame::CAD_MM);
        doc.add_mesh_node(primitives::sphere_mesh::<f64>(10.0, 32, 16), None)
            .unwrap();
        doc.record("test", "a note that should survive the archive");
        doc
    }

    fn temp_dir(name: &str) -> std::path::PathBuf {
        let dir = std::env::temp_dir().join(format!("irongeom-igx-{name}-{}", std::process::id()));
        let _ = std::fs::create_dir_all(&dir);
        dir
    }

    /// Bytes were staged to `irongeom-import-{pid}-{len}.igx`, so two
    /// same-size imports in one process shared a file and could read each
    /// other's data, and the predictable name could be pre-planted. Reading now
    /// never touches the filesystem: a file planted at the old name must be
    /// neither read nor overwritten, and concurrent equal-size archives with
    /// different content must each come back as themselves.
    #[test]
    fn concurrent_same_size_imports_do_not_share_a_staging_file() {
        let dir = temp_dir("concurrent");
        let mut archives = Vec::new();
        for (i, radius) in [1.0, 2.0].into_iter().enumerate() {
            let mut doc = Document::new(CoordinateFrame::CAD_MM);
            doc.add_mesh_node(primitives::sphere_mesh::<f64>(radius, 8, 4), None)
                .unwrap();
            let path = dir.join(format!("m{i}.igx"));
            IgxExporter::default().write_path(&doc, &path).unwrap();
            archives.push(std::fs::read(&path).unwrap());
        }
        // Sizes can differ by a few bytes between runs, so plant a file at the
        // old staging name for each archive rather than assuming they match.
        let planted: Vec<_> = archives
            .iter()
            .map(|a| {
                let path = std::env::temp_dir().join(format!(
                    "irongeom-import-{}-{}.igx",
                    std::process::id(),
                    a.len()
                ));
                std::fs::write(&path, b"planted").unwrap();
                path
            })
            .collect();

        let handles: Vec<_> = archives
            .into_iter()
            .map(|bytes| {
                std::thread::spawn(move || {
                    let mut seen = Vec::new();
                    for _ in 0..20 {
                        let doc = IgxImporter.read(&bytes, &ImportContext::default()).unwrap();
                        let top = doc.meshes[0]
                            .positions
                            .iter()
                            .map(|p| p.z())
                            .fold(f64::MIN, f64::max);
                        seen.push(top);
                    }
                    seen
                })
            })
            .collect();
        let got: Vec<Vec<f64>> = handles.into_iter().map(|h| h.join().unwrap()).collect();
        for path in &planted {
            let still_planted = std::fs::read(path).unwrap();
            let _ = std::fs::remove_file(path);
            assert_eq!(still_planted, b"planted");
        }
        assert!(
            got[0].iter().all(|v| (*v - 1.0).abs() < 1e-9),
            "{:?}",
            got[0]
        );
        assert!(
            got[1].iter().all(|v| (*v - 2.0).abs() < 1e-9),
            "{:?}",
            got[1]
        );
    }

    #[test]
    fn a_round_trip_preserves_geometry_and_the_frame() {
        let dir = temp_dir("roundtrip");
        let path = dir.join("model.igx");
        let source = document();

        IgxExporter::default().write_path(&source, &path).unwrap();
        let back = IgxImporter::read_path(&path, &ImportContext::default()).unwrap();

        assert_eq!(back.frame, CoordinateFrame::CAD_MM);
        assert_eq!(back.meshes[0].num_faces(), source.meshes[0].num_faces());
        assert!((back.meshes[0].surface_area() - source.meshes[0].surface_area()).abs() < 1e-9);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn provenance_travels_with_the_archive() {
        let dir = temp_dir("provenance");
        let path = dir.join("model.igx");
        IgxExporter::default()
            .write_path(&document(), &path)
            .unwrap();

        let back = IgxImporter::read_path(&path, &ImportContext::default()).unwrap();
        assert!(
            back.metadata
                .values()
                .any(|v| v.contains("survive the archive")),
            "{:?}",
            back.metadata
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_small_tile_budget_produces_several_tiles() {
        let dir = temp_dir("tiles");
        let path = dir.join("model.igx");
        IgxExporter {
            faces_per_tile: 64,
            quantize: false,
        }
        .write_path(&document(), &path)
        .unwrap();

        let reader = iron_store::IgxReader::open(&path).unwrap();
        assert!(reader.tile_count() > 4, "{}", reader.tile_count());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn quantised_archives_are_smaller() {
        let dir = temp_dir("quantized");
        let lossless = dir.join("lossless.igx");
        let lossy = dir.join("lossy.igx");
        let source = document();

        IgxExporter::default()
            .write_path(&source, &lossless)
            .unwrap();
        IgxExporter {
            quantize: true,
            ..Default::default()
        }
        .write_path(&source, &lossy)
        .unwrap();

        assert!(
            std::fs::metadata(&lossy).unwrap().len() < std::fs::metadata(&lossless).unwrap().len()
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn exporting_without_a_directory_explains_why() {
        let err = IgxExporter::default()
            .write(&document(), &ExportContext::default())
            .unwrap_err();
        assert!(err.to_string().contains("too large to hold"), "{err}");
    }

    #[test]
    fn exporting_a_document_with_no_meshes_is_refused() {
        let dir = temp_dir("empty");
        let err = IgxExporter::default()
            .write_path(&Document::default(), &dir.join("x.igx"))
            .unwrap_err();
        assert!(err.to_string().contains("no mesh geometry"), "{err}");
        let _ = std::fs::remove_dir_all(&dir);
    }
}
