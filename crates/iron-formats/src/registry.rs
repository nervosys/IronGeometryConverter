//! The importer/exporter registry.
//!
//! ## Why readers take bytes and not paths
//!
//! Because the interesting sources are not always files. A model arrives from an
//! HTTP response, from a Blender buffer over the FFI boundary, from a chunk
//! store, from stdin. A reader signature built around `Path` forces every one of
//! those to write a temporary file first, which is both slow and a surprising
//! place for a pipeline to fail on a read-only filesystem.
//!
//! What a path *does* provide is context — the directory a `.mtl` or a glTF
//! `.bin` sits beside — so that is passed separately, in [`ImportContext`], and
//! is optional. A reader that needs a sidecar and cannot find one says so
//! rather than silently producing a model with no materials.

use crate::format::{Detection, Format, detect, detect_path};
use iron_core::{CoordinateFrame, IronError, Result};
use iron_geom::Document;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;

/// What a reader knows about where its bytes came from.
#[derive(Debug, Clone, Default)]
pub struct ImportContext {
    /// Directory to resolve sidecar files against, if there is one.
    pub base_dir: Option<PathBuf>,
    /// The original filename *stem*, used for naming the imported object.
    pub name: Option<String>,
    /// The original filename with its extension, used only to detect the format.
    ///
    /// Separate from `name` because the two want different things from the same
    /// path. `name` is what the object gets called, and nobody wants a mesh
    /// called `bracket.obj`; detection needs the extension and is helpless
    /// without it for the formats that carry no signature.
    ///
    /// Collapsing them cost real behaviour: `read_path` detected an OBJ file
    /// correctly while `for_path` followed by `read` refused the identical
    /// bytes — "no recognised signature and no extension to fall back on" —
    /// because the stem had already thrown the extension away. Two public APIs
    /// gave different answers for the same file.
    pub file_name: Option<String>,
    /// The frame to assume when the file declares none.
    ///
    /// A *fallback*, not an override. Several formats record no units at all —
    /// an STL is just numbers, and whether they are millimetres or inches is
    /// knowledge the file does not contain — so a caller who knows must be able
    /// to say. But a format that does declare its unit, such as STEP or USD, is
    /// authoritative: overriding what the file states would silently discard the
    /// one piece of information that makes the numbers mean anything.
    pub assume_frame: Option<CoordinateFrame>,
}

impl ImportContext {
    pub fn for_path(path: &Path) -> Self {
        Self {
            base_dir: path.parent().map(Path::to_path_buf),
            name: path
                .file_stem()
                .and_then(|s| s.to_str())
                .map(str::to_string),
            file_name: path
                .file_name()
                .and_then(|s| s.to_str())
                .map(str::to_string),
            assume_frame: None,
        }
    }

    pub fn assuming(mut self, frame: CoordinateFrame) -> Self {
        self.assume_frame = Some(frame);
        self
    }

    /// Read a file referenced by the one being imported.
    pub fn sidecar(&self, name: &str) -> Result<Vec<u8>> {
        let base = self.base_dir.as_ref().ok_or_else(|| {
            IronError::refused(format!(
                "this file references `{name}`, but it was read from memory so there is no directory to look in"
            ))
        })?;
        let path = base.join(contained(name)?);
        std::fs::read(&path).map_err(|e| IronError::io("reading referenced file", &path, e))
    }

    /// The name to give an imported object.
    pub fn object_name(&self) -> String {
        self.name.clone().unwrap_or_else(|| "imported".to_string())
    }
}

/// Options for writing.
#[derive(Debug, Clone, Default)]
pub struct ExportContext {
    /// Where sidecar files should be written, if the format needs them.
    pub base_dir: Option<PathBuf>,
    pub name: Option<String>,
    /// Write the text form where a format has both.
    pub prefer_ascii: bool,
    /// Extra writer-specific settings, kept open so a format can accept an
    /// option without every other signature changing.
    pub options: BTreeMap<String, String>,
}

impl ExportContext {
    pub fn for_path(path: &Path) -> Self {
        Self {
            base_dir: path.parent().map(Path::to_path_buf),
            name: path
                .file_stem()
                .and_then(|s| s.to_str())
                .map(str::to_string),
            ..Default::default()
        }
    }

    pub fn object_name(&self) -> String {
        self.name.clone().unwrap_or_else(|| "export".to_string())
    }

    pub fn option(&self, key: &str) -> Option<&str> {
        self.options.get(key).map(String::as_str)
    }

    /// Write a file alongside the main output.
    pub fn write_sidecar(&self, name: &str, bytes: &[u8]) -> Result<()> {
        let base = self.base_dir.as_ref().ok_or_else(|| {
            IronError::refused(format!(
                "this format needs to write `{name}` beside the main file, but no directory was given"
            ))
        })?;
        let path = base.join(contained(name)?);
        std::fs::write(&path, bytes).map_err(|e| IronError::io("writing sidecar", &path, e))
    }
}

/// A sidecar name, refused unless it stays within the directory it is joined to.
///
/// The name comes from inside the file being read — a glTF buffer URI, an OBJ
/// `mtllib` — and the file may not be trusted. `Path::join` does not contain
/// anything: an absolute name *replaces* the base, and `..` walks out of it. So
/// a glTF whose buffer URI was `../secrets.txt` or `C:/Users/.../id_rsa` had
/// that file read in as geometry, and a conversion then wrote its bytes out as
/// vertex coordinates, readable by anyone who received the result. The path
/// jail `GeometryWorld::resolve_path` applies to the file an agent names did not
/// cover the files *that* file names.
///
/// Only plain names and `.` survive. That refuses some legitimate layouts — a
/// `../textures/` folder shared between models — which is the right trade for a
/// reference whose author is unknown.
fn contained(name: &str) -> Result<&Path> {
    use std::path::Component;
    let path = Path::new(name);
    let escapes = path
        .components()
        .any(|c| !matches!(c, Component::Normal(_) | Component::CurDir));
    if escapes || name.is_empty() {
        return Err(IronError::refused(format!(
            "`{name}` is not a plain relative name beside the file; a referenced file must sit in \
             the same directory or below it, because the reference comes from the file and the \
             file may not be trusted"
        )));
    }
    Ok(path)
}

/// Something that can read one format.
pub trait Importer: Send + Sync {
    fn format(&self) -> Format;

    /// Parse `bytes` into a document.
    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>>;
}

/// Something that can write one format.
pub trait Exporter: Send + Sync {
    fn format(&self) -> Format;

    /// Serialise `document`.
    fn write(&self, document: &Document<f64>, context: &ExportContext) -> Result<Vec<u8>>;
}

/// Which formats this build can read and write.
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct Capabilities {
    pub format: String,
    pub extension: String,
    pub can_read: bool,
    pub can_write: bool,
    pub carries: String,
}

/// The set of readers and writers available.
pub struct Registry {
    importers: BTreeMap<Format, Arc<dyn Importer>>,
    exporters: BTreeMap<Format, Arc<dyn Exporter>>,
}

impl Default for Registry {
    fn default() -> Self {
        Self::empty()
    }
}

impl Registry {
    /// An empty registry.
    pub fn empty() -> Self {
        Self {
            importers: BTreeMap::new(),
            exporters: BTreeMap::new(),
        }
    }

    pub fn register_importer(&mut self, importer: Arc<dyn Importer>) {
        self.importers.insert(importer.format(), importer);
    }

    pub fn register_exporter(&mut self, exporter: Arc<dyn Exporter>) {
        self.exporters.insert(exporter.format(), exporter);
    }

    pub fn can_read(&self, format: Format) -> bool {
        self.importers.contains_key(&format)
    }

    pub fn can_write(&self, format: Format) -> bool {
        self.exporters.contains_key(&format)
    }

    pub fn readable(&self) -> Vec<Format> {
        self.importers.keys().copied().collect()
    }

    pub fn writable(&self) -> Vec<Format> {
        self.exporters.keys().copied().collect()
    }

    /// The whole capability table.
    ///
    /// Exposed because it is what the agent interface publishes: an agent
    /// choosing an output format needs to know what this build can actually
    /// write, not what the enum can name.
    pub fn capabilities(&self) -> Vec<Capabilities> {
        Format::ALL
            .iter()
            .map(|f| Capabilities {
                format: f.name().to_string(),
                extension: f.extension().to_string(),
                can_read: self.can_read(*f),
                can_write: self.can_write(*f),
                carries: f.carries().name().to_string(),
            })
            .collect()
    }

    /// Read bytes whose format is already known.
    pub fn read_as(
        &self,
        format: Format,
        bytes: &[u8],
        context: &ImportContext,
    ) -> Result<Document<f64>> {
        let importer = self.importers.get(&format).ok_or(IronError::Unsupported {
            format: format.name().to_string(),
            direction: "reading",
        })?;
        let mut document = importer.read(bytes, context)?;
        document.record(
            "import",
            format!("read {} bytes of {}", bytes.len(), format.name()),
        );
        Ok(document)
    }

    /// Detect the format of `bytes` and read them.
    pub fn read(
        &self,
        bytes: &[u8],
        context: &ImportContext,
    ) -> Result<(Document<f64>, Detection)> {
        // `file_name` first: it still has the extension, which is the only way
        // in for a format that carries no signature. `name` is the fallback for
        // a caller that set it by hand, where it may well be a whole filename.
        let hint = context
            .file_name
            .as_ref()
            .or(context.name.as_ref())
            .map(PathBuf::from);
        let detection = detect(bytes, hint.as_deref())?;
        Ok((self.read_as(detection.format, bytes, context)?, detection))
    }

    /// Read a file from disk.
    pub fn read_path(&self, path: &Path) -> Result<(Document<f64>, Detection)> {
        let detection = detect_path(path)?;
        let bytes = std::fs::read(path).map_err(|e| IronError::io("reading", path, e))?;
        let context = ImportContext::for_path(path);
        Ok((self.read_as(detection.format, &bytes, &context)?, detection))
    }

    /// Serialise a document.
    pub fn write_as(
        &self,
        format: Format,
        document: &Document<f64>,
        context: &ExportContext,
    ) -> Result<Vec<u8>> {
        let exporter = self.exporters.get(&format).ok_or(IronError::Unsupported {
            format: format.name().to_string(),
            direction: "writing",
        })?;
        exporter.write(document, context)
    }

    /// Write a document to a file, choosing the format from its extension.
    pub fn write_path(&self, document: &Document<f64>, path: &Path) -> Result<Format> {
        let extension = path
            .extension()
            .and_then(|e| e.to_str())
            .unwrap_or_default();
        let format = *Format::candidates_for_extension(extension)
            .first()
            .ok_or_else(|| IronError::UnknownFormat {
                path: path.to_path_buf(),
                detail: format!("`.{extension}` does not name a format this build can write"),
            })?;

        let context = ExportContext::for_path(path);
        let bytes = self.write_as(format, document, &context)?;
        std::fs::write(path, &bytes).map_err(|e| IronError::io("writing", path, e))?;
        Ok(format)
    }

    /// What a conversion between two formats would lose.
    ///
    /// Answered before doing it, because most conversions succeed while
    /// discarding the point of the model. Exporting a STEP assembly to STL
    /// "works": it produces triangles, loses every analytic surface, every unit,
    /// every part name and the entire assembly structure, and nothing about the
    /// resulting file says so.
    pub fn conversion_warnings(&self, from: Format, to: Format) -> Vec<String> {
        use crate::format::Carries::*;
        let mut warnings = Vec::new();

        let (source, target) = (from.carries(), to.carries());
        if matches!(source, ExactSolids) && !matches!(target, ExactSolids | Everything) {
            warnings.push(
                "exact surfaces will be tessellated: radii, tolerances and machining intent are not recoverable afterwards".into(),
            );
        }
        if matches!(source, SceneWithMaterials | Everything)
            && matches!(target, TrianglesOnly | PointsOnly)
        {
            warnings.push(
                "the node hierarchy will be flattened and instancing baked, so a repeated part is written once per placement".into(),
            );
        }
        if !matches!(target, TrianglesOnly | PointsOnly)
            && matches!(source, PointsOnly)
            && !matches!(target, PointsOnly | Everything)
        {
            warnings.push("points have no faces, so the output will contain no surface".into());
        }
        if matches!(source, MeshWithAttributes | SceneWithMaterials | Everything)
            && matches!(target, TrianglesOnly)
        {
            warnings.push(
                "normals, texture coordinates, colours and material assignments will be dropped"
                    .into(),
            );
        }
        if matches!(target, TrianglesOnly) {
            warnings.push(
                "the target format records no unit, so the receiving program will have to be told what the numbers mean".into(),
            );
        }
        warnings
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use iron_geom::primitives;

    /// An OBJ carries no signature, so the extension is the only way to
    /// recognise it. `ImportContext::for_path` kept only the file *stem*, and
    /// `Registry::read` built its detection hint from that — so the same bytes
    /// that `read_path` read happily were refused through the byte API with
    /// "no recognised signature and no extension to fall back on".
    ///
    /// Found by measuring fuzz coverage rather than by reading: `obj.rs` sat at
    /// 1.4% line coverage while its neighbours were at 55–80%, because the
    /// fuzz target used `Registry::read` and could not reach the parser at all.
    ///
    /// Two public APIs disagreeing about the same file is the defect. The test
    /// asserts they agree, rather than asserting either one in isolation.
    #[test]
    fn the_byte_api_and_the_path_api_detect_the_same_file_alike() {
        let obj = b"v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n";
        let registry = Registry::with_builtins();

        let context = ImportContext::for_path(Path::new("bracket.obj"));
        let (_, detected) = registry
            .read(obj, &context)
            .expect("an OBJ named `.obj` was refused through the byte API");
        assert_eq!(detected.format, Format::Obj);

        // And the object is still named for the stem, not the whole filename —
        // the reason the two fields exist separately.
        assert_eq!(context.object_name(), "bracket");
    }

    struct NullImporter;
    impl Importer for NullImporter {
        fn format(&self) -> Format {
            Format::Off
        }
        fn read(&self, _: &[u8], context: &ImportContext) -> Result<Document<f64>> {
            let mut doc = Document::default();
            doc.add_mesh_node(
                primitives::box_mesh::<f64>(iron_core::Vec3::splat(1.0))
                    .with_name(context.object_name()),
                None,
            )?;
            Ok(doc)
        }
    }

    struct NullExporter;
    impl Exporter for NullExporter {
        fn format(&self) -> Format {
            Format::Off
        }
        fn write(&self, document: &Document<f64>, _: &ExportContext) -> Result<Vec<u8>> {
            Ok(format!("{} meshes", document.meshes.len()).into_bytes())
        }
    }

    fn registry() -> Registry {
        let mut r = Registry::empty();
        r.register_importer(Arc::new(NullImporter));
        r.register_exporter(Arc::new(NullExporter));
        r
    }

    #[test]
    fn a_registered_format_can_be_read_and_written() {
        let r = registry();
        assert!(r.can_read(Format::Off));
        assert!(r.can_write(Format::Off));

        let doc = r
            .read_as(Format::Off, b"OFF\n", &ImportContext::default())
            .unwrap();
        assert_eq!(doc.meshes.len(), 1);
        assert_eq!(
            r.write_as(Format::Off, &doc, &ExportContext::default())
                .unwrap(),
            b"1 meshes"
        );
    }

    #[test]
    fn an_unregistered_format_is_refused_by_name() {
        let r = registry();
        let err = r
            .read_as(Format::Step, b"ISO-10303-21;", &ImportContext::default())
            .unwrap_err();
        assert_eq!(err.kind(), "unsupported");
        assert!(err.to_string().contains("step"), "{err}");
        assert!(err.to_string().contains("reading"), "{err}");
    }

    #[test]
    fn importing_is_recorded_in_the_documents_provenance() {
        let r = registry();
        let doc = r
            .read_as(Format::Off, b"OFF\n8 6 0\n", &ImportContext::default())
            .unwrap();
        let entry = doc.provenance.last().unwrap();
        assert_eq!(entry.operation, "import");
        assert!(entry.detail.contains("off"), "{}", entry.detail);
    }

    #[test]
    fn the_object_takes_its_name_from_the_file() {
        let r = registry();
        let context = ImportContext::for_path(Path::new("/models/bracket_v3.off"));
        assert_eq!(context.object_name(), "bracket_v3");

        let doc = r.read_as(Format::Off, b"OFF\n", &context).unwrap();
        assert_eq!(doc.meshes[0].name, "bracket_v3");
    }

    #[test]
    fn a_missing_sidecar_directory_produces_an_explanatory_refusal() {
        let context = ImportContext::default();
        let err = context.sidecar("materials.mtl").unwrap_err();
        assert!(err.to_string().contains("materials.mtl"), "{err}");
        assert!(err.to_string().contains("from memory"), "{err}");
    }

    /// A name taken from inside a file must not reach outside the directory
    /// the file was read from. Found in the glTF reader: a buffer URI of
    /// `../outside.txt`, or an absolute path, read that file in, and converting
    /// the model to OBJ wrote its bytes back out as vertex coordinates.
    #[test]
    fn a_sidecar_name_cannot_leave_its_directory() {
        let dir = std::env::temp_dir().join(format!("ig-sidecar-{}", std::process::id()));
        let inner = dir.join("model");
        std::fs::create_dir_all(inner.join("sub")).unwrap();
        std::fs::write(dir.join("secret.txt"), b"not for you").unwrap();
        std::fs::write(inner.join("ok.bin"), b"fine").unwrap();
        std::fs::write(inner.join("sub").join("deep.bin"), b"also fine").unwrap();

        let context = ImportContext::for_path(&inner.join("scene.gltf"));
        let absolute = dir.join("secret.txt");
        for hostile in [
            "../secret.txt",
            "sub/../../secret.txt",
            absolute.to_str().unwrap(),
            "",
        ] {
            let err = context.sidecar(hostile).expect_err(hostile);
            assert!(
                err.to_string().contains("plain relative name"),
                "{hostile}: {err}"
            );
        }
        assert_eq!(context.sidecar("ok.bin").unwrap(), b"fine");
        assert_eq!(context.sidecar("./sub/deep.bin").unwrap(), b"also fine");

        // Writing is held to the same boundary.
        let export = ExportContext::for_path(&inner.join("out.obj"));
        assert!(export.write_sidecar("../escaped.mtl", b"x").is_err());
        assert!(!dir.join("escaped.mtl").exists());

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn the_capability_table_covers_every_format() {
        let r = registry();
        let caps = r.capabilities();
        assert_eq!(caps.len(), Format::ALL.len());

        let off = caps.iter().find(|c| c.format == "off").unwrap();
        assert!(off.can_read && off.can_write);
        let step = caps.iter().find(|c| c.format == "step").unwrap();
        assert!(!step.can_read && !step.can_write);
    }

    #[test]
    fn lossy_conversions_are_warned_about_before_they_happen() {
        let r = registry();

        let to_stl = r.conversion_warnings(Format::Step, Format::StlBinary);
        assert!(
            to_stl.iter().any(|w| w.contains("tessellated")),
            "{to_stl:?}"
        );
        assert!(to_stl.iter().any(|w| w.contains("unit")), "{to_stl:?}");

        let flattening = r.conversion_warnings(Format::Gltf, Format::StlBinary);
        assert!(
            flattening.iter().any(|w| w.contains("instancing")),
            "{flattening:?}"
        );
    }

    #[test]
    fn a_lossless_conversion_warns_about_nothing() {
        let r = registry();
        assert!(r.conversion_warnings(Format::Igx, Format::Igx).is_empty());
        assert!(r.conversion_warnings(Format::Obj, Format::Gltf).is_empty());
    }
}
