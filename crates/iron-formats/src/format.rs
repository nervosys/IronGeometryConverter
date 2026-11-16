//! Which format a file is.
//!
//! ## Why detection is not just the extension
//!
//! Because the extension is frequently wrong and sometimes ambiguous, and
//! because two of the most common formats have both a text and a binary
//! encoding under the same name. An STL file is ASCII or binary with no
//! difference in extension; a PLY file announces its encoding on line two; a
//! glTF file is JSON or a binary container. A reader that trusts the extension
//! alone fails on all of these, and fails *late* — halfway through parsing
//! binary data as text.
//!
//! So detection looks at the bytes, uses the extension as a tiebreaker, and
//! reports what it concluded and how confident it is. That last part matters
//! for the agent interface: "this is probably OBJ, because the extension says
//! so and the contents are plausible" is a different answer from "this is
//! definitely GLB, because it starts with glTF's magic number", and an agent
//! should be able to tell them apart.

use iron_core::{IronError, Result};
use serde::{Deserialize, Serialize};
use std::path::Path;

/// A file format the engine knows about.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Format {
    /// Stereolithography, ASCII.
    StlAscii,
    /// Stereolithography, binary. The de facto exchange format for 3D printing.
    StlBinary,
    /// Wavefront OBJ, with its companion MTL material library.
    Obj,
    /// Stanford polygon format, ASCII.
    PlyAscii,
    /// Stanford polygon format, binary little-endian.
    PlyBinary,
    /// Object File Format — the simplest possible polygon mesh format.
    Off,
    /// glTF 2.0, JSON with external or embedded buffers.
    Gltf,
    /// glTF 2.0, binary container.
    Glb,
    /// Plain XYZ point list, optionally with colour or intensity columns.
    Xyz,
    /// Point Cloud Library format, ASCII.
    Pcd,
    /// AutoCAD drawing interchange, ASCII.
    Dxf,
    /// ISO 10303 STEP, AP203/AP214/AP242.
    Step,
    /// USD in its ASCII form, the text layer Omniverse and Isaac Sim read.
    Usda,
    /// IronGeometryConverter's own tiled container.
    Igx,
}

/// A capacity to reserve for a count a file declared about itself.
///
/// Never reserve what a header claims; reserve the smaller of what it claims
/// and what the remaining input could possibly hold. A count is attacker
/// controlled in every format here, and `Vec::with_capacity` on a wild one does
/// not return an error — Rust's allocation failure path calls `abort`, which
/// `catch_unwind` cannot intercept. The guard in `iron-ffi` that stops a panic
/// crossing into C is no help against it, so a host loading an untrusted model
/// simply disappears.
///
/// Measured before this existed: a 17-byte OFF file declaring four billion
/// vertices, and a 150-byte PCD declaring four billion points, both killed the
/// process with `memory allocation of 96000000000 bytes failed`.
///
/// `available` is however many units the rest of the input could yield — tokens
/// divided by the minimum per item, bytes divided by the stride, lines. It does
/// not have to be tight. It has to be finite and derived from the input rather
/// than from the file's own claim about itself.
pub fn reserve_for(declared: usize, available: usize) -> usize {
declared.min(available)
}

impl Format {
    /// Every format, for listings and for the ontology's enumeration.
    pub const ALL: &'static [Format] = &[
        Format::StlAscii,
        Format::StlBinary,
        Format::Obj,
        Format::PlyAscii,
        Format::PlyBinary,
        Format::Off,
        Format::Gltf,
        Format::Glb,
        Format::Xyz,
        Format::Pcd,
        Format::Dxf,
        Format::Step,
        Format::Usda,
        Format::Igx,
    ];


/// A short, stable name, used by the CLI and the agent interface.
    pub fn name(self) -> &'static str {
        match self {
            Self::StlAscii => "stl-ascii",
            Self::StlBinary => "stl-binary",
            Self::Obj => "obj",
            Self::PlyAscii => "ply-ascii",
            Self::PlyBinary => "ply-binary",
            Self::Off => "off",
            Self::Gltf => "gltf",
            Self::Glb => "glb",
            Self::Xyz => "xyz",
            Self::Pcd => "pcd",
            Self::Dxf => "dxf",
            Self::Step => "step",
            Self::Usda => "usda",
            Self::Igx => "igx",
        }
    }

    pub fn from_name(s: &str) -> Option<Self> {
        let s = s.trim().to_ascii_lowercase();
        Self::ALL
            .iter()
            .copied()
            .find(|f| f.name() == s)
            .or(match s.as_str() {
                // The bare names people actually type, resolving to the encoding
                // each format is usually written in.
                "stl" => Some(Self::StlBinary),
                "ply" => Some(Self::PlyBinary),
                "usd" | "usdc" => Some(Self::Usda),
                "stp" => Some(Self::Step),
                _ => None,
            })
    }

    /// The extension this format is written with.
    pub fn extension(self) -> &'static str {
        match self {
            Self::StlAscii | Self::StlBinary => "stl",
            Self::Obj => "obj",
            Self::PlyAscii | Self::PlyBinary => "ply",
            Self::Off => "off",
            Self::Gltf => "gltf",
            Self::Glb => "glb",
            Self::Xyz => "xyz",
            Self::Pcd => "pcd",
            Self::Dxf => "dxf",
            Self::Step => "step",
            Self::Usda => "usda",
            Self::Igx => "igx",
        }
    }

    /// Formats an extension could denote, most likely first.
    pub fn candidates_for_extension(ext: &str) -> &'static [Format] {
        match ext.trim_start_matches('.').to_ascii_lowercase().as_str() {
            "stl" => &[Format::StlBinary, Format::StlAscii],
            "obj" => &[Format::Obj],
            "ply" => &[Format::PlyBinary, Format::PlyAscii],
            "off" => &[Format::Off],
            "gltf" => &[Format::Gltf],
            "glb" => &[Format::Glb],
            "xyz" | "pts" | "asc" => &[Format::Xyz],
            "pcd" => &[Format::Pcd],
            "dxf" => &[Format::Dxf],
            "step" | "stp" | "p21" => &[Format::Step],
            "usda" | "usd" => &[Format::Usda],
            "igx" => &[Format::Igx],
            _ => &[],
        }
    }

    /// Whether the format is text, for choosing how to open a file.
    pub fn is_text(self) -> bool {
        matches!(
            self,
            Self::StlAscii
                | Self::Obj
                | Self::PlyAscii
                | Self::Off
                | Self::Gltf
                | Self::Xyz
                | Self::Pcd
                | Self::Dxf
                | Self::Step
                | Self::Usda
        )
    }

    /// What kind of data the format is designed to carry.
    ///
    /// Reported so that a conversion can warn before it loses something: asking
    /// for STEP output from a point cloud, or STL output from a B-rep, is a
    /// request that will "succeed" and discard the point of the model.
    pub fn carries(self) -> Carries {
        match self {
            Self::StlAscii | Self::StlBinary | Self::Off => Carries::TrianglesOnly,
            Self::Obj | Self::PlyAscii | Self::PlyBinary => Carries::MeshWithAttributes,
            Self::Gltf | Self::Glb | Self::Usda => Carries::SceneWithMaterials,
            Self::Xyz | Self::Pcd => Carries::PointsOnly,
            Self::Dxf => Carries::CurvesAndFacets,
            Self::Step => Carries::ExactSolids,
            Self::Igx => Carries::Everything,
        }
    }
}

/// What a format is capable of representing.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Carries {
    /// Loose triangles, no vertex sharing, no names, no units.
    TrianglesOnly,
    PointsOnly,
    /// Indexed mesh with per-vertex attributes, one object at a time.
    MeshWithAttributes,
    /// A node hierarchy with instancing and materials.
    SceneWithMaterials,
    /// 2-D and 3-D curves, plus some facet entities.
    CurvesAndFacets,
    /// Exact B-rep solids with analytic surfaces and units.
    ExactSolids,
    /// Everything the engine's own document model holds.
    Everything,
}

impl Carries {
    pub fn name(self) -> &'static str {
        match self {
            Self::TrianglesOnly => "triangles only",
            Self::PointsOnly => "points only",
            Self::MeshWithAttributes => "meshes with attributes",
            Self::SceneWithMaterials => "scenes with materials",
            Self::CurvesAndFacets => "curves and facets",
            Self::ExactSolids => "exact solids",
            Self::Everything => "everything",
        }
    }
}

/// How sure detection is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Confidence {
    /// The contents carry an unambiguous signature.
    Certain,
    /// The contents are consistent with the format the extension names.
    Likely,
    /// Only the extension supports the conclusion.
    Extension,
}

/// What detection concluded.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct Detection {
    pub format: Format,
    pub confidence: Confidence,
    /// Why, in one phrase, for logs and for agents.
    pub reason: &'static str,
}

/// How many bytes [`detect`] needs to see.
///
/// Enough for every signature below plus room to find a PLY's `format` line,
/// and small enough to read from a pipe or the first packet of a download.
pub const SNIFF_BYTES: usize = 1024;

/// Identify a file from its leading bytes and its name.
///
/// Either may be absent: detection from contents alone is what a stream needs,
/// and detection from a name alone is what a "what would you write here?"
/// question needs.
pub fn detect(head: &[u8], path: Option<&Path>) -> Result<Detection> {
    let extension = path
        .and_then(Path::extension)
        .and_then(|e| e.to_str())
        .unwrap_or("");
    let candidates = Format::candidates_for_extension(extension);

    if let Some(found) = detect_from_content(head, candidates) {
        return Ok(found);
    }

    match candidates.first() {
        Some(format) => Ok(Detection {
            format: *format,
            confidence: Confidence::Extension,
            reason: "the contents carry no signature, so the extension decided",
        }),
        None => Err(IronError::UnknownFormat {
            path: path.map(Path::to_path_buf).unwrap_or_default(),
            detail: if extension.is_empty() {
                "no recognised signature and no extension to fall back on".into()
            } else {
                format!("no recognised signature, and `.{extension}` is not a format this build knows")
            },
        }),
    }
}

/// The content-only half of detection.
fn detect_from_content(head: &[u8], candidates: &[Format]) -> Option<Detection> {
    let certain = |format, reason| {
        Some(Detection {
            format,
            confidence: Confidence::Certain,
            reason,
        })
    };

    if head.starts_with(b"IRONGEOM") {
        return certain(Format::Igx, "starts with the IRONGEOM magic bytes");
    }
    if head.starts_with(b"glTF") {
        return certain(Format::Glb, "starts with the glTF binary magic");
    }
    if head.starts_with(b"ply") {
        // PLY states its own encoding on the following line, which is the only
        // reliable way to tell the two apart.
        let text = String::from_utf8_lossy(head);
        if text.contains("format ascii") {
            return certain(Format::PlyAscii, "a PLY header declaring ASCII encoding");
        }
        if text.contains("format binary") {
            return certain(Format::PlyBinary, "a PLY header declaring binary encoding");
        }
        return Some(Detection {
            format: Format::PlyAscii,
            confidence: Confidence::Likely,
            reason: "a PLY header whose format line was not in the first bytes",
        });
    }
    if head.starts_with(b"#usda") {
        return certain(Format::Usda, "starts with the USDA version pragma");
    }
    if head.starts_with(b"ISO-10303-21") {
        return certain(Format::Step, "starts with the ISO 10303-21 header");
    }
    if head.starts_with(b"OFF") || head.starts_with(b"COFF") {
        return certain(Format::Off, "starts with the OFF magic word");
    }
    if head.starts_with(b"# .PCD") || head.starts_with(b"VERSION .7") {
        return certain(Format::Pcd, "starts with a PCD header");
    }

    let text = String::from_utf8_lossy(&head[..head.len().min(SNIFF_BYTES)]);

    // An ASCII STL opens with `solid`, but so does the *name field* of a binary
    // STL written by some tools, which is the classic trap. The distinguishing
    // test is whether the word `facet` appears in the text — a binary file's
    // 80-byte header is followed by a count and then raw floats.
    //
    // The header text is not enough on its own, though: a binary file may name
    // itself `solid ... facet ...` and be detected as ASCII, then read as an
    // empty mesh. A binary file's length is fixed by its own triangle count, so
    // when the whole file is in `head` that identity settles it. (From
    // `detect_path` only the first kilobyte is, and the ASCII importer applies
    // the same test to the full bytes.)
    if text.trim_start_matches('\u{FEFF}').trim_start().starts_with("solid") {
        if crate::stl::is_binary_sized(head) {
            return certain(
                Format::StlBinary,
                "the length is exactly 84 + 50 bytes per declared triangle",
            );
        }
        if text.contains("facet") || text.contains("vertex") {
            return certain(Format::StlAscii, "an STL header followed by facet records");
        }
        return Some(Detection {
            format: Format::StlBinary,
            confidence: Confidence::Likely,
            reason: "an STL header with no facet records, so the 80-byte binary header",
        });
    }

    if text.trim_start().starts_with('{') && text.contains("\"asset\"") {
        return certain(Format::Gltf, "JSON containing a glTF asset block");
    }

    // DXF's only reliable marker is a group code 0 followed by SECTION.
    if text.contains("SECTION") && text.contains("HEADER") && text.contains("  0") {
        return certain(Format::Dxf, "DXF group codes introducing a HEADER section");
    }

    // OBJ has no signature at all, so it is inferred from the statements it
    // must contain — and only when the extension already suggested it, because
    // `v ` and `f ` appear in plenty of other text.
    if candidates.contains(&Format::Obj) && (text.contains("\nv ") || text.starts_with("v ")) {
        return Some(Detection {
            format: Format::Obj,
            confidence: Confidence::Likely,
            reason: "vertex statements consistent with Wavefront OBJ",
        });
    }

    None
}

/// Detect the format of a file on disk, reading only its head.
pub fn detect_path(path: &Path) -> Result<Detection> {
    use std::io::Read;

    let mut file =
        std::fs::File::open(path).map_err(|e| IronError::io("opening", path, e))?;
    let mut head = vec![0u8; SNIFF_BYTES];
    let read = file
        .read(&mut head)
        .map_err(|e| IronError::io("reading", path, e))?;
    head.truncate(read);
    detect(&head, Some(path))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    fn at(name: &str) -> PathBuf {
        PathBuf::from(name)
    }

    #[test]
    fn binary_magic_beats_a_wrong_extension() {
        // A GLB that someone renamed to .gltf: the bytes win.
        let glb = b"glTF\x02\x00\x00\x00";
        let d = detect(glb, Some(&at("model.gltf"))).unwrap();
        assert_eq!(d.format, Format::Glb);
        assert_eq!(d.confidence, Confidence::Certain);
    }

    #[test]
    fn an_ascii_stl_is_distinguished_from_a_binary_one_that_starts_with_solid() {
        let ascii = b"solid cube\n facet normal 0 0 1\n  outer loop\n";
        assert_eq!(
            detect(ascii, Some(&at("a.stl"))).unwrap().format,
            Format::StlAscii
        );

        // The trap: a binary STL whose 80-byte header happens to begin "solid".
        let mut binary = b"solid Exported from SolidWorks".to_vec();
        binary.resize(80, 0);
        binary.extend_from_slice(&12u32.to_le_bytes());
        binary.extend_from_slice(&[0u8; 50]);
        let d = detect(&binary, Some(&at("a.stl"))).unwrap();
        assert_eq!(d.format, Format::StlBinary, "{}", d.reason);
    }

    /// A binary STL whose header began `solid` and contained `facet` or
    /// `vertex` was detected as ASCII and then read as an empty mesh. Its
    /// length is exactly 84 + 50 bytes per declared triangle, which no text
    /// file has by accident, and which settles it whatever the header says.
    #[test]
    fn a_binary_stl_whose_header_mentions_facets_is_still_binary() {
        let mut binary = b"solid x facet vertex".to_vec();
        binary.resize(80, 0);
        binary.extend_from_slice(&2u32.to_le_bytes());
        binary.extend_from_slice(&[0u8; 100]);
        let d = detect(&binary, Some(&at("a.stl"))).unwrap();
        assert_eq!(d.format, Format::StlBinary, "{}", d.reason);
    }

    /// A byte-order mark in front of `solid` stopped the file being recognised
    /// as STL at all, so detection fell through to the extension.
    #[test]
    fn a_byte_order_mark_does_not_hide_an_ascii_stl() {
        let ascii = "\u{FEFF}solid cube\n facet normal 0 0 1\n".as_bytes();
        let d = detect(ascii, None).unwrap();
        assert_eq!(d.format, Format::StlAscii, "{}", d.reason);
    }

    #[test]
    fn ply_reads_its_own_encoding_declaration() {
        let ascii = b"ply\nformat ascii 1.0\nelement vertex 8\n";
        assert_eq!(
            detect(ascii, Some(&at("a.ply"))).unwrap().format,
            Format::PlyAscii
        );

        let binary = b"ply\nformat binary_little_endian 1.0\nelement vertex 8\n";
        assert_eq!(
            detect(binary, Some(&at("a.ply"))).unwrap().format,
            Format::PlyBinary
        );
    }

    #[test]
    fn text_signatures_are_recognised() {
        let cases: &[(&[u8], Format)] = &[
            (b"#usda 1.0\n(\n", Format::Usda),
            (b"ISO-10303-21;\nHEADER;\n", Format::Step),
            (b"OFF\n8 6 0\n", Format::Off),
            (b"# .PCD v0.7 - Point Cloud Data\n", Format::Pcd),
            (b"IRONGEOM\x01\x00\x00\x00", Format::Igx),
        ];
        for (bytes, expected) in cases {
            let d = detect(bytes, None).unwrap();
            assert_eq!(d.format, *expected, "{}", String::from_utf8_lossy(bytes));
            assert_eq!(d.confidence, Confidence::Certain);
        }
    }

    #[test]
    fn obj_is_inferred_only_when_the_extension_agrees() {
        let obj = b"# exported\nv 0 0 0\nv 1 0 0\nf 1 2 3\n";
        let d = detect(obj, Some(&at("a.obj"))).unwrap();
        assert_eq!(d.format, Format::Obj);
        assert_eq!(d.confidence, Confidence::Likely);

        // The same bytes with no extension are not enough to conclude anything:
        // `v ` lines occur in plenty of unrelated text.
        assert!(detect(obj, None).is_err());
    }

    #[test]
    fn an_unrecognised_file_says_what_it_could_not_determine() {
        let err = detect(b"\x00\x01\x02\x03", Some(&at("mystery.zip"))).unwrap_err();
        assert_eq!(err.kind(), "unknown_format");
        assert!(err.to_string().contains("zip"), "{err}");
    }

    #[test]
    fn an_extension_alone_is_a_weaker_answer_but_still_an_answer() {
        // A DXF with nothing recognisable in the first bytes.
        let d = detect(b"999\nsome comment\n", Some(&at("plan.dxf"))).unwrap();
        assert_eq!(d.format, Format::Dxf);
        assert_eq!(d.confidence, Confidence::Extension);
    }

    #[test]
    fn format_names_round_trip_and_cover_every_variant() {
        for f in Format::ALL {
            assert_eq!(Format::from_name(f.name()), Some(*f), "{}", f.name());
            assert!(!f.extension().is_empty());
        }
        // The bare names people type.
        assert_eq!(Format::from_name("stl"), Some(Format::StlBinary));
        assert_eq!(Format::from_name("STP"), Some(Format::Step));
        assert_eq!(Format::from_name("nonsense"), None);
    }

    #[test]
    fn capability_reflects_what_a_format_can_hold() {
        assert_eq!(Format::StlBinary.carries(), Carries::TrianglesOnly);
        assert_eq!(Format::Step.carries(), Carries::ExactSolids);
        assert_eq!(Format::Igx.carries(), Carries::Everything);
        assert_eq!(Format::Xyz.carries(), Carries::PointsOnly);
    }
}
