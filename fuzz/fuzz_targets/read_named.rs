//! Detection when the file has a name, which is the normal case.
//!
//! `read_detected` passes `ImportContext::default()`, so detection sees bytes
//! and nothing else. That is not what happens when somebody opens a file: the
//! CLI, the plugins and the MCP server all arrive with a path, and the
//! extension is part of the evidence.
//!
//! It is not a cosmetic difference. Coverage said so before this target
//! existed: `obj.rs` sat at **1.4% line coverage** under `read_detected` while
//! `ply.rs` and `off.rs` were at 77% and 80%. OBJ carries no signature, so
//! without an extension it is not merely hard to reach — it is unreachable, and
//! a third of the importer had never executed once.
//!
//! This target supplies the extension from the input, so it exercises:
//!
//! - the signature-less formats, which only the extension can identify;
//! - the disagreement path, where the bytes say one format and the name says
//!   another. That is the interesting security case — a `.gltf` that is really
//!   a GLB, or a `.stl` that is really something else entirely — and the rule
//!   the engine holds is that the bytes win.

#![no_main]

use arbitrary::Arbitrary;
use iron_formats::{ImportContext, Registry};
use libfuzzer_sys::fuzz_target;

/// Extensions rather than formats, because that is what a filename carries and
/// because several formats share one. Deliberately includes an extension this
/// build does not know and an empty one, since "no recognised signature and no
/// extension to fall back on" is a path worth walking too.
#[derive(Arbitrary, Debug, Clone, Copy)]
enum Extension {
    Stl,
    Obj,
    Ply,
    Off,
    Gltf,
    Glb,
    Xyz,
    Pcd,
    Dxf,
    Step,
    Stp,
    Usda,
    Igx,
    Unknown,
    Empty,
}

impl Extension {
    fn file_name(self) -> &'static str {
        match self {
            Extension::Stl => "input.stl",
            Extension::Obj => "input.obj",
            Extension::Ply => "input.ply",
            Extension::Off => "input.off",
            Extension::Gltf => "input.gltf",
            Extension::Glb => "input.glb",
            Extension::Xyz => "input.xyz",
            Extension::Pcd => "input.pcd",
            Extension::Dxf => "input.dxf",
            Extension::Step => "input.step",
            Extension::Stp => "input.stp",
            Extension::Usda => "input.usda",
            Extension::Igx => "input.igx",
            Extension::Unknown => "input.wobble",
            Extension::Empty => "input",
        }
    }
}

fuzz_target!(|input: (Extension, &[u8])| {
    let (extension, data) = input;
    let registry = Registry::with_builtins();

    let context = ImportContext {
        // What detection reads. The stem is what an imported object gets named,
        // and the two are separate fields precisely because collapsing them
        // threw the extension away — see the regression test in `registry.rs`.
        file_name: Some(extension.file_name().to_string()),
        name: Some("input".to_string()),
        ..ImportContext::default()
    };

    // As everywhere else here: an `Err` is a fine answer. Only failing to
    // return at all is a finding.
    let _ = registry.read(data, &context);
});
