//! glTF read, written back in both containers, and read again.
//!
//! The other reader targets ask only whether a parser survives its input. This
//! one asks what happens next, because for glTF the next step is the common
//! one: a model is read and immediately re-exported to the runtime that wanted
//! it. Two properties are held:
//!
//! - anything the reader accepts, the writer can write — a document the engine
//!   produced from a file is not allowed to be one it cannot save; and
//! - the writer's output reads back with the same number of triangles and
//!   points, so no geometry is lost on the way through.
//!
//! Vertex and object counts are deliberately *not* compared. The writer splits
//! vertices to carry per-corner data and merges primitives that share vertex
//! data, both of which change those counts while preserving the geometry.

#![no_main]

use igc_formats::{ExportContext, Format, ImportContext, Registry};
use libfuzzer_sys::fuzz_target;

fuzz_target!(|data: &[u8]| {
    let registry = Registry::with_builtins();
    let format = if data.starts_with(b"glTF") {
        Format::Glb
    } else {
        Format::Gltf
    };
    let Ok(document) = registry.read_as(format, data, &ImportContext::default()) else {
        return;
    };
    let faces = document.statistics().faces;
    let points: usize = document.clouds.iter().map(|c| c.positions.len()).sum();

    for target in [Format::Gltf, Format::Glb] {
        let bytes = registry
            .write_as(target, &document, &ExportContext::default())
            .expect("a document the glTF reader produced could not be written as glTF");
        let back = registry
            .read_as(target, &bytes, &ImportContext::default())
            .expect("the glTF writer produced a file its own reader refuses");
        assert_eq!(
            back.statistics().faces,
            faces,
            "triangles lost writing {target:?}"
        );
        let back_points: usize = back.clouds.iter().map(|c| c.positions.len()).sum();
        assert_eq!(back_points, points, "points lost writing {target:?}");
    }
});
