//! 3DS against a real file from the F3D reference set. Skips (loudly) when the
//! data is not checked out; set `IGV_F3D_DATA` to its absolute path.

use iron_formats::{ImportContext, Registry};
use iron_geom::Document;
use iron_geom::attribute::names;
use std::path::PathBuf;

fn data_dir() -> PathBuf {
    std::env::var_os("IGV_F3D_DATA")
        .map(PathBuf::from)
        .unwrap_or_else(|| {
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join(
                "../../../../modeling/visualization/IronGeometryVisualizer/reference/f3d/testing/data",
            )
        })
}

fn load_bytes(name: &str) -> Option<Vec<u8>> {
    match std::fs::read(data_dir().join(name)) {
        Ok(b) => Some(b),
        Err(_) => {
            eprintln!("skipped: {name} not found in {}", data_dir().display());
            None
        }
    }
}

fn chunks(body: &[u8]) -> Vec<(u16, &[u8])> {
    let mut out = Vec::new();
    let mut at = 0;
    while body.len() - at >= 6 {
        let id = u16::from_le_bytes([body[at], body[at + 1]]);
        let len =
            u32::from_le_bytes([body[at + 2], body[at + 3], body[at + 4], body[at + 5]]) as usize;
        assert!(len >= 6 && len <= body.len() - at, "bad chunk 0x{id:04X}");
        out.push((id, &body[at + 6..at + len]));
        at += len;
    }
    out
}

/// Counts taken by walking the raw chunks, independently of the reader:
/// (mesh objects, points, faces, materials).
fn raw_counts(bytes: &[u8]) -> (usize, usize, usize, usize) {
    let main = chunks(bytes);
    assert_eq!(main[0].0, 0x4D4D);
    let (mut objects, mut points, mut faces, mut materials) = (0, 0, 0, 0);
    for (id, body) in chunks(main[0].1) {
        if id != 0x3D3D {
            continue;
        }
        for (id, body) in chunks(body) {
            match id {
                0xAFFF => materials += 1,
                0x4000 => {
                    let name_len = body.iter().position(|b| *b == 0).unwrap() + 1;
                    for (id, body) in chunks(&body[name_len..]) {
                        if id != 0x4100 {
                            continue;
                        }
                        objects += 1;
                        for (id, body) in chunks(body) {
                            let n = u16::from_le_bytes([body[0], body[1]]) as usize;
                            match id {
                                0x4110 => points += n,
                                0x4120 => faces += n,
                                _ => {}
                            }
                        }
                    }
                }
                _ => {}
            }
        }
    }
    (objects, points, faces, materials)
}

fn read(bytes: &[u8]) -> Document<f64> {
    let context = ImportContext {
        file_name: Some("iflamigm.3ds".into()),
        ..Default::default()
    };
    Registry::with_builtins().read(bytes, &context).unwrap().0
}

#[test]
fn iflamigm_matches_its_chunks() {
    let Some(bytes) = load_bytes("iflamigm.3ds") else {
        return;
    };
    let (objects, points, faces, materials) = raw_counts(&bytes);
    eprintln!("raw: {objects} objects, {points} points, {faces} faces, {materials} materials");
    let doc = read(&bytes);
    doc.validate().unwrap();
    eprintln!("doc: {}", doc.statistics().summary());

    // Pinned from walking the file's chunks.
    assert_eq!((objects, points, faces, materials), (33, 6497, 12862, 4));
    assert_eq!(doc.meshes.len(), 33);
    assert_eq!(doc.scene.len(), 33);
    assert_eq!(doc.materials.len(), materials);
    let doc_faces: usize = doc.meshes.iter().map(|m| m.num_faces()).sum();
    assert_eq!(doc_faces, faces);
    // Splitting by smoothing group can only add vertices (this file has none).
    let doc_points: usize = doc.meshes.iter().map(|m| m.num_vertices()).sum();
    assert!(doc_points >= points && doc_points <= doc_faces * 3);
    assert!(
        doc.meshes
            .iter()
            .any(|m| m.attributes.contains(names::MATERIAL))
    );
    let b = doc.bounds();
    eprintln!("bounds: {b:?}");
}
