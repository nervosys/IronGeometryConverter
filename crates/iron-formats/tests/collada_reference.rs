//! COLLADA reference files from the F3D test data set. The tests skip (loudly)
//! when the data is not checked out; set `IGV_F3D_DATA` to point at it.

use iron_formats::{ImportContext, Registry};
use iron_geom::Document;
use std::path::PathBuf;

fn load(name: &str) -> Option<Document<f64>> {
    let dir = std::env::var_os("IGV_F3D_DATA")
        .map(PathBuf::from)
        .unwrap_or_else(|| {
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join(
                "../../../../modeling/visualization/IronGeometryVisualizer/reference/f3d/testing/data",
            )
        });
    let bytes = match std::fs::read(dir.join(name)) {
        Ok(b) => b,
        Err(_) => {
            eprintln!("skipped: {} not found in {}", name, dir.display());
            return None;
        }
    };
    let context = ImportContext {
        file_name: Some(name.into()),
        ..Default::default()
    };
    Some(Registry::with_builtins().read(&bytes, &context).unwrap().0)
}

#[test]
fn duck() {
    let Some(d) = load("duck.dae") else { return };
    d.validate().unwrap();
    let stats = d.statistics();
    assert_eq!((stats.meshes, stats.vertices, stats.faces), (1, 2108, 4212));
    assert_eq!(d.frame.unit, iron_core::LengthUnit::Centimetre);
    assert_eq!(d.frame.up, iron_core::Axis::YPos);
    assert_eq!(d.materials.len(), 1);
    assert_eq!(d.materials[0].textures["base_color"], "./duckCM.tga");
    assert_eq!(
        d.scene
            .nodes
            .iter()
            .filter(|n| !n.geometry.is_empty())
            .count(),
        1
    );
    assert!(d.scene.nodes.iter().any(|n| n.material.is_some()));
    let mesh = &d.meshes[0];
    assert!(mesh.attributes.contains("normal") && mesh.attributes.contains("uv"));
    // A duck a couple of metres across at most, in centimetres.
    let b = d.bounds();
    assert!(b.max.x() - b.min.x() > 100.0);
}

#[test]
fn animated_lights() {
    let Some(d) = load("animatedLights.dae") else {
        return;
    };
    d.validate().unwrap();
    let stats = d.statistics();
    assert_eq!((stats.meshes, stats.faces, stats.nodes), (4, 48, 7));
    assert_eq!(d.frame.up, iron_core::Axis::ZPos);
    assert!(
        d.provenance
            .iter()
            .any(|p| p.detail.contains("light instance"))
    );
}
