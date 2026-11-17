//! Gaussian-splat importers: the antimatter15 `.splat` format, and the shared
//! 3DGS tagging every splat reader uses.
//!
//! A splat cloud is carried in a [`PointCloud`] with exactly the attribute set
//! a 3DGS PLY has, so one decoder downstream handles every source:
//!
//! * `f_dc_0..2`: the SH degree-0 colour coefficients (`colour = 0.5 + C0 * f_dc`);
//! * `opacity`: the logit of the opacity (`opacity = sigmoid(opacity)`);
//! * `scale_0..2`: the logarithm of the per-axis scale;
//! * `rot_0..3`: the rotation quaternion in (w, x, y, z) order;
//! * `f_rest_*`: higher-order SH, channel-major (all R coefficients, then all
//!   G, then all B).
//!
//! The document is also tagged in its metadata, so a consumer need not infer
//! splats from the attribute names: [`META_KEY`] = `"3dgs"` and
//! [`META_SH_DEGREE`] = the SH degree.
//!
//! ## `.splat`
//!
//! 32 bytes per splat and no header, so there is no magic number to detect it
//! by; the extension decides. Little-endian, in order: position 3 x f32, scale
//! 3 x f32 (linear), colour RGBA 4 x u8 (RGB the display colour, A the
//! opacity), rotation 4 x u8 as `(q - 128) / 128` in (w, x, y, z) order.

use crate::format::Format;
use crate::registry::{ImportContext, Importer};
use iron_core::{CoordinateFrame, IronError, Location, Result, Vec3};
use iron_geom::{AttributeData, Document, Domain, GeometryRef, Node, PointCloud};

/// Metadata key marking a document as holding 3D Gaussian splats.
pub const META_KEY: &str = "gaussian_splats";
/// Metadata key holding the SH degree of the splats (`0..=3`).
pub const META_SH_DEGREE: &str = "sh_degree";

/// SH degree-0 basis constant.
pub const SH_C0: f64 = 0.282_094_79;

/// Names of the attributes that make a cloud a 3DGS cloud.
const REQUIRED: [&str; 11] = [
    "f_dc_0", "f_dc_1", "f_dc_2", "opacity", "scale_0", "scale_1", "scale_2", "rot_0", "rot_1",
    "rot_2", "rot_3",
];

/// The SH degree of a cloud carrying the 3DGS property set, or `None` if it
/// does not carry it. The degree comes from the count of `f_rest_*` columns.
pub fn splat_sh_degree(cloud: &PointCloud<f64>) -> Option<u32> {
    let scalar = |name: &str| {
        cloud.attributes.get(name).is_some_and(|a| {
            a.len() == cloud.positions.len() && matches!(a.data, AttributeData::Scalar(_))
        })
    };
    if !REQUIRED.iter().all(|n| scalar(n)) {
        return None;
    }
    let mut rest = 0usize;
    while scalar(&format!("f_rest_{rest}")) {
        rest += 1;
    }
    Some(match rest / 3 {
        0..=2 => 0,
        3..=7 => 1,
        8..=14 => 2,
        _ => 3,
    })
}

/// Tag a document as holding Gaussian splats.
pub fn tag_document(document: &mut Document<f64>, sh_degree: u32) {
    document.metadata.insert(META_KEY.into(), "3dgs".into());
    document
        .metadata
        .insert(META_SH_DEGREE.into(), sh_degree.to_string());
}

/// Decoded splats in the 3DGS attribute convention, one entry per splat.
#[cfg_attr(not(feature = "spz"), allow(dead_code))]
pub(crate) struct SplatColumns {
    pub positions: Vec<Vec3<f64>>,
    /// Log scale.
    pub scale: [Vec<f64>; 3],
    /// SH degree-0 coefficients.
    pub dc: [Vec<f64>; 3],
    /// Opacity logit.
    pub opacity: Vec<f64>,
    /// Rotation, w x y z.
    pub rot: [Vec<f64>; 4],
    /// `f_rest` columns, channel-major.
    pub rest: Vec<Vec<f64>>,
    pub sh_degree: u32,
}

/// The logit of an opacity in `0..=1`, clamped so a fully opaque or fully
/// transparent byte stays finite.
pub(crate) fn logit(p: f64) -> f64 {
    let p = p.clamp(1e-5, 1.0 - 1e-5);
    (p / (1.0 - p)).ln()
}

/// Build the tagged document every splat reader returns.
pub(crate) fn build_document(
    columns: SplatColumns,
    context: &ImportContext,
    step: &str,
) -> Result<Document<f64>> {
    let SplatColumns {
        positions,
        scale,
        dc,
        opacity,
        rot,
        rest,
        sh_degree,
    } = columns;
    let count = positions.len();
    let mut cloud = PointCloud::from_points(positions).with_name(context.object_name());
    let mut put = |name: String, v: Vec<f64>| {
        cloud
            .attributes
            .set(name, Domain::Vertex, AttributeData::Scalar(v));
    };
    for (i, v) in dc.into_iter().enumerate() {
        put(format!("f_dc_{i}"), v);
    }
    put("opacity".into(), opacity);
    for (i, v) in scale.into_iter().enumerate() {
        put(format!("scale_{i}"), v);
    }
    for (i, v) in rot.into_iter().enumerate() {
        put(format!("rot_{i}"), v);
    }
    for (i, v) in rest.into_iter().enumerate() {
        put(format!("f_rest_{i}"), v);
    }
    cloud.validate()?;

    let mut document = Document::new(
        context
            .assume_frame
            .unwrap_or(CoordinateFrame::UNITLESS_Z_UP),
    );
    let id = document.add_cloud(cloud);
    let mut node = Node::new(context.object_name());
    node.geometry.push(GeometryRef::PointCloud(id));
    document.scene.add(node, None)?;
    tag_document(&mut document, sh_degree);
    document.record(
        step,
        format!("{count} gaussian splats, SH degree {sh_degree}"),
    );
    Ok(document)
}

/// Reads antimatter15 `.splat` files.
pub struct SplatImporter;

const STRIDE: usize = 32;

impl Importer for SplatImporter {
    fn format(&self) -> Format {
        Format::Splat
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        if bytes.is_empty() {
            return Err(IronError::parse(
                "splat",
                Location::Byte(0),
                "the file is empty, so it contains no splats",
            ));
        }
        if !bytes.len().is_multiple_of(STRIDE) {
            return Err(IronError::parse(
                "splat",
                Location::Byte(bytes.len() - bytes.len() % STRIDE),
                format!(
                    "{} bytes is not a whole number of 32-byte splats",
                    bytes.len()
                ),
            ));
        }
        let n = bytes.len() / STRIDE;
        let mut c = SplatColumns {
            positions: Vec::with_capacity(n),
            scale: std::array::from_fn(|_| Vec::with_capacity(n)),
            dc: std::array::from_fn(|_| Vec::with_capacity(n)),
            opacity: Vec::with_capacity(n),
            rot: std::array::from_fn(|_| Vec::with_capacity(n)),
            rest: Vec::new(),
            sh_degree: 0,
        };
        let f = |s: &[u8]| f32::from_le_bytes([s[0], s[1], s[2], s[3]]) as f64;
        for r in bytes.as_chunks::<STRIDE>().0 {
            c.positions
                .push(Vec3::new(f(&r[0..4]), f(&r[4..8]), f(&r[8..12])));
            for a in 0..3 {
                // Linear scale back to the log scale 3DGS stores.
                c.scale[a].push(f(&r[12 + 4 * a..]).max(1e-10).ln());
                c.dc[a].push((r[24 + a] as f64 / 255.0 - 0.5) / SH_C0);
            }
            c.opacity.push(logit(r[27] as f64 / 255.0));
            for a in 0..4 {
                c.rot[a].push((r[28 + a] as f64 - 128.0) / 128.0);
            }
        }
        build_document(c, context, "import_splat")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Encode one splat the way antimatter15's converter does.
    fn encode(out: &mut Vec<u8>, p: [f32; 3], s: [f32; 3], rgba: [u8; 4], q: [u8; 4]) {
        for v in p.iter().chain(&s) {
            out.extend_from_slice(&v.to_le_bytes());
        }
        out.extend_from_slice(&rgba);
        out.extend_from_slice(&q);
    }

    #[test]
    fn a_splat_file_round_trips_into_the_3dgs_attribute_set() {
        let mut bytes = Vec::new();
        encode(
            &mut bytes,
            [1.0, 2.0, 3.0],
            [0.5, 0.25, 2.0],
            [255, 128, 0, 128],
            [255, 128, 128, 128],
        );
        encode(
            &mut bytes,
            [-1.0, 0.0, 4.5],
            [1.0, 1.0, 1.0],
            [10, 20, 30, 255],
            [128, 192, 64, 128],
        );
        let doc = SplatImporter
            .read(&bytes, &ImportContext::default())
            .unwrap();
        assert_eq!(doc.metadata.get(META_KEY).map(String::as_str), Some("3dgs"));
        assert_eq!(
            doc.metadata.get(META_SH_DEGREE).map(String::as_str),
            Some("0")
        );
        let cloud = &doc.clouds[0];
        assert_eq!(cloud.positions.len(), 2);
        assert_eq!(cloud.positions[0], Vec3::new(1.0, 2.0, 3.0));
        assert_eq!(splat_sh_degree(cloud), Some(0));
        let s = |n: &str, i: usize| cloud.attributes.get(n).unwrap().data.as_scalars().unwrap()[i];
        assert!((s("scale_0", 0).exp() - 0.5).abs() < 1e-6);
        assert!((s("scale_2", 0).exp() - 2.0).abs() < 1e-6);
        assert!((0.5 + SH_C0 * s("f_dc_0", 0) - 1.0).abs() < 1e-9);
        assert!((0.5 + SH_C0 * s("f_dc_1", 0) - 128.0 / 255.0).abs() < 1e-9);
        let sigmoid = |x: f64| 1.0 / (1.0 + (-x).exp());
        assert!((sigmoid(s("opacity", 0)) - 128.0 / 255.0).abs() < 1e-9);
        assert!((sigmoid(s("opacity", 1)) - 1.0).abs() < 1e-4);
        // Rotation is (w, x, y, z): 255 -> 127/128, 128 -> 0.
        assert!((s("rot_0", 0) - 127.0 / 128.0).abs() < 1e-12);
        assert_eq!(s("rot_1", 0), 0.0);
        assert!((s("rot_1", 1) - 0.5).abs() < 1e-12);
    }

    #[test]
    fn an_empty_or_ragged_splat_file_is_refused() {
        let ctx = ImportContext::default();
        assert!(SplatImporter.read(&[], &ctx).is_err());
        assert!(SplatImporter.read(&[0u8; 40], &ctx).is_err());
    }
}
