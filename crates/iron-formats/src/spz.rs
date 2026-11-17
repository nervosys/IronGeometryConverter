//! Niantic SPZ Gaussian splats.
//!
//! A gzip stream holding a 16-byte header and then, each as one array over all
//! splats, in this order:
//!
//! | array     | bytes per splat | decoding |
//! |-----------|-----------------|----------|
//! | positions | 9 (v1: 18)      | 3 x signed 24-bit LE fixed point, `/ 2^fractionalBits` (v1: 3 x f16) |
//! | alphas    | 1               | sigmoid opacity x 255, so `opacity = logit(a / 255)` |
//! | colours   | 3               | `f_dc = (c / 255 - 0.5) / 0.15` |
//! | scales    | 3               | `log scale = c / 16 - 10` |
//! | rotations | 3 (v3: 4)       | v1/v2: `xyz = c / 127.5 - 1`, `w = sqrt(1 - \|xyz\|^2)`; v3: smallest-three |
//! | SH        | `3 * dim`       | `(c - 128) / 128` |
//!
//! The header is magic `0x5053474e` ("NGSP"), version, point count (u32 each),
//! then SH degree, fractional bits, flags (bit 0 antialiased) and a reserved
//! byte. SH is stored per splat, coefficient-major with RGB interleaved
//! (`[coefficient][channel]`); the 3DGS PLY layout is channel-major, so it is
//! reordered here. Checked against F3D's `vtkF3DSPZReader`, which reads v2 and
//! v3 only; v1 (f16 positions) follows the reference library and is untested
//! against a real file.
//!
//! Without the `spz` feature the format is still detected, and reading it
//! reports that this build cannot.

use crate::format::Format;
use crate::registry::{ImportContext, Importer};
use iron_core::{IronError, Result};
use iron_geom::Document;

/// `"NGSP"` read as a little-endian u32.
#[cfg(feature = "spz")]
const MAGIC: u32 = 0x5053_474e;

/// Reads SPZ.
pub struct SpzImporter;

impl Importer for SpzImporter {
    fn format(&self) -> Format {
        Format::Spz
    }

    fn read(&self, bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
        #[cfg(feature = "spz")]
        {
            decode(bytes, context)
        }
        #[cfg(not(feature = "spz"))]
        {
            let _ = (bytes, context);
            Err(IronError::Unsupported {
                format: "spz".into(),
                direction: "reading in this build, which was compiled without the `spz` feature,",
            })
        }
    }
}

#[cfg(feature = "spz")]
fn f16_to_f64(h: u16) -> f64 {
    let sign = if h & 0x8000 != 0 { -1.0 } else { 1.0 };
    let exp = ((h >> 10) & 0x1f) as i32;
    let frac = (h & 0x3ff) as f64;
    sign * match exp {
        0 => frac * 2f64.powi(-24),
        31 => {
            if frac == 0.0 {
                f64::INFINITY
            } else {
                f64::NAN
            }
        }
        e => (1.0 + frac / 1024.0) * 2f64.powi(e - 15),
    }
}

#[cfg(feature = "spz")]
fn decode(bytes: &[u8], context: &ImportContext) -> Result<Document<f64>> {
    use crate::splat::{SplatColumns, build_document, logit};
    use iron_core::{Location, Vec3};
    use std::io::Read;

    let err = |detail: String| IronError::parse("spz", Location::Unknown, detail);
    if bytes.len() < 2 || bytes[0] != 0x1f || bytes[1] != 0x8b {
        return Err(err("not a gzip stream (SPZ is gzip-compressed)".into()));
    }
    let mut gz = flate2::read::GzDecoder::new(bytes);
    let mut head = [0u8; 16];
    gz.read_exact(&mut head)
        .map_err(|e| err(format!("the gzip stream is damaged or too short: {e}")))?;
    let u32_at = |o: usize| u32::from_le_bytes([head[o], head[o + 1], head[o + 2], head[o + 3]]);
    if u32_at(0) != MAGIC {
        return Err(err("the header magic is not NGSP".into()));
    }
    let version = u32_at(4);
    if !(1..=3).contains(&version) {
        return Err(err(format!(
            "SPZ version {version} is not supported (1 to 3 are)"
        )));
    }
    let n = u32_at(8) as usize;
    let degree = head[12] as usize;
    let frac_bits = head[13] as u32;
    if degree > 4 {
        return Err(err(format!("SH degree {degree} is out of range")));
    }
    if frac_bits > 30 {
        return Err(err(format!("{frac_bits} fractional bits is out of range")));
    }
    let dim = (degree + 1) * (degree + 1) - 1;
    let pos_bytes = if version == 1 { 6 } else { 3 };
    let rot_bytes = if version == 3 { 4 } else { 3 };
    let per_splat = 3 * pos_bytes + 1 + 3 + 3 + rot_bytes + 3 * dim;
    // The count is the attacker's to choose and gzip inflates ~1000:1, so a
    // few megabytes of file could otherwise expand to gigabytes of payload and
    // then to eight bytes per decoded attribute on top. The largest published
    // scenes hold a few million splats.
    const MAX_SPLATS: usize = 1 << 24;
    const MAX_BODY_BYTES: usize = 1 << 30;
    if n > MAX_SPLATS {
        return Err(err(format!(
            "the header declares {n} splats; at most {MAX_SPLATS} are read"
        )));
    }
    let body = n
        .checked_mul(per_splat)
        .filter(|&b| b <= MAX_BODY_BYTES)
        .ok_or_else(|| {
            err(format!(
                "{n} splats of {per_splat} bytes exceed the {} MiB this reader decompresses",
                MAX_BODY_BYTES >> 20
            ))
        })?;

    // Never trust the declared count for an allocation: read at most `body`
    // bytes and see how many actually arrive.
    let mut data = Vec::new();
    gz.take(body as u64)
        .read_to_end(&mut data)
        .map_err(|e| err(format!("the gzip stream is damaged: {e}")))?;
    if data.len() < body {
        return Err(err(format!(
            "the header declares {n} splats ({body} bytes) but the stream holds {}",
            data.len()
        )));
    }
    if n == 0 {
        return Err(err("the file holds no splats".into()));
    }

    let (pos, rest) = data.split_at(n * 3 * pos_bytes);
    let (alpha, rest) = rest.split_at(n);
    let (color, rest) = rest.split_at(n * 3);
    let (scale, rest) = rest.split_at(n * 3);
    let (rot, sh) = rest.split_at(n * rot_bytes);

    let pscale = 1.0 / (1u64 << frac_bits) as f64;
    let mut c = SplatColumns {
        positions: Vec::with_capacity(n),
        scale: std::array::from_fn(|_| Vec::with_capacity(n)),
        dc: std::array::from_fn(|_| Vec::with_capacity(n)),
        opacity: Vec::with_capacity(n),
        rot: std::array::from_fn(|_| Vec::with_capacity(n)),
        rest: (0..3 * dim).map(|_| Vec::with_capacity(n)).collect(),
        sh_degree: degree.min(3) as u32,
    };
    for i in 0..n {
        let p = &pos[i * 3 * pos_bytes..][..3 * pos_bytes];
        let coord = |a: usize| -> f64 {
            if version == 1 {
                f16_to_f64(u16::from_le_bytes([p[2 * a], p[2 * a + 1]]))
            } else {
                let q = &p[3 * a..3 * a + 3];
                let mut v = q[0] as i32 | (q[1] as i32) << 8 | (q[2] as i32) << 16;
                if v & 0x80_0000 != 0 {
                    v |= !0xff_ffff; // sign-extend
                }
                v as f64 * pscale
            }
        };
        c.positions.push(Vec3::new(coord(0), coord(1), coord(2)));
        c.opacity.push(logit(alpha[i] as f64 / 255.0));
        for a in 0..3 {
            c.dc[a].push((color[i * 3 + a] as f64 / 255.0 - 0.5) / 0.15);
            c.scale[a].push(scale[i * 3 + a] as f64 / 16.0 - 10.0);
        }
        let q: [f64; 4] = if version == 3 {
            // Smallest-three: 2 bits naming the largest component, then three
            // 10-bit fields (sign, 9-bit magnitude of value * sqrt2), in
            // x, y, z, w component order.
            let r = &rot[i * 4..i * 4 + 4];
            let mut comp = u32::from_le_bytes([r[0], r[1], r[2], r[3]]);
            let largest = (comp >> 30) as usize;
            let mut xyzw = [0.0f64; 4];
            let mut sum = 0.0;
            for k in (0..4).rev() {
                if k != largest {
                    let mag = (comp & 0x1ff) as f64;
                    let neg = (comp >> 9) & 1 == 1;
                    comp >>= 10;
                    let v = std::f64::consts::FRAC_1_SQRT_2 * mag / 511.0;
                    xyzw[k] = if neg { -v } else { v };
                    sum += xyzw[k] * xyzw[k];
                }
            }
            xyzw[largest] = (1.0 - sum).max(0.0).sqrt();
            [xyzw[3], xyzw[0], xyzw[1], xyzw[2]]
        } else {
            let r = &rot[i * 3..i * 3 + 3];
            let x = r[0] as f64 / 127.5 - 1.0;
            let y = r[1] as f64 / 127.5 - 1.0;
            let z = r[2] as f64 / 127.5 - 1.0;
            [(1.0 - x * x - y * y - z * z).max(0.0).sqrt(), x, y, z]
        };
        for (column, value) in c.rot.iter_mut().zip(q) {
            column.push(value);
        }
        // [coefficient][channel] per splat -> channel-major f_rest columns.
        let s = &sh[i * 3 * dim..][..3 * dim];
        for j in 0..dim {
            for ch in 0..3 {
                c.rest[ch * dim + j].push((s[j * 3 + ch] as f64 - 128.0) / 128.0);
            }
        }
    }
    let flags = head[14];
    let mut doc = build_document(c, context, "import_spz")?;
    doc.metadata
        .insert("spz_version".into(), version.to_string());
    doc.metadata
        .insert("spz_antialiased".into(), (flags & 1 == 1).to_string());
    Ok(doc)
}

#[cfg(all(test, feature = "spz"))]
mod tests {
    use super::*;
    use crate::splat::{META_KEY, splat_sh_degree};
    use flate2::{Compression, write::GzEncoder};
    use std::io::Write;

    /// `(position, alpha, rgb, scale, rot3, sh)` with `sh` of `3 * dim` bytes.
    type S = ([f64; 3], u8, [u8; 3], [u8; 3], [u8; 3], Vec<u8>);

    fn build(version: u32, degree: u8, frac: u8, splats: &[S]) -> Vec<u8> {
        let mut raw = Vec::new();
        raw.extend_from_slice(&MAGIC.to_le_bytes());
        raw.extend_from_slice(&version.to_le_bytes());
        raw.extend_from_slice(&(splats.len() as u32).to_le_bytes());
        raw.extend_from_slice(&[degree, frac, 1, 0]);
        for s in splats {
            for v in s.0 {
                let f = (v * (1u64 << frac) as f64).round() as i32;
                raw.extend_from_slice(&f.to_le_bytes()[..3]);
            }
        }
        raw.extend(splats.iter().map(|s| s.1));
        raw.extend(splats.iter().flat_map(|s| s.2));
        raw.extend(splats.iter().flat_map(|s| s.3));
        raw.extend(splats.iter().flat_map(|s| s.4));
        raw.extend(splats.iter().flat_map(|s| s.5.clone()));
        let mut gz = GzEncoder::new(Vec::new(), Compression::default());
        gz.write_all(&raw).unwrap();
        gz.finish().unwrap()
    }

    #[test]
    fn a_synthetic_spz_round_trips_and_reorders_sh_channel_major() {
        // Degree 1: three coefficients, RGB interleaved per coefficient.
        let sh: Vec<u8> = (0..9).map(|v| 128 + v * 8).collect();
        let splats: Vec<S> = vec![
            (
                [1.5, -2.0, 0.25],
                255,
                [128, 255, 0],
                [160, 176, 192],
                [128, 128, 128],
                sh.clone(),
            ),
            (
                [-0.5, 3.0, -4.0],
                0,
                [0, 0, 0],
                [160, 160, 160],
                [255, 128, 128],
                sh,
            ),
        ];
        let doc = SpzImporter
            .read(&build(2, 1, 12, &splats), &ImportContext::default())
            .unwrap();
        assert_eq!(doc.metadata.get(META_KEY).map(String::as_str), Some("3dgs"));
        let cloud = &doc.clouds[0];
        assert_eq!(splat_sh_degree(cloud), Some(1));
        assert_eq!(cloud.positions[0].c, [1.5, -2.0, 0.25]);
        assert_eq!(cloud.positions[1].c, [-0.5, 3.0, -4.0]);
        let s = |n: &str, i: usize| cloud.attributes.get(n).unwrap().data.as_scalars().unwrap()[i];
        assert_eq!(s("scale_0", 0), 0.0);
        assert_eq!(s("scale_1", 0), 1.0);
        assert_eq!(s("scale_2", 0), 2.0);
        assert!((s("f_dc_1", 0) - 0.5 / 0.15).abs() < 1e-9);
        assert!((s("f_dc_2", 0) + 0.5 / 0.15).abs() < 1e-9);
        assert!((s("rot_0", 0) - 1.0).abs() < 1e-3);
        // x = 255 / 127.5 - 1 = 1, so w = 0.
        assert!((s("rot_1", 1) - 1.0).abs() < 1e-12 && s("rot_0", 1) == 0.0);
        // Stored [coefficient][channel]; f_rest is channel-major.
        let dq = |b: u8| (b as f64 - 128.0) / 128.0;
        for j in 0..3 {
            for ch in 0..3 {
                let want = dq(128 + (j * 3 + ch) as u8 * 8);
                assert_eq!(s(&format!("f_rest_{}", ch * 3 + j), 0), want);
            }
        }
        assert!(s("opacity", 0) > 8.0 && s("opacity", 1) < -8.0);
    }

    #[test]
    fn damaged_spz_is_an_error_not_a_panic() {
        let ctx = ImportContext::default();
        assert!(SpzImporter.read(b"plain", &ctx).is_err());
        let good = build(2, 0, 12, &[([0.0; 3], 1, [0; 3], [0; 3], [0; 3], vec![])]);
        assert!(SpzImporter.read(&good[..good.len() / 2], &ctx).is_err());
    }

    /// F3D's test data directory, from `IGV_F3D_DATA`, as the other
    /// reference-data tests read it; the test is skipped without it.
    fn data_file(name: &str) -> Option<Vec<u8>> {
        let dir = std::env::var_os("IGV_F3D_DATA")?;
        std::fs::read(std::path::Path::new(&dir).join(name)).ok()
    }

    #[test]
    fn a_declared_count_past_the_cap_is_refused_before_inflating() {
        let mut raw = Vec::new();
        raw.extend_from_slice(&MAGIC.to_le_bytes());
        raw.extend_from_slice(&2u32.to_le_bytes());
        raw.extend_from_slice(&u32::MAX.to_le_bytes());
        raw.extend_from_slice(&[0, 12, 0, 0]);
        let mut gz = GzEncoder::new(Vec::new(), Compression::default());
        gz.write_all(&raw).unwrap();
        let file = gz.finish().unwrap();
        let err = SpzImporter
            .read(&file, &ImportContext::default())
            .unwrap_err();
        assert!(err.to_string().contains("at most"), "{err}");
    }

    #[test]
    fn the_f3d_sample_files_decode_when_present() {
        let ctx = ImportContext::default();
        for name in [
            "hornedlizard_small_d0.spz",
            "hornedlizard_small_d1.spz",
            "hornedlizard_small_d2.spz",
            "hornedlizard_small_d3.spz",
            "bonsai.spz",
        ] {
            let Some(bytes) = data_file(name) else {
                continue;
            };
            let doc = SpzImporter
                .read(&bytes, &ctx)
                .unwrap_or_else(|e| panic!("{name}: {e}"));
            let cloud = &doc.clouds[0];
            assert!(!cloud.positions.is_empty(), "{name}");
            assert!(
                cloud
                    .positions
                    .iter()
                    .all(|p| p.c.iter().all(|v| v.is_finite())),
                "{name}"
            );
            let got = splat_sh_degree(cloud).unwrap();
            if let Some(d) = name.strip_prefix("hornedlizard_small_d") {
                assert_eq!(got.to_string(), d[..1], "{name}");
            }
        }
        for name in [
            "invalid_spz_gzip_corrupted.spz",
            "invalid_spz_gzip_truncated.spz",
            "invalid_spz_magic.spz",
            "invalid_spz_version.spz",
        ] {
            if let Some(bytes) = data_file(name) {
                assert!(
                    SpzImporter.read(&bytes, &ctx).is_err(),
                    "{name} should be refused"
                );
            }
        }
    }
}
