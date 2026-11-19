//! `ON_Mesh`: triangle and quad meshes with normals, texture coordinates and
//! vertex colours, in the raw (major 1) and compressed (major 3) layouts.
//!
//! Follows cadmpeg-codec-rhino 0.6.12 `mesh.rs` (`decode`, `read_faces`,
//! `read_raw_channels`, `read_compressed_channels`, `read_counted_raw`,
//! `read_buffer`, `triangulate_faces`: the header, the index width, the five
//! channels and their sizes, the compressed-buffer prologue of a size, a
//! CRC-32 and a method, and the splitting of a quad along its shorter
//! diagonal).
//!
//! Changes from cadmpeg: the mesh is read onto `iron_geom::Mesh` (triangles,
//! with `normal`, `uv` and `color` attributes) instead of channels kept for
//! the writer; reading stops after the colour channel, so the surface
//! parameters, mapping tag, n-gon list and double-precision vertices that
//! follow are not read; an inflated buffer is bounded by its declared size,
//! by [`MAX_BUFFER`] and by the budget the whole archive shares, and its
//! CRC-32 must match; a channel whose count or size is off is dropped, as in
//! cadmpeg, but a mesh without vertices is refused; zlib is the engine's own.

use super::wire::*;
use crate::common::srgb_to_linear;
use iron_codec::inflate::{crc32, zlib_decompress};
use iron_core::{Vec2, Vec3, Vec4};
use iron_geom::Mesh;
use iron_geom::attribute::{AttributeData, Domain, names};

pub const ON_MESH: Uuid = uuid(
    0x4ed7_d4e4,
    0xe947,
    0x11d3,
    [0xbf, 0xe5, 0x00, 0x10, 0x83, 0x01, 0x22, 0xf0],
);

/// The most vertices or faces a mesh may declare.
pub const MAX_COUNT: usize = 1 << 24;
/// The most bytes one inflated buffer may have.
pub const MAX_BUFFER: usize = 256 << 20;
/// The most bytes all the buffers of an archive may inflate to.
pub const MAX_TOTAL: usize = 1 << 30;

/// What a mesh was read with, and what it was not.
pub struct Decoded {
    pub mesh: Mesh<f64>,
    /// Channels that were present but dropped (a count or size or CRC that
    /// did not match).
    pub dropped: Vec<&'static str>,
}

fn skip_optional_chunk(env: &Env<'_>, rd: &mut Rd<'_>) -> R<()> {
    let c = chunk_at(env.data, rd.pos(), rd.end(), env.ar)?;
    rd.skip(c.next - rd.pos())
}

/// One compressed buffer (a size, a CRC-32 and a method), or `None` when it
/// is empty or does not hold what it should.
fn buffer(
    env: &Env<'_>,
    rd: &mut Rd<'_>,
    expected: usize,
    name: &'static str,
    budget: &mut usize,
    dropped: &mut Vec<&'static str>,
) -> R<Option<Vec<u8>>> {
    let declared = rd.u32()? as usize;
    if declared == 0 {
        return Ok(None);
    }
    if declared > MAX_BUFFER {
        return Err(format!("the {name} buffer declares {declared} bytes"));
    }
    if declared > *budget {
        return Err("the meshes inflate to more than the archive may".into());
    }
    let crc = rd.u32()?;
    // Charged before any work is done, so that buffers that fail still count.
    *budget -= declared;
    let fits = declared == expected;
    let bytes = match rd.u8()? {
        0 => {
            let b = rd.take(declared)?;
            fits.then(|| b.to_vec())
        }
        1 => {
            let c = chunk_at(env.data, rd.pos(), rd.end(), env.ar)?;
            if c.typecode != ANONYMOUS || c.short {
                return Err(format!("the {name} buffer is not in an anonymous chunk"));
            }
            let body = env
                .data
                .get(c.body.clone())
                .ok_or("a chunk body outside the archive")?;
            let out = if fits {
                zlib_decompress(body, declared).ok()
            } else {
                None
            };
            rd.skip(c.next - rd.pos())?;
            out
        }
        _ => return Err(format!("the {name} buffer has an unknown method")),
    };
    match bytes {
        Some(b) if b.len() == expected && crc32(&b) == crc => Ok(Some(b)),
        _ => {
            dropped.push(name);
            Ok(None)
        }
    }
}

/// A raw channel: a count, then that many items.
fn counted<'a>(
    rd: &mut Rd<'a>,
    vertices: usize,
    item: usize,
    name: &'static str,
    dropped: &mut Vec<&'static str>,
) -> R<Option<&'a [u8]>> {
    let n = rd.i32()?;
    if n < 0 {
        dropped.push(name);
        return Ok(None);
    }
    if n == 0 {
        return Ok(None);
    }
    let n = n as usize;
    let bytes = n.checked_mul(item).ok_or("a mesh channel too large")?;
    let data = rd.take(bytes)?;
    if n != vertices {
        dropped.push(name);
        return Ok(None);
    }
    Ok(Some(data))
}

fn f32s(bytes: &[u8]) -> Vec<f32> {
    bytes
        .chunks_exact(4)
        .map(|c| f32::from_le_bytes([c[0], c[1], c[2], c[3]]))
        .collect()
}

/// A mesh from its class payload, coordinates scaled by `env.scale`.
pub fn decode(env: &Env<'_>, class: &Class, budget: &mut usize) -> R<Decoded> {
    let mut rd = Rd::new(env.data, class.data.clone())?;
    let (major, minor) = packed(&mut rd)?;
    if major == 0 || major == 2 || major > 3 {
        return Err(format!("an unsupported mesh version {major}.{minor}"));
    }
    let count = |rd: &mut Rd<'_>| -> R<usize> {
        let n = usize::try_from(rd.i32()?).map_err(|_| "a negative mesh count".to_string())?;
        if n > MAX_COUNT {
            return Err(format!("a mesh of {n} items is too large"));
        }
        Ok(n)
    };
    let nv = count(&mut rd)?;
    let nf = count(&mut rd)?;
    rd.skip(64 + 16 + 64 + 4)?;
    for _ in 0..5 {
        match rd.u8()? {
            0 => {}
            1 => skip_optional_chunk(env, &mut rd)?,
            _ => return Err("an invalid presence flag in a mesh".into()),
        }
    }
    let width = match rd.i32()? {
        1 => 1,
        2 => 2,
        4 => 4,
        _ => return Err("an invalid mesh face index width".into()),
    };
    let nbytes = nf
        .checked_mul(4 * width)
        .ok_or("a mesh with too many faces")?;
    let raw = rd.take(nbytes)?;
    let index = |i: usize| -> Option<u32> {
        let at = i * width;
        let b = raw.get(at..at + width)?;
        Some(match width {
            1 => u32::from(b[0]),
            2 => u32::from(u16::from_le_bytes([b[0], b[1]])),
            _ => u32::from_le_bytes([b[0], b[1], b[2], b[3]]),
        })
    };
    let mut quads: Vec<[u32; 4]> = Vec::with_capacity(nf);
    for f in 0..nf {
        let mut q = [0u32; 4];
        for (k, slot) in q.iter_mut().enumerate() {
            let v = index(f * 4 + k).ok_or("a mesh face index is cut off")?;
            if v as usize >= nv {
                return Err("a mesh face index is out of range".into());
            }
            *slot = v;
        }
        quads.push(q);
    }

    let mut dropped = Vec::new();
    let (pos, nrm, uv, col): (Vec<u8>, Vec<u8>, Vec<u8>, Vec<u8>) = if major == 1 {
        let mut ch = |item: usize, name: &'static str| -> R<Vec<u8>> {
            Ok(counted(&mut rd, nv, item, name, &mut dropped)?
                .unwrap_or_default()
                .to_vec())
        };
        let pos = ch(12, "vertices")?;
        let nrm = ch(12, "normals")?;
        let uv = ch(8, "texture coordinates")?;
        ch(16, "curvature")?;
        let col = ch(4, "colours")?;
        (pos, nrm, uv, col)
    } else {
        let mut next = |item: usize, name: &'static str| -> R<Vec<u8>> {
            Ok(buffer(env, &mut rd, nv * item, name, budget, &mut dropped)?.unwrap_or_default())
        };
        let pos = next(12, "vertices")?;
        let nrm = next(12, "normals")?;
        let uv = next(8, "texture coordinates")?;
        next(16, "curvature")?;
        let col = next(4, "colours")?;
        (pos, nrm, uv, col)
    };
    if pos.len() != nv * 12 || nv == 0 {
        return Err("a mesh without its vertices".into());
    }
    let s = env.scale;
    let fp = f32s(&pos);
    let mut positions = Vec::with_capacity(nv);
    for p in fp.chunks_exact(3) {
        let v = [
            f64::from(p[0]) * s,
            f64::from(p[1]) * s,
            f64::from(p[2]) * s,
        ];
        if !finite(v) {
            return Err("a mesh vertex that is not finite".into());
        }
        positions.push(Vec3::new(v[0], v[1], v[2]));
    }
    let at = |i: u32| positions.get(i as usize).copied();
    let mut tris: Vec<u32> = Vec::with_capacity(nf * 3);
    for [a, b, c, d] in quads {
        let (Some(pa), Some(pb), Some(pc)) = (at(a), at(b), at(c)) else {
            continue;
        };
        if c == d || a == d {
            if a != b && b != c && a != c {
                tris.extend([a, b, c]);
            }
            continue;
        }
        let Some(pd) = at(d) else { continue };
        let mut u = vec![a, b, c, d];
        u.sort_unstable();
        u.dedup();
        if u.len() == 4 {
            let (ac, bd) = ((pc - pa).length(), (pd - pb).length());
            if ac <= bd {
                tris.extend([a, b, c, a, c, d]);
            } else {
                tris.extend([a, b, d, b, c, d]);
            }
        } else if u.len() == 3 {
            // One corner repeated: the triangle of the others.
            let mut seen: Vec<u32> = Vec::new();
            for v in [a, b, c, d] {
                if !seen.contains(&v) {
                    seen.push(v);
                }
            }
            tris.extend(seen);
        }
    }
    let mut mesh = Mesh::from_triangles(positions, tris);
    if nrm.len() == nv * 12 {
        let n: Vec<Vec3<f64>> = f32s(&nrm)
            .chunks_exact(3)
            .map(|c| Vec3::new(f64::from(c[0]), f64::from(c[1]), f64::from(c[2])))
            .collect();
        if n.iter()
            .all(|v| v.x().is_finite() && v.y().is_finite() && v.z().is_finite())
        {
            mesh.attributes
                .set(names::NORMAL, Domain::Vertex, AttributeData::Vec3(n));
        } else {
            dropped.push("normals");
        }
    }
    if uv.len() == nv * 8 {
        let t: Vec<Vec2<f64>> = f32s(&uv)
            .chunks_exact(2)
            .map(|c| Vec2::new(f64::from(c[0]), f64::from(c[1])))
            .collect();
        if t.iter().all(|v| v.x().is_finite() && v.y().is_finite()) {
            mesh.attributes
                .set(names::UV, Domain::Vertex, AttributeData::Vec2(t));
        } else {
            dropped.push("texture coordinates");
        }
    }
    if col.len() == nv * 4 {
        let c: Vec<Vec4<f64>> = col
            .chunks_exact(4)
            .map(|c| {
                let l = |b: u8| f64::from(srgb_to_linear(f32::from(b) / 255.0));
                Vec4::new(l(c[0]), l(c[1]), l(c[2]), 1.0)
            })
            .collect();
        mesh.attributes
            .set(names::COLOR, Domain::Vertex, AttributeData::Vec4(c));
    }
    Ok(Decoded { mesh, dropped })
}

fn finite(v: [f64; 3]) -> bool {
    v.iter().all(|c| c.is_finite())
}
