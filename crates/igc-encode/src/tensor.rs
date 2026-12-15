//! Getting the arrays out of the engine and into a training script.
//!
//! ## Why this is not JSON
//!
//! Everything else an agent asks the engine for comes back as JSON, and for
//! every other operation that is right — a mass-properties report is a dozen
//! numbers a model can read and reason about. An encoding is not that. A 64³
//! signed-distance grid is 262,144 floats; as JSON it is several megabytes of
//! text that would fill an agent's context with digits it cannot use, take
//! longer to parse than to compute, and lose the last bits of every value on
//! the way through. The numbers are not *for* the agent. They are for the
//! model behind it.
//!
//! So the tensors leave through a side door. The operation returns a
//! [`Manifest`] — small, structured, and genuinely informative — and the arrays
//! land beside it as files. The agent reads the manifest; the training script
//! reads the arrays.
//!
//! ## Why `.npy`
//!
//! Because it already exists and everything reads it. `numpy.load`, `torch`,
//! `jax` and every dataset loader in between open a `.npy` with no adapter, no
//! dependency and no version negotiation. The format is a magic number, a
//! one-line header and the raw buffer — small enough to implement correctly in
//! sixty lines and verify against the specification, which is a better trade
//! than inventing a container that only this engine can read. The engine
//! already has `.igx` for the case where geometry must round-trip; this is the
//! case where it must *leave*.

use std::fs;
use std::io::Write;
use std::path::{Path, PathBuf};

use igc_autodiff::Scalar;
use igc_core::{IronError, Result, Vec3};
use serde::{Deserialize, Serialize};

use crate::grid::Grid;
use crate::normalize::Normalization;
use crate::sample::SurfaceSamples;

/// The element type an array is written as.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Dtype {
    /// 32-bit float. The default, because it is what models train in and it
    /// halves the size of a dataset.
    #[default]
    F32,
    /// 64-bit float, for the cases where an encoding is being checked against
    /// an analytic value rather than learned from.
    F64,
}

impl Dtype {
    /// The `descr` string numpy expects: little-endian, explicit width.
    fn descr(self) -> &'static str {
        match self {
            Dtype::F32 => "<f4",
            Dtype::F64 => "<f8",
        }
    }

    fn width(self) -> usize {
        match self {
            Dtype::F32 => 4,
            Dtype::F64 => 8,
        }
    }
}

/// A named, shaped array on its way out of the engine.
#[derive(Debug, Clone)]
pub struct Tensor {
    pub name: String,
    pub shape: Vec<usize>,
    pub dtype: Dtype,
    /// Values in C order, held in `f64` until they are written.
    pub data: Vec<f64>,
}

impl Tensor {
    /// Build a tensor, checking that the data really has the shape claimed.
    ///
    /// The check is the point: a shape that disagrees with its buffer produces
    /// an array that loads without complaint and is silently wrong, which is
    /// the single most expensive way to lose a week of training.
    pub fn new(
        name: impl Into<String>,
        shape: Vec<usize>,
        dtype: Dtype,
        data: Vec<f64>,
    ) -> Result<Self> {
        let name = name.into();
        if shape.is_empty() {
            return Err(IronError::invalid_parameter(
                "shape",
                format!("array '{name}' was given no shape"),
            ));
        }
        let expected: usize = shape.iter().product();
        if expected != data.len() {
            return Err(IronError::internal(format!(
                "array '{name}' claims shape {shape:?} ({expected} values) but holds {}",
                data.len()
            )));
        }
        Ok(Self {
            name,
            shape,
            dtype,
            data,
        })
    }

    /// `n × 3` from a list of vectors.
    pub fn from_vec3<S: Scalar>(
        name: impl Into<String>,
        points: &[Vec3<S>],
        dtype: Dtype,
    ) -> Result<Self> {
        let mut data = Vec::with_capacity(points.len() * 3);
        for p in points {
            data.push(p.x().value());
            data.push(p.y().value());
            data.push(p.z().value());
        }
        Self::new(name, vec![points.len(), 3], dtype, data)
    }

    /// `res × res × res` from a grid, in the layout [`crate::grid`] documents.
    pub fn from_grid<S: Scalar>(
        name: impl Into<String>,
        grid: &Grid<S>,
        dtype: Dtype,
    ) -> Result<Self> {
        let shape = grid.shape().to_vec();
        let data = grid.values.iter().map(|v| v.value()).collect();
        Self::new(name, shape, dtype, data)
    }

    /// The size of the array body, excluding the header.
    pub fn byte_len(&self) -> usize {
        self.data.len() * self.dtype.width()
    }

    /// The complete `.npy` file, header and all.
    pub fn to_npy(&self) -> Vec<u8> {
        let mut shape = String::from("(");
        for (i, n) in self.shape.iter().enumerate() {
            if i > 0 {
                shape.push_str(", ");
            }
            shape.push_str(&n.to_string());
        }
        // numpy's repr of a 1-tuple needs the trailing comma, and its parser
        // accepts it for every rank, so it is always written.
        shape.push_str(",)");

        let header = format!(
            "{{'descr': '{}', 'fortran_order': False, 'shape': {shape}, }}",
            self.dtype.descr()
        );

        // The spec requires the header to be padded with spaces and terminated
        // by a newline such that the whole preamble is a multiple of 64 bytes —
        // that is what keeps the array body aligned for a memory-mapped read.
        const PREAMBLE: usize = 6 + 2 + 2; // magic, version, header length
        let unpadded = PREAMBLE + header.len() + 1;
        let padded = unpadded.div_ceil(64) * 64;
        let padding = padded - unpadded;

        let mut out = Vec::with_capacity(padded + self.byte_len());
        out.extend_from_slice(b"\x93NUMPY");
        out.push(1); // major
        out.push(0); // minor
        let header_len = (padded - PREAMBLE) as u16;
        out.extend_from_slice(&header_len.to_le_bytes());
        out.extend_from_slice(header.as_bytes());
        out.extend(std::iter::repeat_n(b' ', padding));
        out.push(b'\n');

        match self.dtype {
            Dtype::F32 => {
                for v in &self.data {
                    out.extend_from_slice(&(*v as f32).to_le_bytes());
                }
            }
            Dtype::F64 => {
                for v in &self.data {
                    out.extend_from_slice(&v.to_le_bytes());
                }
            }
        }
        out
    }

    /// Write the array to `path`.
    pub fn write_npy(&self, path: &Path) -> Result<()> {
        let bytes = self.to_npy();
        let mut file =
            fs::File::create(path).map_err(|e| IronError::io("create", path.to_path_buf(), e))?;
        file.write_all(&bytes)
            .map_err(|e| IronError::io("write", path.to_path_buf(), e))?;
        Ok(())
    }
}

/// One array's entry in a manifest.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ArrayEntry {
    pub name: String,
    /// Relative to the manifest.
    pub path: String,
    pub shape: Vec<usize>,
    pub dtype: Dtype,
    pub bytes: usize,
    /// What the values mean, in words, because a shape does not say.
    pub description: String,
}

/// What an encoding produced, and everything needed to interpret it.
///
/// This is the part the agent sees. It is deliberately small and deliberately
/// complete: shapes so a loader can assert them, the normalisation so a
/// prediction can be returned to real units, the seed so the set can be
/// regenerated, and the units the model was in before any of it happened.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Manifest {
    /// The engine version that wrote it.
    pub engine: String,
    /// Which encoding this is, by name.
    pub encoding: String,
    pub arrays: Vec<ArrayEntry>,
    pub normalization: Normalization,
    /// The units the source model declared, if it declared any.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub source_units: Option<String>,
    /// The seed, for the encodings that draw.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub seed: Option<u64>,
    /// How the values are laid out and anything a consumer would otherwise
    /// have to guess.
    pub notes: Vec<String>,
}

impl Manifest {
    pub fn new(encoding: impl Into<String>, normalization: Normalization) -> Self {
        Self {
            engine: env!("CARGO_PKG_VERSION").to_string(),
            encoding: encoding.into(),
            arrays: Vec::new(),
            normalization,
            source_units: None,
            seed: None,
            notes: Vec::new(),
        }
    }

    pub fn with_seed(mut self, seed: u64) -> Self {
        self.seed = Some(seed);
        self
    }

    pub fn with_source_units(mut self, units: impl Into<String>) -> Self {
        self.source_units = Some(units.into());
        self
    }

    pub fn note(mut self, note: impl Into<String>) -> Self {
        self.notes.push(note.into());
        self
    }

    /// Record a tensor in the manifest.
    pub fn record(&mut self, tensor: &Tensor, description: impl Into<String>) {
        self.arrays.push(ArrayEntry {
            name: tensor.name.clone(),
            path: format!("{}.npy", tensor.name),
            shape: tensor.shape.clone(),
            dtype: tensor.dtype,
            bytes: tensor.byte_len(),
            description: description.into(),
        });
    }

    /// The total size of the arrays this manifest describes.
    pub fn total_bytes(&self) -> usize {
        self.arrays.iter().map(|a| a.bytes).sum()
    }
}

/// An encoding ready to be written: the arrays and the manifest that explains
/// them.
#[derive(Debug, Clone)]
pub struct Encoding {
    pub manifest: Manifest,
    pub tensors: Vec<Tensor>,
}

impl Encoding {
    /// Write every array and `manifest.json` into `directory`, creating it if
    /// it does not exist.
    ///
    /// Returns the paths written, manifest last.
    pub fn write_to(&self, directory: &Path) -> Result<Vec<PathBuf>> {
        fs::create_dir_all(directory)
            .map_err(|e| IronError::io("create directory", directory.to_path_buf(), e))?;

        let mut written = Vec::with_capacity(self.tensors.len() + 1);
        for tensor in &self.tensors {
            let path = directory.join(format!("{}.npy", tensor.name));
            tensor.write_npy(&path)?;
            written.push(path);
        }

        let manifest_path = directory.join("manifest.json");
        let json = serde_json::to_string_pretty(&self.manifest)
            .map_err(|e| IronError::Json(e.to_string()))?;
        fs::write(&manifest_path, json)
            .map_err(|e| IronError::io("write", manifest_path.clone(), e))?;
        written.push(manifest_path);

        Ok(written)
    }
}

/// Package surface samples as an encoding.
pub fn encode_samples<S: Scalar>(
    samples: &SurfaceSamples<S>,
    normalization: &Normalization,
    dtype: Dtype,
) -> Result<Encoding> {
    let canonical: Vec<Vec3<S>> = samples
        .positions
        .iter()
        .map(|p| normalization.apply(*p))
        .collect();

    let points = Tensor::from_vec3("points", &canonical, dtype)?;
    let normals = Tensor::from_vec3("normals", &samples.normals, dtype)?;

    let mut manifest = Manifest::new("surface_samples", *normalization)
        .with_seed(samples.seed)
        .note("points are in canonical space; multiply by scale and add center to return to the model's own units")
        .note("normals are unit vectors and are unaffected by the normalisation, which is a uniform similarity");
    manifest.record(&points, "sampled surface positions, area-weighted");
    manifest.record(&normals, "the unit surface normal at each point");

    Ok(Encoding {
        manifest,
        tensors: vec![points, normals],
    })
}

/// Package a grid as an encoding.
pub fn encode_grid<S: Scalar>(grid: &Grid<S>, dtype: Dtype) -> Result<Encoding> {
    let name = grid.field.as_str();
    let tensor = Tensor::from_grid(name, grid, dtype)?;

    let description = match grid.field {
        crate::grid::Field::SignedDistance => "signed distance in canonical units; negative inside",
        crate::grid::Field::Occupancy => "1 inside the surface, 0 outside",
    };

    let mut manifest = Manifest::new(name, grid.normalization)
        .note("shape is (resolution, resolution, resolution) indexed [z][y][x]; x varies fastest")
        .note(format!(
            "the grid spans +/-{} canonical units, in cells of {}",
            grid.spec.half_extent,
            grid.spec.cell_size()
        ));

    if grid.field == crate::grid::Field::SignedDistance {
        manifest =
            manifest.note("distances are canonical; multiply by scale for the model's own units");
    }

    manifest.record(&tensor, description);
    Ok(Encoding {
        manifest,
        tensors: vec![tensor],
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::grid::{GridSpec, sdf_grid};
    use crate::normalize::Canonical;
    use crate::sample::sample_surface;
    use crate::sdf::SignedDistance;
    use igc_geom::{Mesh, primitives};

    fn cube() -> Mesh<f64> {
        primitives::box_mesh::<f64>(Vec3::splat(2.0))
    }

    /// Parse back the parts of a `.npy` header a loader depends on.
    fn parse_npy(bytes: &[u8]) -> (String, usize) {
        assert_eq!(&bytes[..6], b"\x93NUMPY", "magic number");
        assert_eq!(bytes[6], 1, "major version");
        assert_eq!(bytes[7], 0, "minor version");
        let header_len = u16::from_le_bytes([bytes[8], bytes[9]]) as usize;
        let header = String::from_utf8(bytes[10..10 + header_len].to_vec()).unwrap();
        (header, 10 + header_len)
    }

    #[test]
    fn the_npy_preamble_is_a_multiple_of_sixty_four() {
        // What keeps the array body aligned for a memory-mapped read. Checked
        // across many shapes because the padding is computed from the header's
        // length, which varies with the shape's digits.
        for n in [1usize, 9, 99, 999, 99_999] {
            let t = Tensor::new("a", vec![n], Dtype::F32, vec![0.0; n]).unwrap();
            let bytes = t.to_npy();
            let (_, body) = parse_npy(&bytes);
            assert_eq!(body % 64, 0, "body starts at {body} for shape ({n},)");
        }
    }

    #[test]
    fn the_header_says_what_numpy_needs_to_hear() {
        let t = Tensor::new("a", vec![4, 3], Dtype::F32, vec![0.0; 12]).unwrap();
        let (header, _) = parse_npy(&t.to_npy());
        assert!(header.contains("'descr': '<f4'"), "{header}");
        assert!(header.contains("'fortran_order': False"), "{header}");
        assert!(header.contains("'shape': (4, 3,)"), "{header}");
        assert!(
            header.ends_with('\n'),
            "the header must be newline terminated"
        );
    }

    #[test]
    fn a_one_dimensional_shape_keeps_its_trailing_comma() {
        // Without it numpy reads `(7)` as an integer, not a shape.
        let t = Tensor::new("a", vec![7], Dtype::F64, vec![0.0; 7]).unwrap();
        let (header, _) = parse_npy(&t.to_npy());
        assert!(header.contains("'shape': (7,)"), "{header}");
    }

    #[test]
    fn the_body_is_the_values_little_endian() {
        let t = Tensor::new("a", vec![2], Dtype::F64, vec![1.0, -2.5]).unwrap();
        let bytes = t.to_npy();
        let (_, body) = parse_npy(&bytes);
        assert_eq!(bytes.len() - body, 16);
        let first = f64::from_le_bytes(bytes[body..body + 8].try_into().unwrap());
        let second = f64::from_le_bytes(bytes[body + 8..body + 16].try_into().unwrap());
        assert_eq!(first, 1.0);
        assert_eq!(second, -2.5);
    }

    #[test]
    fn f32_narrows_and_halves_the_size() {
        let t = Tensor::new("a", vec![2], Dtype::F32, vec![1.0, -2.5]).unwrap();
        let bytes = t.to_npy();
        let (_, body) = parse_npy(&bytes);
        assert_eq!(bytes.len() - body, 8);
        let first = f32::from_le_bytes(bytes[body..body + 4].try_into().unwrap());
        assert_eq!(first, 1.0_f32);
    }

    #[test]
    fn a_shape_that_disagrees_with_its_buffer_is_refused() {
        let err = Tensor::new("a", vec![4, 3], Dtype::F32, vec![0.0; 11]).unwrap_err();
        let text = format!("{err}");
        assert!(text.contains("claims shape"), "{text}");
        assert!(text.contains("holds 11"), "{text}");
    }

    #[test]
    fn an_empty_shape_is_refused() {
        let err = Tensor::new("a", vec![], Dtype::F32, vec![]).unwrap_err();
        assert!(format!("{err}").contains("no shape"));
    }

    #[test]
    fn points_come_out_as_n_by_three() {
        let samples = sample_surface(&cube(), 50, 1).unwrap();
        let n = Normalization::fit(&cube(), Canonical::UnitCube).unwrap();
        let encoding = encode_samples(&samples, &n, Dtype::F32).unwrap();

        assert_eq!(encoding.tensors.len(), 2);
        assert_eq!(encoding.tensors[0].shape, vec![50, 3]);
        assert_eq!(encoding.tensors[1].shape, vec![50, 3]);
        assert_eq!(encoding.manifest.seed, Some(1));
        assert_eq!(encoding.manifest.total_bytes(), 50 * 3 * 4 * 2);
    }

    #[test]
    fn encoded_points_are_canonical_not_world() {
        let mesh = primitives::box_mesh::<f64>(Vec3::splat(1000.0));
        let samples = sample_surface(&mesh, 200, 2).unwrap();
        let n = Normalization::fit(&mesh, Canonical::UnitCube).unwrap();
        let encoding = encode_samples(&samples, &n, Dtype::F64).unwrap();

        for v in &encoding.tensors[0].data {
            assert!(v.abs() <= 1.0 + 1e-9, "{v} is outside the canonical cube");
        }
    }

    #[test]
    fn a_grid_encoding_carries_its_layout_in_the_manifest() {
        let mesh = cube();
        let n = Normalization::fit(&mesh, Canonical::UnitCube).unwrap();
        let f = SignedDistance::build(&mesh).unwrap();
        let g = sdf_grid(&mesh, GridSpec::new(8), &n, &f).unwrap();

        let encoding = encode_grid(&g, Dtype::F32).unwrap();
        assert_eq!(encoding.tensors[0].shape, vec![8, 8, 8]);
        assert!(
            encoding
                .manifest
                .notes
                .iter()
                .any(|note| note.contains("x varies fastest")),
            "the layout must be stated where a consumer will read it"
        );
    }

    #[test]
    fn the_manifest_round_trips_through_json() {
        let mesh = cube();
        let n = Normalization::fit(&mesh, Canonical::UnitSphere).unwrap();
        let samples = sample_surface(&mesh, 10, 5).unwrap();
        let encoding = encode_samples(&samples, &n, Dtype::F32).unwrap();

        let json = serde_json::to_string(&encoding.manifest).unwrap();
        let back: Manifest = serde_json::from_str(&json).unwrap();

        assert_eq!(back.encoding, "surface_samples");
        assert_eq!(back.seed, Some(5));
        assert_eq!(back.normalization, n);
        assert_eq!(back.arrays.len(), 2);
    }

    #[test]
    fn writing_an_encoding_puts_everything_where_the_manifest_says() {
        let mesh = cube();
        let n = Normalization::fit(&mesh, Canonical::UnitCube).unwrap();
        let samples = sample_surface(&mesh, 32, 3).unwrap();
        let encoding = encode_samples(&samples, &n, Dtype::F32).unwrap();

        let dir = std::env::temp_dir().join(format!(
            "igc-encode-test-{}-{}",
            std::process::id(),
            line!()
        ));
        let _ = fs::remove_dir_all(&dir);

        let written = encoding.write_to(&dir).unwrap();
        assert_eq!(written.len(), 3);

        // Every path the manifest advertises must exist and be the right size.
        for entry in &encoding.manifest.arrays {
            let path = dir.join(&entry.path);
            assert!(path.exists(), "{path:?} was promised and not written");
            let size = fs::metadata(&path).unwrap().len() as usize;
            assert!(size > entry.bytes, "the file must hold a header as well");
            assert_eq!(size % 64, entry.bytes % 64, "misaligned body");
        }

        let manifest_json = fs::read_to_string(dir.join("manifest.json")).unwrap();
        let back: Manifest = serde_json::from_str(&manifest_json).unwrap();
        assert_eq!(back.arrays.len(), 2);

        fs::remove_dir_all(&dir).unwrap();
    }
}
