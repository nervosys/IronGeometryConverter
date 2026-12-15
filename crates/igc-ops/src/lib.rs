// Every unsafe block in IronGeometryConverter lives in `igc-ffi`, where the C ABI
// requires it. This makes that confinement a compiler guarantee rather than an
// observation that holds until someone adds a block here.
#![forbid(unsafe_code)]

pub mod decimate;
pub mod distance;
pub mod measure;
pub mod optimize;
pub mod quality;
pub mod repair;
pub mod smooth;
pub mod subdivide;

pub use decimate::{DecimationReport, cluster_decimate, lod_pyramid, quadric_decimate};
pub use distance::{Bvh, chamfer_distance, distances_to_cloud, hausdorff_one_sided};
pub use measure::{MassProperties, PrincipalAxes, mass_properties, principal_axes};
pub use optimize::{
    AdamSettings, Constraints, Objective, OptimizeReport, minimize, minimize_objective,
};
pub use quality::{
    Defect, QualityReport, TriangleQuality, improve_quality, quality_energy, quality_report,
    triangle_quality,
};
pub use repair::{RepairReport, repair};
pub use smooth::{Weighting, laplacian, taubin};
pub use subdivide::{loop_subdivide, loop_subdivide_n};
