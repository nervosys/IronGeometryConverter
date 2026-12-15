//! Units and coordinate conventions — the part of interchange that silently
//! ruins models.
//!
//! ## The actual problem with 3D interchange
//!
//! Very little is lost translating triangles between formats. What is lost is
//! *context*: how long a unit is, which way is up, and whether the coordinate
//! system is right- or left-handed. Every program in this engine's target list
//! answers those three questions differently, and most file formats record at
//! most one of the answers.
//!
//! The consequences are familiar to anyone who has moved a model between tools:
//! a part arrives a thousand times too large, or lying on its side, or mirrored
//! so that every face points inward and it renders black and reports negative
//! volume. None of these is a geometry bug. All three are conversions that were
//! never applied, or applied twice.
//!
//! IronGeometryConverter therefore refuses to treat a coordinate frame as metadata. A
//! [`CoordinateFrame`] is part of every document, conversions between frames are
//! computed rather than hand-written per format pair, and the resulting matrix
//! reports whether it flips orientation so importers know to reverse winding.
//!
//! ## How a frame is described
//!
//! Not as "Y-up" or "Z-up", which is only one third of the answer, but by
//! stating where each of the three *semantic* directions — right, up, forward —
//! points in that program's own numeric axes. Handedness then follows from the
//! triple rather than being a separate flag that can contradict it.

use crate::matrix::{Mat3, Mat4};
use crate::vector::Vec3;
use igc_autodiff::Scalar;
use serde::{Deserialize, Serialize};

/// A length unit, as a factor relative to the metre.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LengthUnit {
    Kilometre,
    Metre,
    Centimetre,
    Millimetre,
    Micrometre,
    Nanometre,
    Inch,
    Foot,
    Yard,
    Mile,
    /// A thousandth of an inch. The working unit of PCB fabrication.
    Mil,
    /// No declared unit.
    ///
    /// STL and raw point clouds are the common cases. Distinct from
    /// [`LengthUnit::Metre`] on purpose: "unknown" must not be silently
    /// converted, because scaling an unknown by 1000 is how a 40 mm bracket
    /// becomes a 40 m one.
    Unitless,
}

impl LengthUnit {
    /// Metres per unit. `Unitless` reports 1.0 so arithmetic works, but see
    /// [`LengthUnit::is_known`] before relying on a conversion.
    pub fn to_metres(self) -> f64 {
        match self {
            Self::Kilometre => 1e3,
            Self::Metre | Self::Unitless => 1.0,
            Self::Centimetre => 1e-2,
            Self::Millimetre => 1e-3,
            Self::Micrometre => 1e-6,
            Self::Nanometre => 1e-9,
            Self::Inch => 0.0254,
            Self::Foot => 0.3048,
            Self::Yard => 0.9144,
            Self::Mile => 1609.344,
            Self::Mil => 2.54e-5,
        }
    }

    pub fn is_known(self) -> bool {
        !matches!(self, Self::Unitless)
    }

    /// Factor to multiply coordinates by when moving from `self` to `target`.
    ///
    /// Returns 1.0 if either side is unitless: a conversion cannot be computed,
    /// and guessing is worse than leaving the numbers alone.
    pub fn factor_to(self, target: Self) -> f64 {
        if !self.is_known() || !target.is_known() {
            return 1.0;
        }
        self.to_metres() / target.to_metres()
    }

    /// The name used by STEP, IFC and most CAD metadata.
    pub fn name(self) -> &'static str {
        match self {
            Self::Kilometre => "kilometre",
            Self::Metre => "metre",
            Self::Centimetre => "centimetre",
            Self::Millimetre => "millimetre",
            Self::Micrometre => "micrometre",
            Self::Nanometre => "nanometre",
            Self::Inch => "inch",
            Self::Foot => "foot",
            Self::Yard => "yard",
            Self::Mile => "mile",
            Self::Mil => "mil",
            Self::Unitless => "unitless",
        }
    }

    pub fn from_name(s: &str) -> Option<Self> {
        let s = s.trim().to_ascii_lowercase();
        Some(match s.as_str() {
            "km" | "kilometre" | "kilometer" => Self::Kilometre,
            "m" | "metre" | "meter" => Self::Metre,
            "cm" | "centimetre" | "centimeter" => Self::Centimetre,
            "mm" | "millimetre" | "millimeter" => Self::Millimetre,
            "um" | "µm" | "micrometre" | "micrometer" | "micron" => Self::Micrometre,
            "nm" | "nanometre" | "nanometer" => Self::Nanometre,
            "in" | "inch" | "inches" => Self::Inch,
            "ft" | "foot" | "feet" => Self::Foot,
            "yd" | "yard" => Self::Yard,
            "mi" | "mile" => Self::Mile,
            "mil" | "thou" => Self::Mil,
            "unitless" | "none" | "" => Self::Unitless,
            _ => return None,
        })
    }
}

/// One of the six signed coordinate axes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Axis {
    XPos,
    XNeg,
    YPos,
    YNeg,
    ZPos,
    ZNeg,
}

impl Axis {
    pub fn to_vec3<S: Scalar>(self) -> Vec3<S> {
        let (i, sign) = match self {
            Self::XPos => (0, 1.0),
            Self::XNeg => (0, -1.0),
            Self::YPos => (1, 1.0),
            Self::YNeg => (1, -1.0),
            Self::ZPos => (2, 1.0),
            Self::ZNeg => (2, -1.0),
        };
        let mut v = Vec3::zero();
        v.c[i] = S::from_f64(sign);
        v
    }

    /// The axis index, ignoring sign.
    pub fn index(self) -> usize {
        match self {
            Self::XPos | Self::XNeg => 0,
            Self::YPos | Self::YNeg => 1,
            Self::ZPos | Self::ZNeg => 2,
        }
    }

    pub fn opposite(self) -> Self {
        match self {
            Self::XPos => Self::XNeg,
            Self::XNeg => Self::XPos,
            Self::YPos => Self::YNeg,
            Self::YNeg => Self::YPos,
            Self::ZPos => Self::ZNeg,
            Self::ZNeg => Self::ZPos,
        }
    }
}

/// Which way the coordinate triple turns.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Handedness {
    /// `right × up = -forward` — OpenGL, glTF, USD, Blender, most CAD.
    Right,
    /// `right × up = forward` — Direct3D, Unity, Unreal.
    Left,
}

/// A complete spatial convention: three semantic directions plus a unit.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct CoordinateFrame {
    /// Where the viewer's right hand points, in this frame's numeric axes.
    pub right: Axis,
    /// Where up points.
    pub up: Axis,
    /// Where "forward" points — the direction a front view looks along.
    ///
    /// Defined so that `right`, `up` and *back* (`-forward`) form a
    /// right-handed triple in a right-handed frame, and a left-handed one in a
    /// left-handed frame. That makes handedness derivable from the triple
    /// rather than a fourth field that can contradict the other three.
    ///
    /// It is worth being explicit that this is not always the direction a
    /// *model* faces: Blender's front view looks along `+Y` even though rigged
    /// characters are conventionally authored facing `-Y`. The frame records the
    /// view convention, because that is what determines the conversion matrix;
    /// which way a particular asset was modelled is a property of the asset.
    pub forward: Axis,
    pub unit: LengthUnit,
}

impl Default for CoordinateFrame {
    fn default() -> Self {
        Self::GLTF
    }
}

impl CoordinateFrame {
    /// glTF, USD (Y-up stages), Maya, OpenGL. Y-up, right-handed, metres.
    pub const GLTF: Self = Self {
        right: Axis::XPos,
        up: Axis::YPos,
        forward: Axis::ZNeg,
        unit: LengthUnit::Metre,
    };

    /// Blender. Z-up, right-handed, metres; the front view looks along +Y.
    pub const BLENDER: Self = Self {
        right: Axis::XPos,
        up: Axis::ZPos,
        forward: Axis::YPos,
        unit: LengthUnit::Metre,
    };

    /// Unreal Engine. Z-up, left-handed, centimetres; actors face +X.
    pub const UNREAL: Self = Self {
        right: Axis::YPos,
        up: Axis::ZPos,
        forward: Axis::XPos,
        unit: LengthUnit::Centimetre,
    };

    /// Unity. Y-up, left-handed, metres.
    pub const UNITY: Self = Self {
        right: Axis::XPos,
        up: Axis::YPos,
        forward: Axis::ZPos,
        unit: LengthUnit::Metre,
    };

    /// Isaac Sim and USD physics stages. Z-up, right-handed, metres.
    pub const ISAAC_SIM: Self = Self {
        right: Axis::XPos,
        up: Axis::ZPos,
        forward: Axis::YPos,
        unit: LengthUnit::Metre,
    };

    /// Mechanical CAD — FreeCAD, SolidWorks, AutoCAD, STEP. Z-up,
    /// right-handed, millimetres.
    pub const CAD_MM: Self = Self {
        right: Axis::XPos,
        up: Axis::ZPos,
        forward: Axis::YPos,
        unit: LengthUnit::Millimetre,
    };

    /// STL and other formats that declare nothing. Z-up, right-handed, and
    /// explicitly unitless so no scale conversion is applied.
    pub const UNITLESS_Z_UP: Self = Self {
        right: Axis::XPos,
        up: Axis::ZPos,
        forward: Axis::YPos,
        unit: LengthUnit::Unitless,
    };

    /// The same frame with a different unit.
    pub const fn with_unit(mut self, unit: LengthUnit) -> Self {
        self.unit = unit;
        self
    }

    /// The semantic basis: columns are right, up and forward expressed in this
    /// frame's numeric coordinates.
    fn basis<S: Scalar>(&self) -> Mat3<S> {
        Mat3::from_columns(
            self.right.to_vec3(),
            self.up.to_vec3(),
            self.forward.to_vec3(),
        )
    }

    /// Whether the three named axes are mutually perpendicular.
    ///
    /// A frame that names the same axis twice — easy to do when transcribing a
    /// convention from documentation — would otherwise produce a singular
    /// conversion matrix that collapses the model into a plane.
    pub fn is_valid(&self) -> bool {
        let idx = [self.right.index(), self.up.index(), self.forward.index()];
        idx[0] != idx[1] && idx[1] != idx[2] && idx[0] != idx[2]
    }

    pub fn handedness(&self) -> Handedness {
        // det[right | up | forward] is +1 exactly when right × up = forward.
        if self.basis::<f64>().determinant() > 0.0 {
            Handedness::Left
        } else {
            Handedness::Right
        }
    }

    /// The matrix taking coordinates in `self` to coordinates in `target`.
    ///
    /// Composed as `B_target * B_self^T * scale`: express the vector in semantic
    /// (right, up, forward) terms, then re-express it in the target's numeric
    /// axes. Because both bases are orthonormal, the inverse is a transpose, so
    /// the result is exact — entries are only `0`, `±1` and the unit factor,
    /// with no accumulated rounding.
    ///
    /// The returned matrix reports [`Mat4::flips_orientation`] when the two
    /// frames differ in handedness, which is the signal importers use to reverse
    /// triangle winding.
    pub fn conversion_to<S: Scalar>(&self, target: &Self) -> Mat4<S> {
        let rotation = target.basis::<S>() * self.basis::<S>().transpose();
        let k = S::from_f64(self.unit.factor_to(target.unit));
        let scaled = Mat3::from_columns(rotation.c[0] * k, rotation.c[1] * k, rotation.c[2] * k);
        Mat4::from_linear_translation(scaled, Vec3::zero())
    }

    /// Whether converting between these frames reverses triangle winding.
    pub fn flips_winding(&self, target: &Self) -> bool {
        self.handedness() != target.handedness()
    }
}

/// Angle units, for formats that record rotations in degrees.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AngleUnit {
    Radian,
    Degree,
}

impl AngleUnit {
    pub fn to_radians(self, v: f64) -> f64 {
        match self {
            Self::Radian => v,
            Self::Degree => v.to_radians(),
        }
    }

    pub fn from_radians(self, v: f64) -> f64 {
        match self {
            Self::Radian => v,
            Self::Degree => v.to_degrees(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn approx(a: Vec3<f64>, b: Vec3<f64>) {
        assert!((a - b).length() < 1e-12, "{a:?} != {b:?}");
    }

    #[test]
    fn presets_name_three_perpendicular_axes() {
        for f in [
            CoordinateFrame::GLTF,
            CoordinateFrame::BLENDER,
            CoordinateFrame::UNREAL,
            CoordinateFrame::UNITY,
            CoordinateFrame::ISAAC_SIM,
            CoordinateFrame::CAD_MM,
            CoordinateFrame::UNITLESS_Z_UP,
        ] {
            assert!(f.is_valid(), "{f:?}");
        }
    }

    #[test]
    fn handedness_is_derived_not_declared() {
        assert_eq!(CoordinateFrame::GLTF.handedness(), Handedness::Right);
        assert_eq!(CoordinateFrame::BLENDER.handedness(), Handedness::Right);
        assert_eq!(CoordinateFrame::CAD_MM.handedness(), Handedness::Right);
        assert_eq!(CoordinateFrame::UNREAL.handedness(), Handedness::Left);
        assert_eq!(CoordinateFrame::UNITY.handedness(), Handedness::Left);
    }

    #[test]
    fn converting_a_frame_to_itself_is_the_identity() {
        for f in [CoordinateFrame::GLTF, CoordinateFrame::UNREAL] {
            let m = f.conversion_to::<f64>(&f);
            assert_eq!(m, Mat4::identity());
        }
    }

    #[test]
    fn gltf_to_blender_rotates_y_up_onto_z_up() {
        let m = CoordinateFrame::GLTF.conversion_to::<f64>(&CoordinateFrame::BLENDER);
        // What was up in glTF (+Y) must be up in Blender (+Z).
        approx(m.transform_vector(Vec3::unit_y()), Vec3::unit_z());
        // What was forward in glTF (-Z) must be forward in Blender (+Y).
        approx(m.transform_vector(-Vec3::unit_z()), Vec3::unit_y());
        assert!(!m.flips_orientation(), "both frames are right-handed");
    }

    #[test]
    fn blender_to_unreal_scales_to_centimetres_and_mirrors() {
        let m = CoordinateFrame::BLENDER.conversion_to::<f64>(&CoordinateFrame::UNREAL);
        // A metre of Blender "forward" (+Y) is 100 cm of Unreal "forward" (+X).
        approx(
            m.transform_vector(Vec3::unit_y()),
            Vec3::new(100.0, 0.0, 0.0),
        );
        // Up survives, scaled.
        approx(
            m.transform_vector(Vec3::unit_z()),
            Vec3::new(0.0, 0.0, 100.0),
        );

        assert!(m.flips_orientation(), "right-handed to left-handed mirrors");
        assert!(CoordinateFrame::BLENDER.flips_winding(&CoordinateFrame::UNREAL));
    }

    #[test]
    fn conversion_round_trips_exactly() {
        let pairs = [
            (CoordinateFrame::GLTF, CoordinateFrame::UNREAL),
            (CoordinateFrame::BLENDER, CoordinateFrame::CAD_MM),
            (CoordinateFrame::ISAAC_SIM, CoordinateFrame::UNITY),
        ];
        for (a, b) in pairs {
            let there = a.conversion_to::<f64>(&b);
            let back = b.conversion_to::<f64>(&a);
            let p = Vec3::new(1.5, -2.25, 3.75);
            // Exact, not approximate: the entries are 0, +/-1 and a power of ten.
            assert_eq!(
                back.transform_point(there.transform_point(p)),
                p,
                "{a:?} <-> {b:?}"
            );
        }
    }

    #[test]
    fn an_unknown_unit_is_never_rescaled() {
        let stl = CoordinateFrame::UNITLESS_Z_UP;
        let m = stl.conversion_to::<f64>(&CoordinateFrame::UNREAL);
        // Orientation still converts; magnitude is left exactly alone, because
        // there is no honest factor between "unknown" and centimetres.
        assert_eq!(m.transform_vector(Vec3::unit_z()).length(), 1.0);
    }

    #[test]
    fn unit_names_round_trip() {
        for u in [
            LengthUnit::Metre,
            LengthUnit::Millimetre,
            LengthUnit::Inch,
            LengthUnit::Mil,
            LengthUnit::Unitless,
        ] {
            assert_eq!(LengthUnit::from_name(u.name()), Some(u));
        }
        assert_eq!(LengthUnit::from_name("MM"), Some(LengthUnit::Millimetre));
        assert_eq!(LengthUnit::from_name("furlong"), None);
    }

    #[test]
    fn inch_to_millimetre_is_exact_enough_for_cad() {
        assert!((LengthUnit::Inch.factor_to(LengthUnit::Millimetre) - 25.4).abs() < 1e-12);
    }
}
