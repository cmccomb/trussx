//! Materials and section geometry in SI units.

use crate::DesignError;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

/// Cartesian direction.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Axis {
    /// Global X.
    X,
    /// Global Y.
    Y,
    /// Global Z.
    Z,
}

impl Axis {
    /// Zero-based coordinate index.
    #[must_use]
    pub const fn index(self) -> usize {
        match self {
            Self::X => 0,
            Self::Y => 1,
            Self::Z => 2,
        }
    }
}

/// Principal bending inertia used in Euler buckling.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum BucklingAxis {
    /// The lower directional critical load; default for a pin-jointed member.
    #[default]
    Weak,
    /// The higher directional critical load; reproduces `TrussMe` with equal effective lengths.
    Strong,
}

/// Directional Euler-buckling assumptions for one member.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct BucklingSettings {
    /// Reference for the first transverse deflection direction, projected perpendicular
    /// to the member. It corresponds to section height (I = w h³/12 for a rectangle).
    /// None chooses the least-aligned global axis deterministically.
    pub transverse_reference: Option<[f64; 3]>,
    /// Effective length factors K for the two transverse deflection directions.
    /// Each critical load uses `L_eff` = K L. Defaults to pin-ended K=1 in both directions.
    /// Directional bracing/end conditions must be justified by the caller.
    pub effective_length_factors: [f64; 2],
}

impl Default for BucklingSettings {
    fn default() -> Self {
        Self {
            transverse_reference: None,
            effective_length_factors: [1.0; 2],
        }
    }
}

impl BucklingSettings {
    /// Check finite orientation and positive finite effective length factors.
    /// # Errors
    /// Rejects zero orientation references and invalid K values.
    pub fn validate(&self) -> Result<(), DesignError> {
        for k in self.effective_length_factors {
            positive("effective length factor", k)?;
        }
        if let Some(reference) = self.transverse_reference {
            if !reference.iter().all(|v| v.is_finite()) || reference.iter().all(|v| *v == 0.0) {
                return Err(DesignError(
                    "buckling reference must be finite and nonzero".into(),
                ));
            }
        }
        Ok(())
    }
}

/// One transverse Euler-buckling mode for a member.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BucklingMode {
    /// Unit deflection direction in global coordinates; its sign is arbitrary.
    pub direction: [f64; 3],
    /// Bending inertia associated with this deflection direction in m⁴.
    pub moment_of_inertia: f64,
    /// Effective buckling length K L in m.
    pub effective_length: f64,
    /// Euler critical compressive load in N.
    pub critical_load: f64,
    /// Critical load divided by compressive demand; infinity in tension/zero demand.
    pub factor_of_safety: f64,
}

/// Homogeneous material properties, with provenance. Values are checked on assignment.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Material {
    /// Unique material name within an exchange file.
    pub name: String,
    /// Mass density in kg/m³.
    pub density: f64,
    /// Young's modulus in Pa.
    pub elastic_modulus: f64,
    /// Yield strength in Pa.
    pub yield_strength: f64,
    /// Source URL or other provenance reference.
    pub source: String,
}

impl Material {
    /// Check positive finite properties and nonempty identity/provenance.
    /// # Errors
    /// Returns an error for invalid properties or missing provenance.
    pub fn validate(&self) -> Result<(), DesignError> {
        if self.name.trim().is_empty() || self.source.trim().is_empty() {
            return Err(DesignError("material name and source are required".into()));
        }
        for (name, value) in [
            ("density", self.density),
            ("elastic modulus", self.elastic_modulus),
            ("yield strength", self.yield_strength),
        ] {
            positive(name, value)?;
        }
        Ok(())
    }
}

/// Built-in sections use the same names and dimensions as `TrussMe`.
/// `Square` is a solid rectangle; `Custom` supplies area and principal inertias directly.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(
    tag = "name",
    content = "parameters",
    rename_all = "lowercase",
    deny_unknown_fields
)]
pub enum Section {
    /// Circular tube.
    Pipe {
        /// Outer radius in m.
        r: f64,
        /// Wall thickness in m, at most r.
        t: f64,
    },
    /// Solid circular bar.
    Bar {
        /// Radius in m.
        r: f64,
    },
    /// Solid rectangular bar.
    Square {
        /// Width in m.
        w: f64,
        /// Height in m.
        h: f64,
    },
    /// Rectangular hollow section.
    Box {
        /// Outer width in m.
        w: f64,
        /// Outer height in m.
        h: f64,
        /// Wall thickness in m, at most half the smaller dimension.
        t: f64,
    },
    /// Section defined by computed properties; not supported by `TrussMe` file readers.
    Custom {
        /// Area in m².
        area: f64,
        /// First principal bending inertia in m⁴.
        i1: f64,
        /// Second principal bending inertia in m⁴.
        i2: f64,
    },
}

impl Default for Section {
    fn default() -> Self {
        Self::Pipe { r: 0.02, t: 0.002 }
    }
}

impl Section {
    /// Validate dimensions and the resulting area/inertias.
    /// # Errors
    /// Rejects non-finite or nonpositive values and overlapping walls.
    pub fn validate(&self) -> Result<(), DesignError> {
        for value in self.parameters() {
            positive("section dimension/property", value)?;
        }
        match *self {
            Self::Pipe { r, t } if t > r => {
                return Err(DesignError("pipe thickness exceeds radius".into()))
            }
            Self::Box { w, h, t } if 2.0 * t > w.min(h) => {
                return Err(DesignError(
                    "box thickness exceeds half its smaller dimension".into(),
                ))
            }
            _ => (),
        }
        positive("section area", self.area())?;
        let (i1, i2) = self.principal_inertias();
        positive("section inertia", i1)?;
        positive("section inertia", i2)
    }

    /// Section area in m².
    #[must_use]
    pub fn area(&self) -> f64 {
        match *self {
            Self::Pipe { r, t } => PI * t * (2.0 * r - t),
            Self::Bar { r } => PI * r * r,
            Self::Square { w, h } => w * h,
            Self::Box { w, h, t } => 2.0 * t * (w + h - 2.0 * t),
            Self::Custom { area, .. } => area,
        }
    }

    /// Principal bending inertias in m⁴ (not sorted).
    #[must_use]
    pub fn principal_inertias(&self) -> (f64, f64) {
        match *self {
            Self::Pipe { r, t } => {
                let inner = r - t;
                let i = PI / 4.0 * t * (r + inner) * (r * r + inner * inner);
                (i, i)
            }
            Self::Bar { r } => {
                let i = PI / 4.0 * r.powi(4);
                (i, i)
            }
            Self::Square { w, h } => (w * h.powi(3) / 12.0, h * w.powi(3) / 12.0),
            Self::Box { w, h, t } => (
                (w * h.powi(3) - (w - 2.0 * t) * (h - 2.0 * t).powi(3)) / 12.0,
                (h * w.powi(3) - (h - 2.0 * t) * (w - 2.0 * t).powi(3)) / 12.0,
            ),
            Self::Custom { i1, i2, .. } => (i1, i2),
        }
    }

    /// Inertia selected for Euler buckling in m⁴.
    #[must_use]
    pub fn moment_of_inertia(&self, axis: BucklingAxis) -> f64 {
        let (a, b) = self.principal_inertias();
        match axis {
            BucklingAxis::Weak => a.min(b),
            BucklingAxis::Strong => a.max(b),
        }
    }

    /// Parameters in `TrussMe` optimization order.
    pub(crate) fn parameters(&self) -> Vec<f64> {
        match *self {
            Self::Pipe { r, t } => vec![r, t],
            Self::Bar { r } => vec![r],
            Self::Square { w, h } => vec![w, h],
            Self::Box { w, h, t } => vec![w, h, t],
            Self::Custom { area, i1, i2 } => vec![area, i1, i2],
        }
    }

    /// Reconstruct a section with new dimensions in the same order.
    pub(crate) fn with_parameters(&self, p: &[f64]) -> Self {
        match self {
            Self::Pipe { .. } => Self::Pipe { r: p[0], t: p[1] },
            Self::Bar { .. } => Self::Bar { r: p[0] },
            Self::Square { .. } => Self::Square { w: p[0], h: p[1] },
            Self::Box { .. } => Self::Box {
                w: p[0],
                h: p[1],
                t: p[2],
            },
            Self::Custom { .. } => Self::Custom {
                area: p[0],
                i1: p[1],
                i2: p[2],
            },
        }
    }
}

/// Check a physical property is finite and strictly positive.
pub(crate) fn positive(name: &str, value: f64) -> Result<(), DesignError> {
    if value.is_finite() && value > 0.0 {
        Ok(())
    } else {
        Err(DesignError(format!(
            "{name} must be finite and positive (received {value})"
        )))
    }
}

/// Seven reference materials copied from `TrussMe`, retaining their source references.
/// These are nominal library values, not grade certifications.
#[must_use]
/// # Panics
/// Panics if the bundled, compile-time material data is malformed.
pub fn material_library() -> Vec<Material> {
    serde_json::from_str(include_str!("materials.json")).expect("bundled material library")
}
