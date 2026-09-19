#![warn(clippy::all)]
#![warn(clippy::pedantic)]
#![warn(missing_docs)]
#![warn(clippy::missing_docs_in_private_items)]

//! Tools for building and analysing simple pin-jointed truss structures.

mod components;
mod errors;
mod geometry;
mod optimize;
mod truss;

pub use components::{
    material_library, Axis, BucklingAxis, BucklingMode, BucklingSettings, Material, Section,
};
pub use optimize::{DesignEvaluation, Goals, MemberOptimization, OptimizationProblem};

pub use errors::{AnalysisError, DesignError, MemberPropertyError, ModelIoError, TrussEditError};
pub use geometry::{displacement, force, point, Displacement, Force, Point};
pub use truss::SvgOptions;
pub use truss::Truss;
