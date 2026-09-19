//! Solver-independent shape and sizing optimization.

use crate::{DesignError, Section, Truss};
use petgraph::graph::{EdgeIndex, NodeIndex};

/// Design requirements in SI units. Buckling checks both transverse modes independently.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Goals {
    /// Required safety against Euler buckling in each direction.
    pub minimum_fos_buckling: f64,
    /// Required safety against yielding.
    pub minimum_fos_yielding: f64,
    /// Maximum mass in kg; infinity disables the constraint.
    pub maximum_mass: f64,
    /// Maximum displacement magnitude in m; infinity disables the constraint.
    pub maximum_deflection: f64,
}

impl Default for Goals {
    fn default() -> Self {
        Self {
            minimum_fos_buckling: 1.0,
            minimum_fos_yielding: 1.0,
            maximum_mass: f64::INFINITY,
            maximum_deflection: f64::INFINITY,
        }
    }
}

impl Goals {
    /// Validate positive safety factors and limits (infinite upper limits are allowed).
    /// # Errors
    /// Rejects invalid requirements.
    pub fn validate(&self) -> Result<(), DesignError> {
        crate::components::positive("minimum buckling FOS", self.minimum_fos_buckling)?;
        crate::components::positive("minimum yielding FOS", self.minimum_fos_yielding)?;
        for value in [self.maximum_mass, self.maximum_deflection] {
            if value.is_nan() || value <= 0.0 {
                return Err(DesignError(
                    "maximum mass/deflection must be positive".into(),
                ));
            }
        }
        Ok(())
    }

    /// Evaluate a fully analyzed design. Residuals <= 0 satisfy the requirements.
    /// Residual order is two buckling directions then yielding for each member,
    /// followed by deflection and mass. Disabled upper bounds give -1.
    /// # Errors
    /// Requires current analysis and material/section data on every member.
    pub fn evaluate(&self, truss: &Truss) -> Result<DesignEvaluation, DesignError> {
        self.validate()?;
        let missing = || {
            DesignError(
                "design evaluation requires current analysis and complete material/section data"
                    .into(),
            )
        };
        let mass = truss.mass().ok_or_else(missing)?;
        let deflection = truss.deflection().ok_or_else(missing)?;
        let mut constraints = Vec::new();
        let mut fos_buckling = f64::INFINITY;
        for id in truss.members() {
            let modes = truss.member_buckling_modes(id).ok_or_else(missing)?;
            for mode in modes {
                fos_buckling = fos_buckling.min(mode.factor_of_safety);
                constraints.push(self.minimum_fos_buckling / mode.factor_of_safety - 1.0);
            }
            constraints.push(
                self.minimum_fos_yielding
                    / truss.member_factor_of_safety(id).ok_or_else(missing)?
                    - 1.0,
            );
        }
        constraints.push(deflection / self.maximum_deflection - 1.0);
        constraints.push(mass / self.maximum_mass - 1.0);
        if constraints.iter().any(|v| v.is_nan()) {
            return Err(DesignError("invalid constraint arithmetic".into()));
        }
        Ok(DesignEvaluation {
            mass,
            deflection,
            fos_buckling,
            fos_yielding: truss.fos_yielding().ok_or_else(missing)?,
            constraints,
        })
    }
}

/// Results and constraint residuals from one design evaluation.
#[derive(Clone, Debug)]
pub struct DesignEvaluation {
    /// Mass objective in kg.
    pub mass: f64,
    /// Maximum displacement magnitude in m.
    pub deflection: f64,
    /// Minimum physical safety over both transverse directions of every member.
    pub fos_buckling: f64,
    /// Minimum yield safety.
    pub fos_yielding: f64,
    /// Dimensionless constraint residuals; feasible when every value is <= 0.
    pub constraints: Vec<f64>,
}

impl DesignEvaluation {
    /// Whether all design requirements are satisfied.
    #[must_use]
    pub fn is_feasible(&self) -> bool {
        self.constraints.iter().all(|v| *v <= 0.0)
    }
}

/// Cross-section variables exposed to a numerical optimizer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MemberOptimization {
    /// Freeze member sections.
    None,
    /// One primary dimension per member, preserving all dimension ratios.
    Scaled,
    /// All section dimensions in `TrussMe` order: r,t; r; w,h; or w,h,t.
    Full,
}

/// Immutable problem definition; every candidate is generated from an owned snapshot.
#[derive(Clone, Debug)]
pub struct OptimizationProblem {
    /// Original model, including gravity and directional buckling settings.
    template: Truss,
    /// Design requirements.
    goals: Goals,
    /// Free unloaded coordinate variables, in joint/axis order.
    joint_variables: Vec<(NodeIndex, usize)>,
    /// Members and their template sections, in member order.
    section_variables: Vec<(EdgeIndex, Section)>,
    /// Section parameterization.
    mode: MemberOptimization,
    /// Initial variable vector.
    initial: Vec<f64>,
}

impl OptimizationProblem {
    /// Build optimization helpers. Only unloaded free joints move; planar restraint
    /// directions and supported/loaded joints remain fixed. Section dimensions follow
    /// joint coordinates. Self-weight is recalculated for every candidate.
    /// # Errors
    /// Rejects incomplete material/section data and custom sections when sizing is enabled.
    /// # Panics
    /// Panics only if internal template indices violate the owned-graph invariant.
    pub fn new(
        truss: &Truss,
        goals: Goals,
        optimize_joints: bool,
        mode: MemberOptimization,
    ) -> Result<Self, DesignError> {
        goals.validate()?;
        if truss.mass().is_none() {
            return Err(DesignError(
                "optimization requires complete material/section data".into(),
            ));
        }
        let planar = truss.planar_axis();
        let mut joint_variables = Vec::new();
        let mut initial = Vec::new();
        if optimize_joints {
            for id in truss.joints() {
                let support = truss.joint_support(id).expect("valid joint");
                let load = truss.joint_load(id).expect("valid joint").to_vector();
                let only_planar_support =
                    (0..3).all(|axis| support[axis] == planar.is_some_and(|a| a.index() == axis));
                if only_planar_support && load.iter().all(|v| *v == 0.0) {
                    let coordinates = truss.joint_position(id).expect("valid joint").to_vector();
                    for axis in 0..3 {
                        if !support[axis] {
                            joint_variables.push((id, axis));
                            initial.push(coordinates[axis]);
                        }
                    }
                }
            }
        }
        let mut section_variables = Vec::new();
        if mode != MemberOptimization::None {
            for id in truss.members() {
                let section = truss
                    .member_section(id)
                    .ok_or_else(|| DesignError("missing section".into()))?;
                section.validate()?;
                if matches!(section, Section::Custom { .. }) {
                    return Err(DesignError(
                        "custom sections require caller-defined sizing variables".into(),
                    ));
                }
                let p = section.parameters();
                if mode == MemberOptimization::Scaled {
                    initial.push(p[0]);
                } else {
                    initial.extend(p);
                }
                section_variables.push((id, section.clone()));
            }
        }
        Ok(Self {
            template: truss.clone(),
            goals,
            joint_variables,
            section_variables,
            mode,
            initial,
        })
    }

    /// Initial vector; scale mode uses radius/width, not a unit multiplier.
    #[must_use]
    pub fn initial_vector(&self) -> &[f64] {
        &self.initial
    }

    /// Box bounds. Coordinate bounds are infinite; dimension bounds start at zero.
    /// Dimensions must be strictly positive, with valid wall geometry; `generate` rejects
    /// zero and invalid coupled dimensions so a solver must handle invalid candidates.
    #[must_use]
    pub fn bounds(&self) -> Vec<(f64, f64)> {
        (0..self.initial.len())
            .map(|i| {
                (
                    if i < self.joint_variables.len() {
                        f64::NEG_INFINITY
                    } else {
                        0.0
                    },
                    f64::INFINITY,
                )
            })
            .collect()
    }

    /// Generate a candidate, preserving topology, supports, external loads and material data.
    /// # Errors
    /// Rejects wrong-length/non-finite vectors, invalid sections and invalid orientations.
    /// # Panics
    /// Panics only if internal template indices violate the owned-graph invariant.
    pub fn generate(&self, x: &[f64]) -> Result<Truss, DesignError> {
        if x.len() != self.initial.len() || !x.iter().all(|v| v.is_finite()) {
            return Err(DesignError(
                "invalid design vector length or non-finite values".into(),
            ));
        }
        let mut truss = self.template.clone();
        let mut cursor = 0;
        for &(id, axis) in &self.joint_variables {
            let mut position = truss.joint_position(id).expect("valid joint").to_vector();
            position[axis] = x[cursor];
            cursor += 1;
            truss
                .move_joint(id, position.into())
                .map_err(|e| DesignError(e.to_string()))?;
        }
        for (id, section) in &self.section_variables {
            let mut parameters = section.parameters();
            if self.mode == MemberOptimization::Scaled {
                let scale = x[cursor] / parameters[0];
                for value in &mut parameters {
                    *value *= scale;
                }
                cursor += 1;
            } else {
                let count = parameters.len();
                parameters.copy_from_slice(&x[cursor..cursor + count]);
                cursor += count;
            }
            let material = truss
                .member_material(*id)
                .expect("validated material")
                .clone();
            truss
                .set_member_design(*id, material, section.with_parameters(&parameters))
                .map_err(|e| DesignError(e.to_string()))?;
        }
        // Validate orientation after joint moves, even when section sizes are frozen.
        let members: Vec<_> = truss.members().collect();
        for id in members {
            let settings = truss.member_buckling_settings(id).expect("valid member");
            truss
                .set_member_buckling(id, settings)
                .map_err(|e| DesignError(e.to_string()))?;
        }
        Ok(truss)
    }

    /// Mass objective without requiring a stiffness solve.
    /// # Errors
    /// Returns candidate validation errors or missing mass data.
    pub fn objective(&self, x: &[f64]) -> Result<f64, DesignError> {
        self.generate(x)?
            .mass()
            .ok_or_else(|| DesignError("mass unavailable".into()))
    }

    /// Analyze a candidate and evaluate every directional buckling/design constraint.
    /// # Errors
    /// Returns generation, singular-structure, or design-evaluation errors.
    pub fn evaluate(&self, x: &[f64]) -> Result<DesignEvaluation, DesignError> {
        let mut truss = self.generate(x)?;
        truss.evaluate().map_err(|e| DesignError(e.to_string()))?;
        self.goals.evaluate(&truss)
    }
}
