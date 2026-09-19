//! Design-oriented construction and result queries.

use super::Truss;
use crate::{
    material_library, Axis, BucklingAxis, DesignError, Force, Material, Point, Section,
    TrussEditError,
};
use crate::{BucklingMode, BucklingSettings};
use nalgebra::Vector3;
use petgraph::graph::{EdgeIndex, NodeIndex};

impl Truss {
    /// Create an empty model with `TrussMe`'s gravity and strong-axis inertia convention.
    #[must_use]
    pub fn trussme_compatible() -> Self {
        Self {
            gravity: [0.0, -9.80665, 0.0],
            buckling_axis: BucklingAxis::Strong,
            ..Self::new()
        }
    }

    /// Configure gravity acceleration in m/s². Zero disables self-weight.
    /// # Errors
    /// Rejects non-finite accelerations.
    pub fn set_gravity(&mut self, gravity: [f64; 3]) -> Result<(), DesignError> {
        if !gravity.iter().all(|v| v.is_finite()) {
            return Err(DesignError("gravity must be finite".into()));
        }
        self.invalidate();
        self.gravity = gravity;
        Ok(())
    }

    /// Current gravity acceleration in m/s².
    #[must_use]
    pub const fn gravity(&self) -> [f64; 3] {
        self.gravity
    }

    /// Select the principal inertia convention used for Euler buckling.
    pub fn set_buckling_axis(&mut self, axis: BucklingAxis) {
        self.invalidate();
        self.buckling_axis = axis;
    }

    /// Current principal inertia convention.
    #[must_use]
    pub const fn buckling_axis(&self) -> BucklingAxis {
        self.buckling_axis
    }

    /// Add a joint restrained in every direction.
    pub fn add_pinned_joint(&mut self, position: Point) -> NodeIndex {
        self.add_supported_joint(position, [true; 3])
    }

    /// Add a joint restrained only along the given axis.
    pub fn add_roller_joint(&mut self, position: Point, axis: Axis) -> NodeIndex {
        let mut support = [false; 3];
        support[axis.index()] = true;
        self.add_supported_joint(position, support)
    }

    /// Add a joint free only along the given axis.
    pub fn add_slotted_joint(&mut self, position: Point, axis: Axis) -> NodeIndex {
        let mut support = [true; 3];
        support[axis.index()] = false;
        self.add_supported_joint(position, support)
    }

    /// Create a joint with its initial restraint state.
    fn add_supported_joint(&mut self, position: Point, support: [bool; 3]) -> NodeIndex {
        let id = self.add_joint(position);
        self.graph[id].support = support;
        id
    }

    /// Restrain every joint along an axis for a planar analysis.
    pub fn add_out_of_plane_support(&mut self, axis: Axis) {
        self.invalidate();
        for joint in self.graph.node_weights_mut() {
            joint.support[axis.index()] = true;
        }
    }

    /// The unique axis restrained at every joint, matching `TrussMe`'s support-based test.
    /// This does not establish geometric coplanarity.
    #[must_use]
    pub fn planar_axis(&self) -> Option<Axis> {
        if self.joint_count() == 0 {
            return None;
        }
        let axes: Vec<_> = [Axis::X, Axis::Y, Axis::Z]
            .into_iter()
            .filter(|axis| self.graph.node_weights().all(|j| j.support[axis.index()]))
            .collect();
        if axes.len() == 1 {
            Some(axes[0])
        } else {
            None
        }
    }

    /// Joint identifiers in storage order. Removal can renumber identifiers.
    pub fn joints(&self) -> impl Iterator<Item = NodeIndex> + '_ {
        self.graph.node_indices()
    }

    /// Member identifiers in storage order. Removal can renumber identifiers.
    pub fn members(&self) -> impl Iterator<Item = EdgeIndex> + '_ {
        self.graph.edge_indices()
    }

    /// Joint coordinates in m.
    #[must_use]
    pub fn joint_position(&self, joint: NodeIndex) -> Option<Point> {
        self.graph.node_weight(joint).map(|j| j.position)
    }

    /// Joint translation restraints.
    #[must_use]
    pub fn joint_support(&self, joint: NodeIndex) -> Option<[bool; 3]> {
        self.graph.node_weight(joint).map(|j| j.support)
    }

    /// Applied joint load, excluding self-weight, in N.
    #[must_use]
    pub fn joint_load(&self, joint: NodeIndex) -> Option<Force> {
        self.graph.node_weight(joint).map(|j| j.load)
    }

    /// Support reaction in N after a successful current analysis; zero in free directions.
    #[must_use]
    pub fn joint_reaction(&self, joint: NodeIndex) -> Option<Force> {
        if !self.analysis_valid {
            return None;
        }
        self.graph.node_weight(joint).map(|j| j.reaction)
    }

    /// Member endpoint identifiers.
    #[must_use]
    pub fn member_endpoints(&self, member: EdgeIndex) -> Option<(NodeIndex, NodeIndex)> {
        self.graph.edge_endpoints(member)
    }

    /// Checked construction of a fully specified member.
    /// # Errors
    /// Rejects missing endpoints, coincident joints, or invalid material/section properties.
    pub fn add_designed_member(
        &mut self,
        start: NodeIndex,
        end: NodeIndex,
        material: Material,
        section: Section,
    ) -> Result<EdgeIndex, TrussEditError> {
        let a = self
            .joint_position(start)
            .ok_or(TrussEditError::UnknownJoint(start))?;
        let b = self
            .joint_position(end)
            .ok_or(TrussEditError::UnknownJoint(end))?;
        crate::components::positive("member length", (b.to_vector() - a.to_vector()).norm())?;
        material.validate()?;
        section.validate()?;
        let edge = self.add_member(start, end);
        self.set_member_design(edge, material, section)?;
        Ok(edge)
    }

    /// Add `TrussMe`'s default A36 steel pipe (r=0.02 m, t=0.002 m).
    /// # Errors
    /// Rejects missing or coincident endpoints.
    pub fn add_default_member(
        &mut self,
        start: NodeIndex,
        end: NodeIndex,
    ) -> Result<EdgeIndex, TrussEditError> {
        self.add_designed_member(start, end, material_library().remove(0), Section::default())
    }

    /// Set material and section atomically, updating stiffness and yield strength.
    /// # Errors
    /// Rejects unknown members and invalid properties without changing the model.
    pub fn set_member_design(
        &mut self,
        member: EdgeIndex,
        material: Material,
        section: Section,
    ) -> Result<(), TrussEditError> {
        if self.graph.edge_weight(member).is_none() {
            return Err(TrussEditError::UnknownMember(member));
        }
        material.validate()?;
        section.validate()?;
        self.invalidate();
        let m = &mut self.graph[member];
        m.area = Some(section.area());
        m.elastic_modulus = Some(material.elastic_modulus);
        m.yield_strength = Some(material.yield_strength);
        m.material = Some(material);
        m.section = Some(section);
        Ok(())
    }

    /// Material assigned through the design API.
    #[must_use]
    pub fn member_material(&self, member: EdgeIndex) -> Option<&Material> {
        self.graph.edge_weight(member)?.material.as_ref()
    }

    /// Section assigned through the design API.
    #[must_use]
    pub fn member_section(&self, member: EdgeIndex) -> Option<&Section> {
        self.graph.edge_weight(member)?.section.as_ref()
    }

    /// Member length in m.
    #[must_use]
    pub fn member_length(&self, member: EdgeIndex) -> Option<f64> {
        let (a, b) = self.member_endpoints(member)?;
        Some((self.graph[b].position.to_vector() - self.graph[a].position.to_vector()).norm())
    }

    /// Member cross-sectional area in m².
    #[must_use]
    pub fn member_area(&self, member: EdgeIndex) -> Option<f64> {
        self.graph.edge_weight(member)?.area
    }

    /// Member mass in kg, or None if material density is unavailable or arithmetic overflows.
    #[must_use]
    pub fn member_mass(&self, member: EdgeIndex) -> Option<f64> {
        let value = self.member_length(member)?
            * self.member_area(member)?
            * self.member_material(member)?.density;
        value.is_finite().then_some(value)
    }

    /// Total mass in kg; None if any member lacks density or arithmetic overflows.
    #[must_use]
    pub fn mass(&self) -> Option<f64> {
        let mass = self
            .members()
            .try_fold(0.0, |sum, m| Some(sum + self.member_mass(m)?))?;
        mass.is_finite().then_some(mass)
    }

    /// Set section orientation and effective lengths for directional buckling.
    /// # Errors
    /// Rejects unknown members, invalid K values, and references parallel to the member.
    pub fn set_member_buckling(
        &mut self,
        member: EdgeIndex,
        settings: BucklingSettings,
    ) -> Result<(), TrussEditError> {
        if self.graph.edge_weight(member).is_none() {
            return Err(TrussEditError::UnknownMember(member));
        }
        settings.validate()?;
        self.buckling_directions(member, settings)?;
        self.invalidate();
        self.graph[member].buckling = settings;
        Ok(())
    }

    /// Current member orientation and effective length factors.
    #[must_use]
    pub fn member_buckling_settings(&self, member: EdgeIndex) -> Option<BucklingSettings> {
        Some(self.graph.edge_weight(member)?.buckling)
    }

    /// Construct two perpendicular global transverse deflection directions.
    pub(super) fn buckling_directions(
        &self,
        member: EdgeIndex,
        settings: BucklingSettings,
    ) -> Result<[Vector3<f64>; 2], DesignError> {
        let (a, b) = self
            .member_endpoints(member)
            .ok_or_else(|| DesignError("unknown member".into()))?;
        let delta = self.graph[b].position.to_vector() - self.graph[a].position.to_vector();
        crate::components::positive("member length", delta.norm())?;
        let longitudinal = delta.normalize();
        let reference = settings.transverse_reference.map_or_else(
            || {
                let mut axis = 0;
                for i in 1..3 {
                    if longitudinal[i].abs() < longitudinal[axis].abs() {
                        axis = i;
                    }
                }
                let mut reference = Vector3::zeros();
                reference[axis] = 1.0;
                reference
            },
            Vector3::from,
        );
        let reference = reference.normalize();
        let projected = reference - longitudinal * reference.dot(&longitudinal);
        if !projected.norm().is_finite() || projected.norm() < 1e-12 {
            return Err(DesignError(
                "buckling reference is parallel to the member".into(),
            ));
        }
        let first = projected.normalize();
        Ok([first, longitudinal.cross(&first).normalize()])
    }

    /// Both transverse Euler modes after analysis, including global direction, effective
    /// length, critical load and safety factor. No local/torsional buckling is modeled.
    #[must_use]
    pub fn member_buckling_modes(&self, member: EdgeIndex) -> Option<[BucklingMode; 2]> {
        if !self.analysis_valid {
            return None;
        }
        let m = self.graph.edge_weight(member)?;
        let (i1, i2) = m.section.as_ref()?.principal_inertias();
        let directions = self.buckling_directions(member, m.buckling).ok()?;
        let length = self.member_length(member)?;
        let modulus = m.elastic_modulus?;
        Some(std::array::from_fn(|i| {
            let effective_length = m.buckling.effective_length_factors[i] * length;
            let inertia = [i1, i2][i];
            let critical_load =
                std::f64::consts::PI.powi(2) * modulus * inertia / effective_length.powi(2);
            BucklingMode {
                direction: directions[i].into(),
                moment_of_inertia: inertia,
                effective_length,
                critical_load,
                factor_of_safety: if m.axial_force >= 0.0 {
                    f64::INFINITY
                } else {
                    critical_load / -m.axial_force
                },
            }
        }))
    }

    /// Physical governing mode: the direction with the smaller Euler critical load.
    /// This always checks both directions, regardless of the legacy strong-axis convention.
    #[must_use]
    pub fn member_governing_buckling(&self, member: EdgeIndex) -> Option<BucklingMode> {
        let modes = self.member_buckling_modes(member)?;
        Some(if modes[0].critical_load <= modes[1].critical_load {
            modes[0]
        } else {
            modes[1]
        })
    }

    /// Buckling safety using the selected convention. Weak checks the governing direction;
    /// Strong reproduces the stronger-direction `TrussMe` approximation and is explicitly opt-in.
    #[must_use]
    pub fn member_buckling_factor_of_safety(&self, member: EdgeIndex) -> Option<f64> {
        let modes = self.member_buckling_modes(member)?;
        Some(match self.buckling_axis {
            BucklingAxis::Weak => modes[0].factor_of_safety.min(modes[1].factor_of_safety),
            BucklingAxis::Strong => modes[0].factor_of_safety.max(modes[1].factor_of_safety),
        })
    }

    /// Minimum yielding safety over all members; None if empty, stale, or incomplete.
    #[must_use]
    pub fn fos_yielding(&self) -> Option<f64> {
        self.minimum_safety(Self::member_factor_of_safety)
    }

    /// Minimum Euler buckling safety over all members; None if empty, stale, or incomplete.
    #[must_use]
    pub fn fos_buckling(&self) -> Option<f64> {
        self.minimum_safety(Self::member_buckling_factor_of_safety)
    }

    /// Minimum safety with completeness checked before aggregation.
    fn minimum_safety(&self, get: fn(&Self, EdgeIndex) -> Option<f64>) -> Option<f64> {
        if !self.analysis_valid || self.member_count() == 0 {
            return None;
        }
        self.members()
            .try_fold(f64::INFINITY, |value, m| Some(value.min(get(self, m)?)))
    }

    /// Governing yielding/buckling safety factor.
    #[must_use]
    pub fn factor_of_safety(&self) -> Option<f64> {
        Some(self.fos_yielding()?.min(self.fos_buckling()?))
    }

    /// Governing failure mode; ties select yielding as in `TrussMe`.
    #[must_use]
    pub fn limit_state(&self) -> Option<&'static str> {
        Some(if self.fos_buckling()? < self.fos_yielding()? {
            "buckling"
        } else {
            "yielding"
        })
    }

    /// Maximum displacement magnitude in m after successful current analysis.
    #[must_use]
    pub fn deflection(&self) -> Option<f64> {
        if !self.analysis_valid || self.joint_count() == 0 {
            return None;
        }
        Some(
            self.graph
                .node_weights()
                .map(|j| j.displacement.to_vector().norm())
                .fold(0.0, f64::max),
        )
    }
}
