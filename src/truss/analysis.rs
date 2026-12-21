//! Translate the truss model and its resolved loads to the framex solver.

use framex::{Frame3, FrameError};
use petgraph::graph::EdgeIndex;

use crate::errors::{AnalysisError, MemberPropertyError};
use crate::geometry::{Displacement, Force};

use super::Truss;

impl Truss {
    /// Solve the translated bar model and copy its results into the truss graph.
    pub(super) fn evaluate_frame(&mut self) -> Result<(), AnalysisError> {
        if self.graph.node_count() == 0 {
            return Ok(());
        }
        let mut frame = Frame3::new();
        // Petgraph's Graph keeps indices compact after a removal. Build a fresh
        // map on every solve instead of persisting framex handles across edits.
        let mut nodes = Vec::with_capacity(self.joint_count());
        let mut loads = Vec::with_capacity(self.joint_count());
        for joint in self.graph.node_weights() {
            let position = [joint.position.x, joint.position.y, joint.position.z];
            let load = [joint.load.x, joint.load.y, joint.load.z];
            if !load.iter().all(|value| value.is_finite()) {
                return Err(AnalysisError::NonFinite);
            }
            let node = frame
                .add_joint(position)
                .map_err(|error| solver_error(&error))?;
            let [x, y, z] = joint.support;
            frame
                .set_support(node, [x, y, z, false, false, false])
                .map_err(|error| solver_error(&error))?;
            nodes.push(node);
            loads.push(load);
        }

        let mut bars = Vec::with_capacity(self.member_count());
        for edge in self.graph.edge_indices() {
            let (start, end) = self.graph.edge_endpoints(edge).expect("valid edge");
            let (area, modulus) = self.analysis_properties(edge)?;
            let bar = frame
                .add_bar(nodes[start.index()], nodes[end.index()], modulus, area)
                .map_err(|error| solver_error(&error))?;
            bars.push((edge, bar, area));
        }

        self.validate_buckling()?;
        self.add_self_weight(&mut loads)?;
        for (node, [x, y, z]) in nodes.iter().copied().zip(loads) {
            frame
                .set_load(node, [x, y, z, 0.0, 0.0, 0.0])
                .map_err(|error| solver_error(&error))?;
        }
        frame.evaluate().map_err(|error| solver_error(&error))?;

        for (joint, node) in self.graph.node_weights_mut().zip(nodes) {
            let [x, y, z, ..] = frame
                .joint_displacement(node)
                .expect("solved joint displacement");
            joint.displacement = Displacement::new(x, y, z);
            let [x, y, z, ..] = frame.joint_reaction(node).expect("solved joint reaction");
            joint.reaction = Force::new(x, y, z);
        }
        for (edge, bar, area) in bars {
            let axial_force = frame
                .member_axial_force(bar)
                .expect("solved axial bar force");
            let stress = axial_force / area;
            if !axial_force.is_finite() || !stress.is_finite() {
                return Err(AnalysisError::NonFinite);
            }
            let member = &mut self.graph[edge];
            member.axial_force = axial_force;
            member.stress = stress;
            member.factor_of_safety = member.yield_strength.map(|strength| {
                if stress == 0.0 {
                    f64::INFINITY
                } else {
                    strength / stress.abs()
                }
            });
        }
        Ok(())
    }

    /// Validate axial properties and geometry using the original member ID.
    fn analysis_properties(&self, edge: EdgeIndex) -> Result<(f64, f64), AnalysisError> {
        let (area, elastic_modulus) = self.graph[edge]
            .properties()
            .ok_or(AnalysisError::MissingProperties(edge))?;
        if !area.is_finite() || area <= 0.0 {
            return Err(AnalysisError::InvalidMemberProperties {
                member: edge,
                source: MemberPropertyError::NonPositiveArea { member: edge, area },
            });
        }
        if !elastic_modulus.is_finite() || elastic_modulus <= 0.0 {
            return Err(AnalysisError::InvalidMemberProperties {
                member: edge,
                source: MemberPropertyError::NonPositiveElasticModulus {
                    member: edge,
                    elastic_modulus,
                },
            });
        }

        let length = self.member_length(edge).expect("valid member");
        if !length.is_finite() {
            return Err(AnalysisError::NonFinite);
        }
        if length == 0.0 {
            return Err(AnalysisError::ZeroLengthMember(edge));
        }
        Ok((area, elastic_modulus))
    }

    /// Validate the directional Euler checks before publishing any results.
    fn validate_buckling(&self) -> Result<(), AnalysisError> {
        for id in self.members() {
            let member = &self.graph[id];
            if let Some(section) = &member.section {
                self.buckling_directions(id, member.buckling)?;
                let length = self.member_length(id).expect("valid member");
                let (i1, i2) = section.principal_inertias();
                for (inertia, factor) in [i1, i2]
                    .into_iter()
                    .zip(member.buckling.effective_length_factors)
                {
                    let effective_length = length * factor;
                    crate::components::positive("effective length", effective_length)?;
                    let critical = std::f64::consts::PI.powi(2)
                        * member.elastic_modulus.expect("validated stiffness")
                        * inertia
                        / effective_length.powi(2);
                    crate::components::positive("Euler critical load", critical)?;
                }
            }
        }
        Ok(())
    }

    /// Lump each member's weight equally onto its two endpoints.
    fn add_self_weight(&self, loads: &mut [[f64; 3]]) -> Result<(), AnalysisError> {
        if self.gravity.iter().all(|&value| value == 0.0) {
            return Ok(());
        }
        for edge in self.graph.edge_indices() {
            let half_mass = self
                .member_mass(edge)
                .ok_or(AnalysisError::MissingDensity(edge))?
                * 0.5;
            let (start, end) = self.graph.edge_endpoints(edge).expect("valid edge");
            for node in [start, end] {
                for (applied, gravity) in loads[node.index()].iter_mut().zip(self.gravity) {
                    *applied += half_mass * gravity;
                }
            }
        }
        Ok(())
    }
}

/// Map backend failures to the existing truss analysis error variants.
fn solver_error(error: &FrameError) -> AnalysisError {
    match error {
        FrameError::Unstable => AnalysisError::SingularStiffness,
        // Model-specific geometry and material errors are checked above, using
        // the original graph IDs. A failed conversion or numerical result
        // cannot be reported as a valid analysis.
        _ => AnalysisError::NonFinite,
    }
}
