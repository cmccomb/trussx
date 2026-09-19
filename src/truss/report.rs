//! Portable Markdown reporting and SVG projections, without a GUI dependency.

use super::Truss;
use crate::{Axis, DesignError, Goals};
use std::fmt::Write as _;

/// Configuration for an orthographic SVG projection of a 3D model.
#[derive(Clone, Copy, Debug)]
pub struct SvgOptions {
    /// Horizontal and vertical global axes; these must differ.
    pub axes: [Axis; 2],
    /// SVG viewport width in pixels.
    pub width: u32,
    /// SVG viewport height in pixels.
    pub height: u32,
    /// Displacement amplification for an overlaid deformed shape; zero hides it.
    pub deformation_scale: f64,
    /// Draw the physical governing buckling direction at each compressed member's midpoint.
    pub show_buckling: bool,
}

impl Default for SvgOptions {
    fn default() -> Self {
        Self {
            axes: [Axis::X, Axis::Y],
            width: 900,
            height: 600,
            deformation_scale: 0.0,
            show_buckling: true,
        }
    }
}

/// Escape user text before embedding it in HTML/SVG or Markdown tables.
fn escape(text: &str) -> String {
    text.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
        .replace('|', "&#124;")
        .replace(['\n', '\r'], " ")
}

impl Truss {
    /// Analyze and return a Markdown design report with both buckling directions,
    /// load/reaction balance inputs, member forces, and explicit design requirements.
    /// # Errors
    /// Requires an analyzable model with complete material and section data.
    /// # Panics
    /// Panics only if internal graph or validated-result invariants are violated.
    pub fn report_markdown(&mut self, goals: &Goals) -> Result<String, DesignError> {
        self.evaluate().map_err(|e| DesignError(e.to_string()))?;
        let evaluation = goals.evaluate(self)?;
        let mut report = format!("# Truss design report\n\n{} joints, {} members. SI units. Gravity: {:?} m/s².\n\nMass: {:.6} kg. Maximum displacement: {:.6e} m.\n\nYielding FOS: {:.6}. Governing directional buckling FOS: {:.6}.\n\nDesign goals: **{}**.\n\n| Requirement | Target | Actual |\n|---|---:|---:|\n| Yielding safety | ≥ {} | {:.6} |\n| Buckling safety, both directions | ≥ {} | {:.6} |\n| Mass (kg) | ≤ {} | {:.6} |\n| Displacement (m) | ≤ {} | {:.6e} |\n\n",
            self.joint_count(),self.member_count(),self.gravity,evaluation.mass,evaluation.deflection,evaluation.fos_yielding,evaluation.fos_buckling,
            if evaluation.is_feasible() {"PASS"} else {"FAIL"},
            goals.minimum_fos_yielding,evaluation.fos_yielding,goals.minimum_fos_buckling,evaluation.fos_buckling,
            goals.maximum_mass,evaluation.mass,goals.maximum_deflection,evaluation.deflection);
        report.push_str("## Member results\n\nPositive axial force denotes tension; negative denotes compression.\n\n| Member | Material | Length (m) | Mass (kg) | Force (N) | Stress (Pa) | Yield FOS |\n|---|---|---:|---:|---:|---:|---:|\n");
        for id in self.members() {
            let m = &self.graph[id];
            writeln!(
                report,
                "| {} | {} | {:.6} | {:.6} | {:.6} | {:.6e} | {:.6} |",
                id.index(),
                escape(&m.material.as_ref().expect("evaluated material").name),
                self.member_length(id).expect("member length"),
                self.member_mass(id).expect("evaluated mass"),
                m.axial_force,
                m.stress,
                m.factor_of_safety.expect("evaluated safety")
            )
            .expect("string write");
        }
        report.push_str("\n## Directional buckling\n\nEach row is an independent transverse Euler mode. Directions are global unit vectors; their signs are arbitrary. The governing mode has the lower critical load.\n\n| Member | Mode | Deflection direction [x, y, z] | Inertia (m⁴) | K | K L (m) | Critical load (N) | FOS | Governing |\n|---|---:|---|---:|---:|---:|---:|---:|---|\n");
        for id in self.members() {
            let modes = self.member_buckling_modes(id).expect("evaluated buckling");
            let governing = usize::from(modes[1].critical_load < modes[0].critical_load);
            for (i, mode) in modes.iter().enumerate() {
                writeln!(
                    report,
                    "| {} | {} | [{:.4}, {:.4}, {:.4}] | {:.6e} | {:.4} | {:.6} | {:.6} | {:.6} | {} |",
                    id.index(),
                    i + 1,
                    mode.direction[0],
                    mode.direction[1],
                    mode.direction[2],
                    mode.moment_of_inertia,
                    self.graph[id].buckling.effective_length_factors[i],
                    mode.effective_length,
                    mode.critical_load,
                    mode.factor_of_safety,
                    if i == governing { "yes" } else { "" }
                )
                .expect("string write");
            }
        }
        report.push_str("\n## Joint results\n\nApplied loads exclude self-weight. Reactions include self-weight and loads at supported degrees of freedom.\n\n| Joint | Position (m) | Applied load (N) | Reaction (N) | Displacement (m) |\n|---|---|---|---|---|\n");
        for id in self.joints() {
            let j = &self.graph[id];
            writeln!(report,"| {} | [{:.4}, {:.4}, {:.4}] | [{:.4}, {:.4}, {:.4}] | [{:.4}, {:.4}, {:.4}] | [{:.6e}, {:.6e}, {:.6e}] |",id.index(),j.position.x,j.position.y,j.position.z,j.load.x,j.load.y,j.load.z,j.reaction.x,j.reaction.y,j.reaction.z,j.displacement.x,j.displacement.y,j.displacement.z).expect("string write");
        }
        report.push_str("\n## Material provenance\n\n");
        let mut seen = std::collections::BTreeSet::new();
        for id in self.members() {
            let m = self.member_material(id).expect("evaluated material");
            if seen.insert(m.name.clone()) {
                writeln!(report, "- {}: {}", escape(&m.name), escape(&m.source))
                    .expect("string write");
            }
        }
        writeln!(report,"\n## Assumptions\n\nSmall-displacement linear axial analysis; half of each member's weight is applied to each endpoint. Buckling is an Euler capacity check, not a nonlinear or eigenvalue buckling analysis. Effective lengths are user-specified assumptions, not inferred from the mesh. No local, torsional, connection, imperfection, or post-buckling behavior is modeled.\n\nScalar compatibility convention: {:?}. Design goals and this report always check both directions.\n",self.buckling_axis).expect("string write");
        Ok(report)
    }

    /// Draw an orthographic SVG. Members show tension (blue), compression (red), or
    /// unanalyzed/zero force (gray). Violet marks the governing buckling direction;
    /// a ring with a dot means that direction is normal to the projection plane.
    /// # Errors
    /// Rejects invalid viewport/projection and stale results when deformation is requested.
    /// # Panics
    /// Panics only if internal graph or validated-result invariants are violated.
    pub fn to_svg(&self, options: SvgOptions) -> Result<String, DesignError> {
        if self.joint_count() == 0
            || options.axes[0] == options.axes[1]
            || options.width < 200
            || options.height < 200
            || !options.deformation_scale.is_finite()
            || options.deformation_scale < 0.0
        {
            return Err(DesignError("invalid or empty SVG projection".into()));
        }
        if options.deformation_scale > 0.0 && !self.analysis_valid {
            return Err(DesignError("deformation requires current analysis".into()));
        }
        let [ax, ay] = options.axes.map(Axis::index);
        let mut points = Vec::new();
        for j in self.graph.node_weights() {
            points.push(j.position.to_vector());
            if options.deformation_scale > 0.0 {
                points.push(
                    j.position.to_vector() + j.displacement.to_vector() * options.deformation_scale,
                );
            }
        }
        if !points.iter().all(|p| p.iter().all(|v| v.is_finite())) {
            return Err(DesignError("non-finite plot coordinates".into()));
        }
        let xmin = points.iter().map(|p| p[ax]).fold(f64::INFINITY, f64::min);
        let xmax = points
            .iter()
            .map(|p| p[ax])
            .fold(f64::NEG_INFINITY, f64::max);
        let ymin = points.iter().map(|p| p[ay]).fold(f64::INFINITY, f64::min);
        let ymax = points
            .iter()
            .map(|p| p[ay])
            .fold(f64::NEG_INFINITY, f64::max);
        let span = (xmax - xmin).max(ymax - ymin).max(1e-9);
        let dx = (xmax - xmin).max(span * 0.1);
        let dy = (ymax - ymin).max(span * 0.1);
        let scale =
            ((f64::from(options.width) - 120.0) / dx).min((f64::from(options.height) - 160.0) / dy);
        let project = |p: nalgebra::Vector3<f64>| {
            (
                (p[ax] - (xmin + xmax) * 0.5) * scale + f64::from(options.width) * 0.5,
                -(p[ay] - (ymin + ymax) * 0.5) * scale + f64::from(options.height) * 0.5,
            )
        };
        let mut svg = format!("<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{}\" height=\"{}\" viewBox=\"0 0 {} {}\"><title>Truss design and directional buckling</title><rect width=\"100%\" height=\"100%\" fill=\"white\"/><g font-family=\"sans-serif\" font-size=\"14\"><text x=\"24\" y=\"28\">Truss: {:?}–{:?} projection · gravity {:?} m/s²</text>",options.width,options.height,options.width,options.height,options.axes[0],options.axes[1],self.gravity);
        for id in self.members() {
            let (a, b) = self.member_endpoints(id).expect("valid edge");
            let pa = self.graph[a].position.to_vector();
            let pb = self.graph[b].position.to_vector();
            let (x1, y1) = project(pa);
            let (x2, y2) = project(pb);
            let force = self.member_axial_force(id);
            let color = match force {
                Some(f) if f > 0.0 => "#1479b8",
                Some(f) if f < 0.0 => "#c64836",
                _ => "#64748b",
            };
            writeln!(svg,"<line x1=\"{x1:.3}\" y1=\"{y1:.3}\" x2=\"{x2:.3}\" y2=\"{y2:.3}\" stroke=\"{color}\" stroke-width=\"3\"><title>Member {}: {:?} N</title></line>",id.index(),force).expect("string write");
            if options.deformation_scale > 0.0 {
                let (u1, v1) = project(
                    pa + self.graph[a].displacement.to_vector() * options.deformation_scale,
                );
                let (u2, v2) = project(
                    pb + self.graph[b].displacement.to_vector() * options.deformation_scale,
                );
                write!(svg,"<line x1=\"{u1:.3}\" y1=\"{v1:.3}\" x2=\"{u2:.3}\" y2=\"{v2:.3}\" stroke=\"#1f2937\" stroke-dasharray=\"5 4\"/>").expect("string write");
            }
            if options.show_buckling && force.is_some_and(|f| f < 0.0) {
                if let Some(mode) = self.member_governing_buckling(id) {
                    let (x, y) = ((x1 + x2) * 0.5, (y1 + y2) * 0.5);
                    let (vx, vy) = (mode.direction[ax], -mode.direction[ay]);
                    let norm = vx.hypot(vy);
                    if norm < 1e-8 {
                        write!(svg,"<circle cx=\"{x:.3}\" cy=\"{y:.3}\" r=\"7\" fill=\"white\" stroke=\"#7c3aed\" stroke-width=\"2\"/><circle cx=\"{x:.3}\" cy=\"{y:.3}\" r=\"2\" fill=\"#7c3aed\"/>").expect("string write");
                    } else {
                        let (vx, vy) = (vx / norm * 15.0, vy / norm * 15.0);
                        write!(svg,"<path d=\"M {:.3} {:.3} L {:.3} {:.3}\" stroke=\"#7c3aed\" stroke-width=\"4\"><title>Member {} governing buckling direction {:?}; FOS {:.4}</title></path>",x-vx,y-vy,x+vx,y+vy,id.index(),mode.direction,mode.factor_of_safety).expect("string write");
                    }
                }
            }
        }
        for id in self.joints() {
            let j = &self.graph[id];
            let (x, y) = project(j.position.to_vector());
            write!(svg,"<circle cx=\"{x:.3}\" cy=\"{y:.3}\" r=\"5\" fill=\"#111827\"/><text x=\"{:.3}\" y=\"{:.3}\">{}</text>",x+8.0,y-8.0,id.index()).expect("string write");
            if j.support[ax] || j.support[ay] {
                write!(svg,"<path d=\"M {x:.3} {:.3} l -9 15 h 18 Z\" fill=\"#e2e8f0\" stroke=\"#475569\"><title>Restraints {:?}</title></path>",y+6.0,j.support).expect("string write");
            }
        }
        write!(svg,"<text x=\"24\" y=\"{}\">Blue: tension · red: compression · violet: buckling direction · ring: out of plane</text><text x=\"24\" y=\"{}\">Dashed: deformed shape ×{} · Euler capacity directions, not eigenmode shapes</text></g></svg>",options.height-42,options.height-20,options.deformation_scale).expect("string write");
        Ok(svg)
    }
}
