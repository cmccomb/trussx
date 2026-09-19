//! Demonstrate a change in governing buckling direction using explicit K assumptions.

use std::path::PathBuf;
use trussx::{
    force, material_library, point, Axis, BucklingSettings, Goals, Section, SvgOptions, Truss,
};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let output = std::env::args_os()
        .nth(1)
        .map_or_else(|| PathBuf::from("target/design-demo"), PathBuf::from);
    std::fs::create_dir_all(&output)?;
    let mut truss = Truss::new(); // Standard gravity along -Y is included by default.
    let bottom = truss.add_pinned_joint(point(0.0, 0.0, 0.0));
    let top = truss.add_slotted_joint(point(0.0, 2.0, 0.0), Axis::Y);
    let member = truss.add_designed_member(
        bottom,
        top,
        material_library().remove(0),
        Section::Square { w: 0.006, h: 0.012 },
    )?;
    truss.set_load(top, force(0.0, -300.0, 0.0))?;
    let mut buckling = BucklingSettings {
        transverse_reference: Some([0.0, 0.0, 1.0]),
        effective_length_factors: [1.0, 1.0],
    };
    truss.set_member_buckling(member, buckling)?;
    let goals = Goals {
        minimum_fos_buckling: 1.2,
        ..Goals::default()
    };
    let mut stages = Vec::new();
    for stage in ["before", "after"] {
        if stage == "after" {
            // A supplied brace/end-condition assumption shortens the X-direction
            // effective length. The physical brace and its mass/stiffness are not modeled.
            buckling.effective_length_factors[1] = 0.4;
            truss.set_member_buckling(member, buckling)?;
        }
        let report = truss.report_markdown(&goals)?;
        let mode = truss
            .member_governing_buckling(member)
            .expect("analyzed member");
        let evaluation = goals.evaluate(&truss)?;
        println!(
            "{stage}: buckling FOS {:.4}, direction {:?}, critical load {:.2} N, goals {}",
            evaluation.fos_buckling,
            mode.direction,
            mode.critical_load,
            if evaluation.is_feasible() {
                "PASS"
            } else {
                "FAIL"
            }
        );
        std::fs::write(output.join(format!("{stage}.md")), report)?;
        std::fs::write(
            output.join(format!("{stage}.svg")),
            truss.to_svg(SvgOptions {
                width: 900,
                height: 600,
                ..SvgOptions::default()
            })?,
        )?;
        truss.write_json(output.join(format!("{stage}.json")))?;
        stages.push(serde_json::json!({"stage":stage,"mass_kg":evaluation.mass,"buckling_fos":evaluation.fos_buckling,
            "direction":mode.direction,"critical_load_n":mode.critical_load,"feasible":evaluation.is_feasible(),
            "effective_length_factors":buckling.effective_length_factors}));
    }
    std::fs::write(
        output.join("comparison.json"),
        serde_json::to_string_pretty(&stages)?,
    )?;
    Ok(())
}
