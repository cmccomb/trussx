//! TrussMe-style construction, analysis, export, reporting, and optimization helpers.

use trussx::{force, point, Axis, Goals, MemberOptimization, OptimizationProblem, Truss};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut truss = Truss::new();
    let pin = truss.add_pinned_joint(point(0.0, 0.0, 0.0));
    let apex = truss.add_joint(point(2.5, 2.5, 0.0));
    let roller = truss.add_roller_joint(point(5.0, 0.0, 0.0), Axis::Y);
    for (a, b) in [(pin, apex), (pin, roller), (roller, apex)] {
        truss.add_default_member(a, b)?;
    }
    truss.add_out_of_plane_support(Axis::Z);
    truss.set_load(apex, force(0.0, -10_000.0, 0.0))?;
    truss.evaluate()?;
    println!(
        "Mass {:.3} kg, FOS {:.3}",
        truss.mass().unwrap(),
        truss.factor_of_safety().unwrap()
    );
    let problem =
        OptimizationProblem::new(&truss, Goals::default(), false, MemberOptimization::Scaled)?;
    let mut variables = problem.initial_vector().to_vec();
    for radius in &mut variables {
        *radius *= 1.1;
    }
    let enlarged = problem.evaluate(&variables)?;
    println!(
        "10% larger radii: mass {:.3} kg, buckling FOS {:.3}, feasible {}",
        enlarged.mass,
        enlarged.fos_buckling,
        enlarged.is_feasible()
    );
    let rebuilt = Truss::from_json(&truss.to_trussme_json()?)?;
    assert_eq!(rebuilt.member_count(), truss.member_count());
    if let Some(directory) = std::env::args_os().nth(1) {
        let directory = std::path::PathBuf::from(directory);
        std::fs::create_dir_all(&directory)?;
        std::fs::write(directory.join("triangle.json"), truss.to_trussme_json()?)?;
        truss.write_trs(directory.join("triangle.trs"))?;
        std::fs::write(
            directory.join("triangle.md"),
            truss.report_markdown(&Goals::default())?,
        )?;
        std::fs::write(
            directory.join("triangle.svg"),
            truss.to_svg(trussx::SvgOptions {
                deformation_scale: 100.0,
                ..trussx::SvgOptions::default()
            })?,
        )?;
    }
    Ok(())
}
