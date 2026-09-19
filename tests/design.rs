//! Closed-form mechanics, model exchange, invalidation, and optimization regressions.

use approx::assert_relative_eq;
use petgraph::graph::{EdgeIndex, NodeIndex};
use std::f64::consts::PI;
use trussx::{
    force, material_library, point, AnalysisError, Axis, BucklingAxis, BucklingSettings, Goals,
    MemberOptimization, OptimizationProblem, Section, SvgOptions, Truss,
};

fn column() -> (Truss, NodeIndex, NodeIndex, EdgeIndex) {
    let mut truss = Truss::new();
    let bottom = truss.add_pinned_joint(point(0.0, 0.0, 0.0));
    let top = truss.add_slotted_joint(point(0.0, 2.0, 0.0), Axis::Y);
    let member = truss
        .add_designed_member(
            bottom,
            top,
            material_library().remove(0),
            Section::Square { w: 0.006, h: 0.012 },
        )
        .unwrap();
    truss.set_load(top, force(0.0, -300.0, 0.0)).unwrap();
    truss
        .set_member_buckling(
            member,
            BucklingSettings {
                transverse_reference: Some([0.0, 0.0, 1.0]),
                effective_length_factors: [1.0, 1.0],
            },
        )
        .unwrap();
    (truss, bottom, top, member)
}

#[test]
fn self_weight_is_default_and_support_reactions_balance_all_loads() {
    let (mut truss, bottom, top, member) = column();
    truss.set_load(bottom, force(10.0, -50.0, 20.0)).unwrap();
    let mass = 2.0 * 0.006 * 0.012 * 7850.0;
    let weight = mass * 9.80665;
    truss.evaluate().unwrap();
    assert_eq!(Truss::default().gravity(), [0.0, -9.80665, 0.0]);
    assert_relative_eq!(truss.mass().unwrap(), mass, epsilon = 1e-12);
    assert_relative_eq!(
        truss.member_axial_force(member).unwrap(),
        -300.0 - weight / 2.0,
        epsilon = 1e-10
    );
    let reaction = truss.joint_reaction(bottom).unwrap();
    assert_relative_eq!(reaction.y, 350.0 + weight, epsilon = 1e-10);
    assert_relative_eq!(reaction.x, -10.0, epsilon = 1e-12);
    assert_relative_eq!(reaction.z, -20.0, epsilon = 1e-12);
    assert_relative_eq!(
        truss.joint_displacement(top).unwrap().y,
        (-300.0 - weight / 2.0) * 2.0 / (200e9 * 0.006 * 0.012),
        epsilon = 1e-14
    );
    truss.set_gravity([0.0; 3]).unwrap();
    truss.evaluate().unwrap();
    assert_relative_eq!(
        truss.member_axial_force(member).unwrap(),
        -300.0,
        epsilon = 1e-10
    );
}

#[test]
fn directional_bracing_can_change_the_governing_direction_and_feasibility() {
    let (mut truss, _, _, member) = column();
    truss.evaluate().unwrap();
    let modes = truss.member_buckling_modes(member).unwrap();
    assert_relative_eq!(
        modes[0].critical_load,
        PI.powi(2) * 200e9 * (0.006 * 0.012_f64.powi(3) / 12.0) / 4.0,
        epsilon = 1e-10
    );
    assert_relative_eq!(
        modes[1].critical_load,
        modes[0].critical_load / 4.0,
        epsilon = 1e-10
    );
    assert_relative_eq!(
        truss.member_governing_buckling(member).unwrap().direction[0].abs(),
        1.0,
        epsilon = 1e-12
    );
    let goals = Goals {
        minimum_fos_buckling: 1.2,
        ..Goals::default()
    };
    assert!(!goals.evaluate(&truss).unwrap().is_feasible());
    let mut settings = truss.member_buckling_settings(member).unwrap();
    settings.effective_length_factors[1] = 0.4;
    truss.set_member_buckling(member, settings).unwrap();
    assert!(truss.member_buckling_modes(member).is_none());
    truss.evaluate().unwrap();
    let new_modes = truss.member_buckling_modes(member).unwrap();
    assert_relative_eq!(
        new_modes[1].critical_load,
        modes[1].critical_load / 0.4_f64.powi(2),
        epsilon = 1e-9
    );
    assert_relative_eq!(
        truss.member_governing_buckling(member).unwrap().direction[2].abs(),
        1.0,
        epsilon = 1e-12
    );
    assert!(goals.evaluate(&truss).unwrap().is_feasible());
}

#[test]
fn direction_vectors_are_transverse_orthonormal_and_follow_orientation() {
    let (mut truss, _, top, member) = column();
    truss.move_joint(top, point(1.0, 2.0, 3.0)).unwrap();
    truss.evaluate().unwrap();
    let modes = truss.member_buckling_modes(member).unwrap();
    let axis = nalgebra::Vector3::new(1.0, 2.0, 3.0).normalize();
    let a = nalgebra::Vector3::from(modes[0].direction);
    let b = nalgebra::Vector3::from(modes[1].direction);
    assert_relative_eq!(axis.dot(&a), 0.0, epsilon = 1e-12);
    assert_relative_eq!(axis.dot(&b), 0.0, epsilon = 1e-12);
    assert_relative_eq!(a.dot(&b), 0.0, epsilon = 1e-12);
    assert_relative_eq!(a.norm(), 1.0, epsilon = 1e-12);
    assert_relative_eq!(b.norm(), 1.0, epsilon = 1e-12);
    let invalid = BucklingSettings {
        transverse_reference: Some([1.0, 2.0, 3.0]),
        ..BucklingSettings::default()
    };
    assert!(truss.set_member_buckling(member, invalid).is_err());
    assert!(truss.joint_displacement(top).is_some()); // Rejected edit is atomic.
}

#[test]
fn strong_axis_compatibility_does_not_hide_weak_axis_design_failure() {
    let (mut truss, _, _, member) = column();
    truss.set_buckling_axis(BucklingAxis::Strong);
    truss.evaluate().unwrap();
    assert!(truss.fos_buckling().unwrap() > 1.0);
    let evaluation = Goals::default().evaluate(&truss).unwrap();
    assert!(evaluation.fos_buckling < 1.0);
    assert!(!evaluation.is_feasible());
    assert_relative_eq!(
        truss.fos_buckling().unwrap(),
        4.0 * truss
            .member_governing_buckling(member)
            .unwrap()
            .factor_of_safety,
        epsilon = 1e-12
    );
}

#[test]
fn tension_and_unloaded_members_have_infinite_buckling_safety() {
    let (mut truss, _, top, member) = column();
    truss.set_gravity([0.0; 3]).unwrap();
    for load in [300.0, 0.0] {
        truss.set_load(top, force(0.0, load, 0.0)).unwrap();
        truss.evaluate().unwrap();
        assert!(truss
            .member_buckling_modes(member)
            .unwrap()
            .iter()
            .all(|m| m.factor_of_safety.is_infinite()));
        if load == 0.0 {
            assert!(truss.fos_yielding().unwrap().is_infinite());
        }
    }
}

#[test]
fn material_and_section_validation_rejects_nonphysical_inputs() {
    for section in [
        Section::Pipe { r: 0.01, t: 0.02 },
        Section::Box {
            w: 0.01,
            h: 0.04,
            t: 0.006,
        },
        Section::Bar { r: f64::NAN },
        Section::Square { w: 0.0, h: 0.01 },
        Section::Custom {
            area: 1.0,
            i1: -1.0,
            i2: 1.0,
        },
    ] {
        assert!(section.validate().is_err());
    }
    for material in material_library() {
        material.validate().unwrap();
    }
    let mut material = material_library().remove(0);
    material.source.clear();
    assert!(material.validate().is_err());
    let (mut truss, _, top, member) = column();
    for invalid in [f64::NAN, f64::INFINITY, -1.0, 0.0] {
        assert!(truss.set_member_properties(member, invalid, 200e9).is_err());
        assert!(truss.set_member_properties(member, 1.0, invalid).is_err());
        assert!(truss.set_member_yield_strength(member, invalid).is_err());
    }
    assert!(truss.set_load(top, force(f64::NAN, 0.0, 0.0)).is_err());
    assert!(truss.set_gravity([0.0, f64::INFINITY, 0.0]).is_err());
    let mut settings = BucklingSettings::default();
    settings.effective_length_factors[1] = 0.0;
    assert!(truss.set_member_buckling(member, settings).is_err());
}

#[test]
fn section_area_and_principal_inertias_match_closed_forms() {
    let bar = Section::Bar { r: 0.1 };
    let pipe = Section::Pipe { r: 0.1, t: 0.1 };
    assert_relative_eq!(bar.area(), PI * 0.01, epsilon = 1e-14);
    assert_relative_eq!(pipe.area(), bar.area(), epsilon = 1e-14);
    assert_relative_eq!(
        pipe.principal_inertias().0,
        PI * 0.1_f64.powi(4) / 4.0,
        epsilon = 1e-14
    );
    let rectangle = Section::Square { w: 0.1, h: 0.2 };
    let solid_box = Section::Box {
        w: 0.1,
        h: 0.2,
        t: 0.05,
    };
    assert_relative_eq!(rectangle.area(), solid_box.area(), epsilon = 1e-14);
    assert_relative_eq!(
        rectangle.principal_inertias().0,
        solid_box.principal_inertias().0,
        epsilon = 1e-14
    );
    assert_relative_eq!(
        rectangle.principal_inertias().1,
        solid_box.principal_inertias().1,
        epsilon = 1e-14
    );
}

#[test]
fn every_analysis_result_is_invalidated_after_edits_and_failed_analysis() {
    let (mut truss, bottom, top, member) = column();
    truss.evaluate().unwrap();
    truss
        .move_joint(top, truss.joint_position(bottom).unwrap())
        .unwrap();
    assert!(truss.evaluate().is_err());
    assert!(truss.joint_displacement(top).is_none());
    assert!(truss.joint_reaction(bottom).is_none());
    assert!(truss.member_axial_force(member).is_none());
    assert!(truss.member_stress(member).is_none());
    assert!(truss.member_factor_of_safety(member).is_none());
    assert!(truss.member_buckling_modes(member).is_none());
    assert!(truss.deflection().is_none());
}

#[test]
fn missing_density_is_an_error_when_self_weight_is_enabled() {
    let (mut truss, _, _, member) = column();
    truss.set_member_properties(member, 0.01, 200e9).unwrap();
    assert!(matches!(
        truss.evaluate(),
        Err(AnalysisError::MissingDensity(_))
    ));
    assert!(truss.mass().is_none());
    truss.set_gravity([0.0; 3]).unwrap();
    truss.evaluate().unwrap();
    assert!(truss.fos_buckling().is_none());
}

#[test]
fn native_formats_preserve_orientation_gravity_and_effective_lengths() {
    let (mut truss, _, top, member) = column();
    truss.set_load(top, force(300.0, -300.0, 0.0)).unwrap(); // Sum is zero but load is nonzero.
    truss.set_gravity([1.0, -3.0, 2.0]).unwrap();
    let mut settings = truss.member_buckling_settings(member).unwrap();
    settings.effective_length_factors = [0.7, 0.4];
    truss.set_member_buckling(member, settings).unwrap();
    let original = truss.to_json().unwrap();
    for mut rebuilt in [
        Truss::from_json(&original).unwrap(),
        Truss::from_trs(&truss.to_trs().unwrap()).unwrap(),
    ] {
        assert_eq!(rebuilt.to_json().unwrap(), original);
        assert!(rebuilt.joint_reaction(top).is_none());
        rebuilt.evaluate().unwrap();
        truss.evaluate().unwrap();
        assert_relative_eq!(
            rebuilt.fos_buckling().unwrap(),
            truss.fos_buckling().unwrap(),
            epsilon = 1e-12
        );
    }
    assert!(truss.to_trussme_json().is_err());
}

#[test]
fn malformed_exchange_is_rejected_and_custom_sections_roundtrip_natively() {
    let (mut truss, _, _, member) = column();
    for text in [
        "X bad",
        "J 0 0 0 2 1 1",
        "L 100 0 1 0",
        "# trussx garbage",
        "M 0 1 Steel pipe r=1 r=2",
    ] {
        assert!(Truss::from_trs(text).is_err());
    }
    let mut bad: serde_json::Value = serde_json::from_str(&truss.to_json().unwrap()).unwrap();
    bad["members"][0]["begin_joint"] = serde_json::json!(99);
    assert!(Truss::from_json(&bad.to_string()).is_err());
    truss
        .set_member_design(
            member,
            material_library().remove(0),
            Section::Custom {
                area: 0.001,
                i1: 1e-6,
                i2: 2e-6,
            },
        )
        .unwrap();
    let mut rebuilt = Truss::from_json(&truss.to_json().unwrap()).unwrap();
    rebuilt.evaluate().unwrap();
    assert!(rebuilt.member_buckling_modes(member).is_some());
    assert!(rebuilt.to_trussme_json().is_err());
}

#[test]
fn full_and_scaled_optimization_recalculate_self_weight_and_constraints() {
    let (truss, _, _, member) = column();
    for mode in [MemberOptimization::Scaled, MemberOptimization::Full] {
        let problem = OptimizationProblem::new(&truss, Goals::default(), false, mode).unwrap();
        let mut x = problem.initial_vector().to_vec();
        for value in &mut x {
            *value *= 2.0;
        }
        let candidate = problem.generate(&x).unwrap();
        assert_relative_eq!(
            candidate.mass().unwrap(),
            4.0 * truss.mass().unwrap(),
            epsilon = 1e-12
        );
        assert_eq!(candidate.gravity(), truss.gravity());
        assert_eq!(
            candidate.member_buckling_settings(member),
            truss.member_buckling_settings(member)
        );
        let before = problem.evaluate(problem.initial_vector()).unwrap();
        let after = problem.evaluate(&x).unwrap();
        assert!(!before.is_feasible());
        assert!(after.is_feasible());
        assert_eq!(after.constraints.len(), 5);
        assert!(after.fos_buckling > before.fos_buckling * 14.0);
        assert!(problem.generate(&[]).is_err());
        x[0] = 0.0;
        assert!(problem.generate(&x).is_err());
    }
}

#[test]
fn optimization_preserves_loaded_joints_even_when_load_components_cancel() {
    let mut truss = Truss::new();
    let a = truss.add_pinned_joint(point(0.0, 0.0, 0.0));
    let b = truss.add_joint(point(1.0, 1.0, 0.0));
    let c = truss.add_roller_joint(point(2.0, 0.0, 0.0), Axis::Y);
    for (i, j) in [(a, b), (b, c), (a, c)] {
        truss.add_default_member(i, j).unwrap();
    }
    truss.add_out_of_plane_support(Axis::Z);
    let problem =
        OptimizationProblem::new(&truss, Goals::default(), true, MemberOptimization::None).unwrap();
    assert_eq!(problem.initial_vector(), &[1.0, 1.0]);
    let rebuilt = problem.generate(&[1.0, 2.0]).unwrap();
    assert_eq!(rebuilt.joint_position(b), Some(point(1.0, 2.0, 0.0)));
    truss.set_load(b, force(1.0, -1.0, 0.0)).unwrap();
    let loaded =
        OptimizationProblem::new(&truss, Goals::default(), true, MemberOptimization::None).unwrap();
    assert!(loaded.initial_vector().is_empty());
}

#[test]
fn reports_and_svg_expose_directional_failure_and_validate_projection() {
    let (mut truss, _, _, _) = column();
    assert!(truss
        .to_svg(SvgOptions {
            deformation_scale: 10.0,
            ..SvgOptions::default()
        })
        .is_err());
    let report = truss.report_markdown(&Goals::default()).unwrap();
    assert!(report.contains("**FAIL**"));
    assert!(report.contains("Directional buckling"));
    assert!(report.contains("Critical load (N)"));
    let svg = truss
        .to_svg(SvgOptions {
            deformation_scale: 100.0,
            ..SvgOptions::default()
        })
        .unwrap();
    assert!(svg.starts_with("<svg "));
    assert!(svg.ends_with("</svg>"));
    assert!(!svg.contains("NaN"));
    assert!(truss
        .to_svg(SvgOptions {
            axes: [Axis::X, Axis::X],
            ..SvgOptions::default()
        })
        .is_err());
    let mut material = material_library().remove(0);
    material.name = "<script>|test".into();
    let member = truss.members().next().unwrap();
    truss
        .set_member_design(member, material, Section::default())
        .unwrap();
    assert!(truss
        .report_markdown(&Goals::default())
        .unwrap()
        .contains("&lt;script&gt;&#124;test"));
}

#[test]
fn self_weight_loads_balance_on_a_fully_restrained_structure() {
    let (mut truss, bottom, top, _) = column();
    truss.set_support(top, [true; 3]).unwrap();
    truss.evaluate().unwrap();
    let reaction = truss.joint_reaction(bottom).unwrap().y + truss.joint_reaction(top).unwrap().y;
    assert_relative_eq!(
        reaction,
        300.0 + truss.mass().unwrap() * 9.80665,
        epsilon = 1e-10
    );
    assert_relative_eq!(truss.deflection().unwrap(), 0.0, epsilon = 1e-14);
}
