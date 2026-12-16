//! The two policy families, told apart by the network's own shape. Needs ONNX Runtime >= 1.23:
//! cargo test -p duck-control --test policy_family -- --ignored
use duck_control::obs::{Family, MouthOwner, Observation};
use duck_control::policy::{Net, Policy, PolicyPaths, validate};
use std::path::PathBuf;

fn fixture(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/fixtures")
        .join(format!("{name}.onnx"))
}

/// Both families load, and each network reports its own family — a legacy walk beside a
/// mouth-family stand is a robot this daemon must run, with each tick built for the network
/// about to read it.
#[test]
#[ignore = "requires ONNX Runtime >= 1.23"]
fn both_families_load_side_by_side_and_are_told_apart_by_shape() {
    validate(&fixture("feedforward")).unwrap();
    validate(&fixture("feedforward_mouth")).unwrap();
    let mut p = Policy::load(
        &PolicyPaths {
            walk: fixture("feedforward"),
            stand: Some(fixture("feedforward_mouth")),
            ..Default::default()
        },
        0.05,
    )
    .unwrap();
    assert_eq!(p.family(Net::Walk), Family::Legacy);
    assert_eq!(p.family(Net::Stand), Family::Mouth);
    // A missing slot falls back to walking, and so does its family.
    assert_eq!(p.family(Net::Skill(3)), Family::Legacy);

    let legacy = p
        .infer(&Observation::from([0.2f32; 61]), Net::Walk)
        .unwrap();
    assert_eq!(legacy.family(), Family::Legacy);
    assert_eq!(legacy.as_slice().len(), 14);

    let mut obs = [0.0f32; 65];
    for (i, v) in obs.iter_mut().enumerate() {
        *v = i as f32;
    }
    let mouth = p.infer(&Observation::from(obs), Net::Stand).unwrap();
    assert_eq!(mouth.family(), Family::Mouth);
    assert_eq!(mouth.as_slice().len(), 15);
    // The fixture's action 9 is obs[64], the mouth command.
    assert_eq!(mouth.as_slice()[9], 64.0);
    assert_eq!(mouth.as_slice()[14], 14.0);
}

/// The mixed shapes — each width belongs to one family, the pair to none — are refused at load,
/// with both accepted shapes named.
#[test]
#[ignore = "requires ONNX Runtime >= 1.23"]
fn a_mixed_shape_is_refused_at_load() {
    for name in ["mixed_65_14", "mixed_61_15", "bad_width"] {
        let why = validate(&fixture(name))
            .expect_err(&format!("accepted {name}"))
            .to_string();
        assert!(
            why.contains("61") && why.contains("65"),
            "{name}: the refusal should name what is accepted: {why}"
        );
    }
}

/// An observation built for the other family is refused as a failed inference, never fed to a
/// network that would misread every index after the gravity.
#[test]
#[ignore = "requires ONNX Runtime >= 1.23"]
fn an_observation_of_the_wrong_family_is_refused() {
    let mut p = Policy::load(
        &PolicyPaths {
            walk: fixture("feedforward_mouth"),
            ..Default::default()
        },
        0.05,
    )
    .unwrap();
    assert!(
        p.infer(&Observation::from([0.2f32; 61]), Net::Walk)
            .is_err()
    );
    assert!(
        p.infer(&Observation::zeroed(Family::Mouth), Net::Walk)
            .is_ok()
    );
}

/// The observation layout a training export names in the ONNX metadata: the one this daemon knows
/// for the network's shape loads, any other is refused even at the right width — a same-width
/// change on the training side must not run silently wrong. No name at all is judged by width.
#[test]
#[ignore = "requires ONNX Runtime >= 1.23"]
fn a_layout_name_in_the_metadata_must_match_the_family() {
    validate(&fixture("mouth_v1_tagged")).unwrap();
    validate(&fixture("feedforward_mouth")).unwrap(); // untagged: width alone
    let why = validate(&fixture("mouth_unknown_layout"))
        .expect_err("accepted an unknown layout")
        .to_string();
    assert!(
        why.contains("mouth-v2") && why.contains("mouth-v1"),
        "the refusal should name both layouts: {why}"
    );
}

/// Who writes the mouth servo is the export's claim, not the shape's: a mouth-family network
/// without one — every export to date — leaves it to the robot, and only `mouth = "policy"` hands
/// it action 9. A claim on a mouth the network has no output for, or an owner this daemon does
/// not know, is refused at load.
#[test]
#[ignore = "requires ONNX Runtime >= 1.23"]
fn the_mouth_is_the_networks_only_when_its_export_says_so() {
    let mut p = Policy::load(
        &PolicyPaths {
            walk: fixture("mouth_v1_tagged"),
            stand: Some(fixture("mouth_policy_owned")),
            ..Default::default()
        },
        0.05,
    )
    .unwrap();
    assert_eq!(p.mouth_owner(Net::Walk), MouthOwner::Robot);
    assert_eq!(p.mouth_owner(Net::Stand), MouthOwner::Policy);
    let obs = Observation::zeroed(Family::Mouth);
    assert!(!p.infer(&obs, Net::Walk).unwrap().joints().1, "undeclared");
    assert!(p.infer(&obs, Net::Stand).unwrap().joints().1, "declared");

    for (name, says) in [
        ("legacy_mouth_policy", "no mouth output"),
        ("mouth_owner_unknown", "daemon"),
    ] {
        let why = validate(&fixture(name))
            .expect_err(&format!("accepted {name}"))
            .to_string();
        assert!(why.contains("mouth") && why.contains(says), "{name}: {why}");
    }
}

/// The footstep slot takes a network whose export says it is a footstep policy. The shape cannot
/// say so — the gait is 65 → 15 too, and would read a foot placement as a velocity — so a
/// `task_id` naming another task is not loaded into the slot. A file with no `task_id` (any export older
/// than the tag) is taken on its shape, with a warning.
#[test]
#[ignore = "requires ONNX Runtime >= 1.23"]
fn the_footstep_slot_refuses_another_tasks_policy() {
    let load = |footsteps: &str| {
        Policy::load(
            &PolicyPaths {
                walk: fixture("feedforward_mouth"),
                footsteps: Some(fixture(footsteps)),
                footstep_planner: Some(fixture("footstepnet")),
                ..Default::default()
            },
            0.05,
        )
    };
    assert!(load("task_footsteps").unwrap().has_footsteps());
    assert!(
        load("feedforward_mouth").unwrap().has_footsteps(),
        "untagged"
    );
    // Refused as a footstep policy, loudly, and the robot walks without one: the pair is an
    // extra, and a bad one must not cost the gait (`Policy::load`).
    assert!(!load("task_velocity").unwrap().has_footsteps());
}
