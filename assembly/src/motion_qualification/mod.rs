// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use onboard_skill_execution_sdk::library::{
    LibraryRelease, POSTURE_TRANSITION_SCOPE, WALK_PLAN_SCOPE,
};
use serde::{Deserialize, Serialize};
use std::{
    collections::BTreeSet,
    fs, io,
    num::NonZeroU64,
    path::{Path, PathBuf},
};

mod approval;
pub use approval::RuntimeTarget;
use approval::{
    ApprovedEntry, Grid, MotionSelection, Qualification, approved_entry, invalid, load_library,
};

mod methods;
use methods::{TaskMethod, TaskStep, check_method_coverage};

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Request {
    library: PathBuf,
    library_sha256: String,
    motions: Vec<Motion>,
    task_methods: Vec<TaskMethod>,
    #[serde(default)]
    evidence_assets: Vec<EvidenceAsset>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Motion {
    report: PathBuf,
    evidence: Option<PathBuf>,
    selection: MotionSelection,
    grid: Grid,
    receipt_capacity: NonZeroU64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct EvidenceAsset {
    sha256: String,
    path: PathBuf,
}

#[derive(Serialize)]
struct CheckedMotion {
    bounded_motion: bool,
}

fn matches_selection(method: &TaskMethod, step: &TaskStep, selection: &MotionSelection) -> bool {
    step.entry_id == selection.method_id
        && method.version == selection.method_version
        && step.binding_id == selection.binding_id
}

fn check_methods(request: &Request, library: &LibraryRelease) -> io::Result<()> {
    let motion_entries: BTreeSet<_> = library
        .entries
        .iter()
        .filter_map(|entry| entry.entry.as_ref())
        .filter(|entry| {
            matches!(
                entry.operating_scope.as_str(),
                POSTURE_TRANSITION_SCOPE | WALK_PLAN_SCOPE
            )
        })
        .map(|entry| entry.id.as_str())
        .collect();
    check_method_coverage(
        &request.task_methods,
        |entry| motion_entries.contains(entry),
        request.motions.len(),
        |method, step| {
            request
                .motions
                .iter()
                .any(|motion| matches_selection(method, step, &motion.selection))
        },
    )
}

pub fn check(
    input: impl io::Read,
    output: impl io::Write,
    target: RuntimeTarget,
) -> io::Result<()> {
    let request: Request = serde_json::from_reader(input)?;
    let library = load_library(&request.library, &request.library_sha256)?;
    check_methods(&request, &library)?;
    let mut bounded_motion = false;
    let mut has_standard_motion = false;
    for motion in &request.motions {
        if motion.selection.control.artifact.target != target
            || motion.selection.skill_runtime.target != target
        {
            return Err(invalid(format!(
                "Motion qualification for {}: installed artifacts differ from the Control target",
                motion.selection.method_id,
            )));
        }
        let (method, step) = request
            .task_methods
            .iter()
            .filter_map(|method| Some((method, method.step()?)))
            .find(|(method, step)| matches_selection(method, step, &motion.selection))
            .ok_or_else(|| invalid("Motion qualification is missing an installed task method"))?;
        let targets = step.allowed_targets.as_deref();
        let manual = method.manual_authorization_ms.is_some();
        if manual
            && !matches!(targets, Some([target]) if manual_target(target, motion.selection.transition_grid.is_some()))
        {
            return Err(invalid(format!(
                "The installed manual method {} requires one approved initial target",
                motion.selection.method_id,
            )));
        }
        let approval = approved_entry(&library, &motion.selection.method_id, &motion.report)?;
        let evidence = evidence_path(motion, &request.evidence_assets, &approval)?;
        let qualified = approval.qualify(
            &library,
            &fs::read(evidence)?,
            &motion.selection,
            motion.grid,
            motion.receipt_capacity,
            manual,
        )?;
        match qualified {
            Qualification::Standard => has_standard_motion = true,
            Qualification::BoundedSimulation(approval) => {
                if !matches!(targets, Some([target]) if *target == approval.target) {
                    return Err(invalid(format!(
                        "the installed bounded execution target for {} differs from the approval",
                        motion.selection.method_id,
                    )));
                }
                bounded_motion = true;
            }
        }
    }
    if bounded_motion && has_standard_motion {
        return Err(invalid(
            "bounded simulation requires bounded approval for every selected motion",
        ));
    }
    serde_json::to_writer(output, &CheckedMotion { bounded_motion })?;
    Ok(())
}

fn evidence_path<'a>(
    motion: &'a Motion,
    assets: &'a [EvidenceAsset],
    approval: &ApprovedEntry<'_>,
) -> io::Result<&'a Path> {
    if let Some(path) = &motion.evidence {
        return Ok(path);
    }
    let digest = approval.evidence_sha256();
    let mut matches = assets.iter().filter(|asset| asset.sha256 == digest);
    let asset = matches
        .next()
        .filter(|_| matches.next().is_none())
        .ok_or_else(|| {
            invalid(format!(
                "Motion entry {:?} requires one approved evidence asset with SHA-256 {digest}",
                motion.selection.method_id,
            ))
        })?;
    Ok(&asset.path)
}

fn manual_target(target: &serde_json::Value, transition: bool) -> bool {
    if transition {
        return target.as_bool() == Some(true);
    }
    target.as_object().is_some_and(|fields| {
        fields.len() == 3
            && ["forward_mm_per_s", "lateral_mm_per_s", "yaw_mrad_per_s"]
                .iter()
                .all(|field| {
                    fields
                        .get(*field)
                        .and_then(serde_json::Value::as_i64)
                        .is_some_and(|value| i32::try_from(value).is_ok())
                })
    })
}
