// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use onboard_skill_execution_sdk::library::{
    LibraryRelease, MotionPurpose, POSTURE_TRANSITION_SCOPE, SkillEntry, VerificationReport,
    WALK_PLAN_SCOPE,
};
use prost::Message;
use serde::{Deserialize, Serialize};
use serde_json::{Map, Value};
use sha2::{Digest, Sha256};
use std::{fs, io, num::NonZeroU64, path::Path};

#[derive(Deserialize)]
struct Evidence {
    entry_sha256: String,
    selection: Map<String, Value>,
    bounded_simulation: Option<BoundedSimulation>,
}

pub(crate) enum Qualification {
    Standard,
    BoundedSimulation(BoundedSimulation),
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct BoundedSimulation {
    pub(crate) target: Value,
}

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct MotionSelection {
    pub(crate) method_id: String,
    pub(crate) method_version: String,
    pub(crate) binding_id: String,
    pub(crate) control: ControlSelection,
    pub(crate) control_sdk: ControlSdk,
    pub(crate) evidence_source: String,
    pub(crate) motion_basis: MotionBasis,
    pub(crate) resources: Vec<String>,
    pub(crate) scene_sha256: String,
    pub(crate) skill_runtime: RuntimeArtifact,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(crate) transition_grid: Option<Grid>,
}

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct ControlSelection {
    pub(crate) artifact: RuntimeArtifact,
    pub(crate) motion_protection_sha256: String,
    pub(crate) mode: String,
    pub(crate) contract: String,
    pub(crate) model_sha256: String,
    pub(crate) manifest_sha256: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(crate) direction: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(crate) reference_sha256: Option<String>,
}

#[derive(Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct ControlSdk {
    pub(crate) source_commit: String,
    pub(crate) sha256: String,
}

#[derive(Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct RuntimeArtifact {
    pub(crate) target: RuntimeTarget,
    pub(crate) sha256: String,
}

#[derive(Clone, Deserialize, Eq, PartialEq, Serialize)]
pub enum RuntimeTarget {
    #[serde(rename = "linux-aarch64")]
    LinuxAarch64,
    #[serde(rename = "linux-x86_64")]
    LinuxX86_64,
}

#[derive(Clone, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct MotionBasis {
    machine: String,
    reference_frame: String,
    reference_point: String,
    calibration_version: String,
    calibration_sha256: String,
}

pub(crate) struct ApprovedEntry<'a> {
    entry: &'a SkillEntry,
    entry_sha256: Vec<u8>,
    evidence_sha256: Vec<u8>,
    purpose: MotionPurpose,
}

impl ApprovedEntry<'_> {
    pub(crate) fn evidence_sha256(&self) -> String {
        hex(&self.evidence_sha256)
    }

    fn evidence(&self, bytes: &[u8]) -> io::Result<Evidence> {
        let error = |message| {
            invalid(format!(
                "Motion qualification for {}: {message}",
                self.entry.id
            ))
        };
        if &Sha256::digest(bytes)[..] != self.evidence_sha256.as_slice() {
            return Err(error("evidence does not match the installed report"));
        }
        let evidence: Evidence = serde_json::from_slice(bytes)?;
        if evidence.entry_sha256 != hex(&self.entry_sha256) {
            return Err(error(
                "evidence does not identify the installed Skill entry",
            ));
        }
        Ok(evidence)
    }

    pub(crate) fn qualify(
        &self,
        library: &LibraryRelease,
        evidence: &[u8],
        selection: &MotionSelection,
        tracking: Grid,
        receipt_capacity: NonZeroU64,
        manual: bool,
    ) -> io::Result<Qualification> {
        let transition = selection.transition_grid.is_some();
        if selection.method_id != self.entry.id
            || selection.control.direction.is_some() != transition
            || selection.control.reference_sha256.is_some() != transition
            || selection.control.artifact.target != selection.skill_runtime.target
        {
            return Err(invalid(format!(
                "Motion qualification for {}: invalid installed motion selection",
                self.entry.id
            )));
        }
        let bounded = self.purpose == MotionPurpose::BoundedSimulationExecution;
        if manual && !bounded && self.purpose != MotionPurpose::QualifiedEffect {
            return Err(invalid(format!(
                "Motion qualification for {}: manual motion requires execution approval",
                self.entry.id
            )));
        }
        if bounded && selection.skill_runtime.target != RuntimeTarget::LinuxX86_64 {
            return Err(invalid(format!(
                "Motion qualification for {}: bounded execution requires the simulation target",
                self.entry.id
            )));
        }
        let evidence = self.evidence(evidence)?;
        self.check_plan(
            library,
            &selection.method_version,
            tracking,
            selection.transition_grid,
            receipt_capacity,
            manual,
        )?;
        let Value::Object(fields) = serde_json::to_value(selection)? else {
            unreachable!("MotionSelection serializes as an object");
        };
        // Evidence also records verification provenance that is not part of the installed selection.
        for (field, actual) in fields {
            if evidence.selection.get(&field) != Some(&actual) {
                return Err(invalid(format!(
                    "Motion qualification for {}: installed {field} differs from the approval",
                    self.entry.id
                )));
            }
        }
        match (bounded, evidence.bounded_simulation) {
            (false, None) => Ok(Qualification::Standard),
            (true, Some(approval)) => Ok(Qualification::BoundedSimulation(approval)),
            (true, None) => Err(invalid(
                "bounded execution requires an approved simulation target",
            )),
            (false, Some(_)) => Err(invalid(
                "a bounded simulation target requires bounded execution evidence",
            )),
        }
    }

    fn check_plan(
        &self,
        library: &LibraryRelease,
        version: &str,
        tracking: Grid,
        transition: Option<Grid>,
        receipt_capacity: NonZeroU64,
        manual: bool,
    ) -> io::Result<()> {
        let required = self.required_receipts(library, version, tracking, transition, manual)?;
        if receipt_capacity.get() < required {
            return Err(invalid(format!(
                "motion entry {:?} requires {required} Fleet receipts including HoldAndEnable, but the configured capacity is {receipt_capacity}",
                self.entry.id,
            )));
        }
        Ok(())
    }

    fn required_receipts(
        &self,
        library: &LibraryRelease,
        version: &str,
        tracking: Grid,
        transition: Option<Grid>,
        manual: bool,
    ) -> io::Result<u64> {
        let error = |message| {
            invalid(format!(
                "Motion qualification for {}: {message}",
                self.entry.id
            ))
        };
        if manual && (tracking.period_ns != 20_000_000 || tracking.slots == 0) {
            return Err(error(
                "manual motion requires a 20 ms Control tracking grid",
            ));
        }
        // Manual motion retains enable, an adoption pending settlement, and the
        // current cycle. A standalone finite plan retains its complete grid and enable.
        let receipts = |slots| if manual { 3 } else { slots + 1 };
        if let Some(schedule) = transition {
            if self.entry.operating_scope != POSTURE_TRANSITION_SCOPE {
                return Err(error("installed transition requires a transition entry"));
            }
            if schedule.period_ns == 0
                || schedule.period_ns != tracking.period_ns
                || schedule.slots == 0
                || schedule.slots > tracking.slots
            {
                return Err(error(
                    "loaded transition schedule does not fit the Control tracking grid",
                ));
            }
            return Ok(receipts(u64::from(schedule.slots)));
        }
        let error_for_walk = || error("installed Walk grid cannot run the approved Walk plan");
        let plan = library
            .contracts
            .iter()
            .find(|contract| contract.id == self.entry.id && contract.version == version)
            .and_then(|contract| contract.walk_plan.as_ref())
            .ok_or_else(error_for_walk)?;
        let slots =
            u64::from(plan.hold_slots) + u64::from(plan.walk_slots) + u64::from(plan.stop_slots);
        if self.entry.operating_scope != WALK_PLAN_SCOPE
            || (!manual
                && (plan.period_ms.checked_mul(1_000_000) != Some(tracking.period_ns)
                    || slots > u64::from(tracking.slots)))
        {
            return Err(error_for_walk());
        }
        Ok(receipts(slots))
    }
}

#[derive(Clone, Copy, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Grid {
    period_ns: u64,
    slots: u32,
}

fn hex(digest: &[u8]) -> String {
    digest.iter().map(|byte| format!("{byte:02x}")).collect()
}

pub(crate) fn approved_entry<'a>(
    library: &'a LibraryRelease,
    id: &str,
    report: &Path,
) -> io::Result<ApprovedEntry<'a>> {
    let error = |message| invalid(format!("Motion qualification for {id}: {message}"));
    let mut entries = library.entries.iter().filter_map(|verified| {
        let entry = verified.entry.as_ref()?;
        (entry.id == id && entry.contract_id == id).then_some((verified, entry))
    });
    let (verified, entry) = entries
        .next()
        .filter(|_| entries.next().is_none())
        .ok_or_else(|| error("expected one matching Skill Library entry"))?;
    let report_bytes = fs::read(report)?;
    if &Sha256::digest(&report_bytes)[..] != verified.verification_report_sha256.as_slice() {
        return Err(error("report does not match the installed Skill Library"));
    }
    let report = VerificationReport::decode(report_bytes.as_slice()).map_err(io::Error::other)?;
    if !report.passed
        || report.entry_sha256 != verified.entry_sha256
        || report.verification_scope != entry.operating_scope
    {
        return Err(error("report does not approve this entry and scope"));
    }
    let purpose = report
        .checked_motion_purpose()
        .map_err(|_| error("report has an unknown motion purpose"))?
        .ok_or_else(|| error("report has no motion purpose"))?;
    Ok(ApprovedEntry {
        entry,
        entry_sha256: report.entry_sha256,
        evidence_sha256: report.test_evidence_sha256,
        purpose,
    })
}

pub(crate) fn load_library(path: &Path, expected_sha256: &str) -> io::Result<LibraryRelease> {
    let library = fs::read(path)?;
    if hex(&Sha256::digest(&library)) != expected_sha256 {
        return Err(invalid(
            "Motion qualification library does not match its installed digest",
        ));
    }
    LibraryRelease::decode(library.as_slice()).map_err(io::Error::other)
}

pub(crate) fn invalid(message: impl Into<String>) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, message.into())
}
