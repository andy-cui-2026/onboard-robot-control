// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use serde::Deserialize;
use std::{collections::BTreeSet, io, num::NonZeroU64};

#[derive(Deserialize)]
pub(crate) struct TaskMethod {
    pub(crate) contract_id: String,
    pub(crate) version: String,
    decision: Option<serde::de::IgnoredAny>,
    #[serde(
        rename = "locomotion_session",
        default,
        deserialize_with = "reject_locomotion_session"
    )]
    _removed_group: (),
    pub(crate) manual_authorization_ms: Option<NonZeroU64>,
    pub(crate) steps: Vec<TaskStep>,
}

#[derive(Deserialize)]
pub(crate) struct TaskStep {
    pub(crate) entry_id: String,
    pub(crate) binding_id: String,
    pub(crate) allowed_targets: Option<Vec<serde_json::Value>>,
    previous_result: Option<serde::de::IgnoredAny>,
}

impl TaskMethod {
    pub(crate) fn step(&self) -> Option<&TaskStep> {
        let [step] = self.steps.as_slice() else {
            return None;
        };
        (self.decision.is_none()
            && step.previous_result.is_none()
            && self.contract_id == step.entry_id)
            .then_some(step)
    }
}

pub(crate) fn check_method_coverage(
    methods: &[TaskMethod],
    is_motion_entry: impl Fn(&str) -> bool,
    expected: usize,
    matches_selection: impl Fn(&TaskMethod, &TaskStep) -> bool,
) -> io::Result<()> {
    let mut covered = BTreeSet::new();
    for method in methods {
        if !is_motion_entry(&method.contract_id)
            && !method
                .steps
                .iter()
                .any(|step| is_motion_entry(&step.entry_id))
        {
            continue;
        }
        if let Some(step) = method.step()
            && matches_selection(method, step)
            && covered.insert(step.entry_id.as_str())
        {
            continue;
        }
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            format!(
                "Task method {} version {} is not uniquely approved for its motion entry",
                method.contract_id, method.version,
            ),
        ));
    }
    if covered.len() != expected {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "Motion qualification is missing an installed task method",
        ));
    }
    Ok(())
}

fn reject_locomotion_session<'de, D: serde::Deserializer<'de>>(_: D) -> Result<(), D::Error> {
    Err(serde::de::Error::custom(
        "Grouped locomotion methods are not supported",
    ))
}
