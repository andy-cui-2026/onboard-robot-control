// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use super::{
    Feedback, Hd1910, Identity, Registers, TORQUE_REGISTER, control_error, fleet::Scope, packet,
    radians, sync_write_capacity,
};
use onboard_hardware_sdk::joint::{AxisReceipt, Fault};
use onboard_hardware_sdk::{Adoption, Transmission};
use onboard_robot_control_board_io::invalid;
use std::{
    io,
    ops::Range,
    time::{Duration, Instant},
};

const IDENTITY_EEPROM_REGISTER: u8 = 0;
pub(super) const MAX_FLEET_READ_WIDTH: usize = 19;
const MODE_SETTINGS_REGISTER: u8 = 30;
pub(super) const MODE_SETTINGS_WIDTH: usize = 18;
const SETTINGS_OFFSET: usize = (TORQUE_REGISTER - MODE_SETTINGS_REGISTER) as usize;
// The qualified model-10, firmware-3.46 write recipe.
const QUALIFIED_POSITION_MODE: u8 = 4;
const QUALIFIED_PHASE: u8 = 52;
type Samples = Vec<(u8, Result<Feedback, Fault>)>;

pub struct SingleAxisSettings {
    pub identity: Identity,
    pub first_register: u8,
    pub registers: [u8; MODE_SETTINGS_WIDTH],
    pub status: u8,
    pub observed_at: Instant,
}

fn denied(detail: &'static str) -> io::Error {
    io::Error::new(io::ErrorKind::PermissionDenied, detail)
}

fn healthy<const N: usize>(reply: Result<Registers<N>, Fault>) -> io::Result<[u8; N]> {
    let (bytes, alarm, _) = reply.map_err(control_error)?;
    if alarm != 0 {
        return Err(invalid("device reports a status alarm"));
    }
    Ok(bytes)
}

pub(super) fn axis_outcome(
    id: u8,
    transmission: Transmission,
    evidence: impl Into<String>,
) -> AxisReceipt {
    AxisReceipt {
        id,
        transmission,
        adoption: if transmission == Transmission::NotSent {
            Adoption::NotAdopted
        } else {
            Adoption::Unknown
        },
        observed_at: Instant::now(),
        evidence: evidence.into(),
    }
}

pub(super) struct State {
    pub(super) position: u16,
    goal: u16,
    goal_at: Instant,
    pub(super) enabled: bool,
    low: u16,
    high: u16,
}

#[derive(Clone, Copy)]
pub(super) enum Target<const N: usize> {
    Write([u8; N]),
    AlreadyAt(Instant),
}

impl State {
    pub(super) fn target(&self, goal: u16) -> Target<2> {
        if self.goal == goal {
            Target::AlreadyAt(self.goal_at)
        } else {
            Target::Write(goal.to_le_bytes())
        }
    }
}

impl Hd1910 {
    /// Inspect one configured read-only axis with its original identity and a single settings read.
    pub fn read_single_axis_settings(
        &mut self,
        deadline: Instant,
    ) -> io::Result<SingleAxisSettings> {
        let [motor] = self.binding.motors.as_slice() else {
            return Err(invalid(
                "settings inspection requires exactly one configured axis",
            ));
        };
        if self.write_profile.is_some() {
            return Err(invalid("settings inspection requires a read-only bus"));
        }
        let identity = *motor
            .identity
            .as_ref()
            .map_err(|fault| control_error(fault.clone()))?;
        if identity.status != 0 {
            return Err(invalid("device identity reply reports a status alarm"));
        }
        let id = self.binding.joints()[0].id;
        let (registers, status, observed_at) = self
            .registers::<MODE_SETTINGS_WIDTH>(id, MODE_SETTINGS_REGISTER, deadline)
            .map_err(control_error)?;
        if status != 0 {
            return Err(invalid("device settings reply reports a status alarm"));
        }
        Ok(SingleAxisSettings {
            identity,
            first_register: MODE_SETTINGS_REGISTER,
            registers,
            status,
            observed_at,
        })
    }

    fn validate_state(
        &self,
        index: usize,
        who: Identity,
        eeprom: [u8; 11],
        mode: [u8; 4],
        settings: Registers<8>,
        sample: &Feedback,
    ) -> io::Result<State> {
        let id = self.binding.joints()[index].id;
        if who.status != 0 {
            return Err(invalid("device identity reply reports an alarm"));
        }
        let low = u16::from_le_bytes([eeprom[1], eeprom[2]]);
        let high = u16::from_le_bytes([eeprom[3], eeprom[4]]);
        let raw = u16::try_from(sample.position_counts)
            .map_err(|_| invalid("negative single-turn position"))?;
        let goal_at = settings.2;
        let settings = healthy(Ok(settings))?;
        let goal = u16::from_le_bytes([settings[2], settings[3]]);
        let current = u16::from_le_bytes([settings[4], settings[5]]);
        let speed = u16::from_le_bytes([settings[6], settings[7]]);
        let motor = &self.binding.motors[index];
        let cap = motor.write_limits.as_ref().unwrap();
        let cal = motor.encoder.as_ref().unwrap();
        let [min_rad, max_rad] = self.binding.joints()[index].position_limits_rad.unwrap();
        if mode[3] != QUALIFIED_POSITION_MODE {
            return Err(io::Error::new(
                io::ErrorKind::PermissionDenied,
                format!(
                    "ID {id} position_mode {}, required {QUALIFIED_POSITION_MODE}",
                    mode[3],
                ),
            ));
        }
        if eeprom[10] != QUALIFIED_PHASE {
            return Err(io::Error::new(
                io::ErrorKind::PermissionDenied,
                format!("ID {id} phase {}, required {QUALIFIED_PHASE}", eeprom[10],),
            ));
        }
        if eeprom[0] != 1
            || mode[0] != 1
            || low >= high
            || high > 4095
            || !(low..=high).contains(&raw)
            || !(min_rad..=max_rad).contains(&radians(cal, i32::from(raw)))
            || !(1..=cap.max_current_counts).contains(&current)
            || !(1..=cap.max_speed_counts).contains(&speed)
            || settings[0] != u8::from(sample.joint.torque_enabled)
            || sample.joint.alarm
        {
            return Err(denied(
                "mode, limits, caps, status or feedback outside the qualified write envelope",
            ));
        }
        Ok(State {
            position: raw,
            goal,
            goal_at,
            enabled: sample.joint.torque_enabled,
            low,
            high,
        })
    }

    pub(super) fn selected_indices(
        &self,
        scope: Scope,
    ) -> impl Iterator<Item = usize> + Clone + use<> {
        let range = &self.binding.joint_range;
        scope.indices(0..range.len(), range.start)
    }

    pub(super) fn audited_samples(
        &mut self,
        writer: Scope,
        context: Scope,
        deadline: Instant,
    ) -> (Samples, io::Result<Vec<State>>) {
        let observed = writer.union(context);
        let mut readable = observed;
        let offset = self.binding.joint_range.start;
        let mut unavailable = Vec::new();
        for index in self.selected_indices(context) {
            if let Err(fault) = self.identification(index) {
                readable.remove(offset + index);
                unavailable.push((index, (self.binding.joints()[index].id, Err(fault))));
            }
        }
        let mut unavailable = unavailable.into_iter().peekable();
        let mut states = Ok(Vec::with_capacity(self.selected_indices(writer).count()));
        let mut samples = Vec::with_capacity(self.selected_indices(observed).count());
        for group in 0..self.binding.read_groups.len() {
            let (range, bound) = self.binding.read_groups[group].clone();
            let joint_id = |index: usize| self.binding.joints()[index].id;
            let writer_indices = writer.indices(range.clone(), offset);
            let writer_ids: Vec<_> = writer_indices.clone().map(joint_id).collect();
            let context_ids: Vec<_> = context
                .indices(range.clone(), offset)
                .filter(|index| readable.contains(offset + index))
                .map(joint_id)
                .collect();
            let requested = readable.indices(range.clone(), offset);
            let mut shared_ids = Vec::new();
            let requested_ids = if context_ids.is_empty() {
                &writer_ids
            } else if writer_ids.is_empty() {
                &context_ids
            } else {
                shared_ids.extend(requested.clone().map(joint_id));
                &shared_ids
            };

            let settings = if writer_ids.is_empty() {
                Vec::new()
            } else {
                self.group_registers::<MODE_SETTINGS_WIDTH>(
                    &writer_ids,
                    MODE_SETTINGS_REGISTER,
                    bound,
                    deadline,
                )
            };
            let mut context_torque = if context_ids.is_empty() {
                Vec::new()
            } else {
                self.group_registers::<1>(&context_ids, TORQUE_REGISTER, bound, deadline)
            }
            .into_iter();
            let mut writer_settings = settings.iter();
            let torque = requested
                .clone()
                .map(|index| {
                    if writer.contains(offset + index) {
                        let setting = writer_settings.next().unwrap();
                        self.identification(index)?;
                        setting
                            .as_ref()
                            .map(|(bytes, alarm, at)| ([bytes[SETTINGS_OFFSET]], *alarm, *at))
                            .map_err(Clone::clone)
                    } else {
                        context_torque.next().unwrap()
                    }
                })
                .collect();
            let start = samples.len();
            let mut feedback =
                self.read_group_feedback(requested, requested_ids, torque, bound, deadline);
            let indices = observed.indices(range, offset);
            samples.extend(indices.clone().map(|index| {
                if let Some((_, unavailable)) = unavailable.next_if(|(i, _)| *i == index) {
                    unavailable
                } else {
                    feedback.next().unwrap()
                }
            }));
            drop(feedback);
            if writer_ids.is_empty() {
                continue;
            }
            let writer_samples = indices
                .zip(&samples[start..])
                .filter(|(index, _)| writer.contains(offset + index))
                .map(|(_, sample)| sample);
            if writer_samples.clone().any(|(_, result)| result.is_err()) {
                if states.is_ok() {
                    states = Err(io::Error::other("HD1910 fleet feedback incomplete"));
                }
                continue;
            }
            let identity = self.group_registers::<MAX_FLEET_READ_WIDTH>(
                &writer_ids,
                IDENTITY_EEPROM_REGISTER,
                bound,
                deadline,
            );
            for ((index, (identity, settings)), (id, sample)) in writer_indices
                .zip(identity.into_iter().zip(settings))
                .zip(writer_samples)
            {
                let state = (|| {
                    let (identity, identity_alarm, identity_at) =
                        identity.map_err(control_error)?;
                    let (settings, alarm, at) = settings.map_err(control_error)?;
                    let eeprom = healthy(Ok((
                        identity[8..].try_into().unwrap(),
                        identity_alarm,
                        identity_at,
                    )))?;
                    let mode = settings[..4].try_into().unwrap();
                    let settings = (settings[SETTINGS_OFFSET..].try_into().unwrap(), alarm, at);
                    self.validate_state(
                        index,
                        Self::decode_identity(
                            *id,
                            (
                                identity[..6].try_into().unwrap(),
                                identity_alarm,
                                identity_at,
                            ),
                        )
                        .map_err(control_error)?,
                        eeprom,
                        mode,
                        settings,
                        sample.as_ref().unwrap(),
                    )
                })()
                .map_err(|error| io::Error::new(error.kind(), format!("ID {id}: {error}")));
                if let Ok(previous) = &mut states {
                    match state {
                        Ok(state) => previous.push(state),
                        Err(error) => states = Err(error),
                    }
                }
            }
        }
        (samples, states)
    }

    pub(super) fn fleet_states(
        &mut self,
        scope: Scope,
        deadline: Instant,
    ) -> io::Result<Vec<State>> {
        if self.write_profile.is_none() {
            return Err(denied("HD1910 bus has no qualified write profile"));
        }
        self.audited_samples(scope, Scope::EMPTY, deadline).1
    }

    pub(super) fn position_target(&self, index: usize, state: &State, rad: f64) -> io::Result<u16> {
        if !state.enabled {
            return Err(denied("position command requires enabled torque"));
        }
        let motor = &self.binding.motors[index];
        let cal = motor.encoder.as_ref().unwrap();
        let [min_rad, max_rad] = self.binding.joints()[index].position_limits_rad.unwrap();
        let raw_limits = state.low..=state.high;
        let raw = cal
            .position_counts(min_rad..=max_rad, raw_limits.clone(), rad)
            .ok_or_else(|| denied("position exceeds calibrated or EEPROM bounds"))?;
        let Some([lower, upper]) = motor.control_limits_rad else {
            return Ok(raw);
        };
        let control = lower..=upper;
        if !control.contains(&rad) {
            return Err(denied("position exceeds the configured control bounds"));
        }
        cal.controlled_counts(raw, &raw_limits, &control)
            .ok_or_else(|| {
                denied("no encoded position meets the configured control and EEPROM bounds")
            })
    }

    fn sync_write<const N: usize>(
        &mut self,
        address: u8,
        values: impl IntoIterator<Item = (u8, [u8; N])>,
        transmission: &mut Transmission,
        end: Instant,
    ) -> io::Result<()> {
        let bound = self.write_profile.as_ref().unwrap().adoption_bound;
        let cutoff = end
            .checked_sub(bound)
            .ok_or_else(|| io::Error::from(io::ErrorKind::TimedOut))?;
        if Instant::now() >= cutoff {
            return Err(io::ErrorKind::TimedOut.into());
        }
        let mut params = vec![address, N as u8];
        for (id, value) in values {
            params.push(id);
            params.extend_from_slice(&value);
        }
        debug_assert!(params.len() + 2 <= usize::from(u8::MAX));
        let frame = packet(254, 0x83, &params);
        self.send_frame(&frame, self.transfer_deadline(cutoff), transmission)
    }

    pub(super) fn batch_window(
        &self,
        verifies: impl Fn(&Range<usize>) -> bool,
    ) -> io::Result<(Duration, Duration)> {
        let profile = self
            .write_profile
            .as_ref()
            .ok_or_else(|| denied("HD1910 bus has no qualified write profile"))?;
        if self.truncated_output || self.association_fault.is_some() || !self.ambiguous.is_empty() {
            return Err(denied("HD1910 bus requires rebind before ordinary writes"));
        }
        let verification = self
            .binding
            .read_groups
            .iter()
            .filter(|(range, _)| verifies(range))
            .try_fold(Duration::ZERO, |total, (_, bound)| {
                total.checked_add(*bound)
            })
            .ok_or(io::ErrorKind::TimedOut)?;
        Ok((profile.adoption_bound, verification))
    }

    pub(super) fn batch_send_deadline<const N: usize>(
        &self,
        targets: &[(usize, Target<N>)],
        end: Instant,
    ) -> io::Result<Instant> {
        let (adoption, verification) = self.batch_window(|group| {
            let first = targets.partition_point(|(index, _)| *index < group.start);
            let last = targets.partition_point(|(index, _)| *index < group.end);
            targets[first..last]
                .iter()
                .any(|(_, target)| matches!(target, Target::Write(_)))
        })?;
        let send_end = end
            .checked_sub(verification)
            .ok_or(io::ErrorKind::TimedOut)?;
        if send_end.saturating_duration_since(Instant::now()) <= adoption {
            return Err(io::Error::new(
                io::ErrorKind::TimedOut,
                "insufficient budget for HD1910 fleet dispatch and verification",
            ));
        }
        Ok(send_end)
    }

    pub(super) fn write_verified<const N: usize>(
        &mut self,
        address: u8,
        values: &[(usize, Target<N>)],
        end: Instant,
    ) -> Vec<AxisReceipt> {
        let mut changed = Vec::new();
        let mut outcomes: Vec<_> = values
            .iter()
            .enumerate()
            .map(|(index, &(local, target))| {
                let id = self.binding.joints()[local].id;
                match target {
                    Target::AlreadyAt(observed_at) => AxisReceipt {
                        id,
                        transmission: Transmission::NotSent,
                        adoption: Adoption::AlreadySatisfied,
                        observed_at,
                        evidence: format!("register {address} already matches the target"),
                    },
                    Target::Write(bytes) => {
                        changed.push((index, id, bytes));
                        axis_outcome(id, Transmission::NotSent, String::new())
                    }
                }
            })
            .collect();
        if changed.is_empty() {
            return outcomes;
        }
        let send_end = match self.batch_send_deadline(values, end) {
            Ok(end) => end,
            Err(error) => {
                for &(index, _, _) in &changed {
                    outcomes[index].evidence = error.to_string();
                }
                return outcomes;
            }
        };
        let capacity = sync_write_capacity(N);
        let mut failed = false;
        for chunk in changed.chunks(capacity) {
            let mut transmission = Transmission::NotSent;
            let result = if failed {
                Err(io::Error::other("earlier fleet frame failed"))
            } else {
                self.sync_write(
                    address,
                    chunk.iter().map(|&(_, id, bytes)| (id, bytes)),
                    &mut transmission,
                    send_end,
                )
            };
            failed |= result.is_err();
            for &(index, id, _) in chunk {
                let evidence = result.as_ref().err().map_or_else(
                    || format!("register {address} sent; readback unconfirmed"),
                    ToString::to_string,
                );
                outcomes[index] = axis_outcome(id, transmission, evidence);
            }
        }
        if self.truncated_output {
            return outcomes;
        }
        for group in 0..self.binding.read_groups.len() {
            let (range, bound) = self.binding.read_groups[group].clone();
            let sent: Vec<_> = changed
                .iter()
                .filter(|(index, _, _)| {
                    range.contains(&values[*index].0)
                        && outcomes[*index].transmission == Transmission::Sent
                })
                .collect();
            if sent.is_empty() {
                continue;
            }
            let ids: Vec<_> = sent.iter().map(|&&(_, id, _)| id).collect();
            let replies = self.group_registers::<N>(&ids, address, bound, end);
            for (&(index, _, expected), reply) in sent.into_iter().zip(replies) {
                let outcome = &mut outcomes[index];
                match reply {
                    Ok((actual, 0, at)) if actual == expected => {
                        outcome.adoption = Adoption::Adopted;
                        outcome.observed_at = at;
                        outcome.evidence = format!("register {address} read back {actual:02x?}");
                    }
                    Ok((actual, alarm, at)) => {
                        outcome.observed_at = at;
                        outcome.evidence = format!(
                            "register {address} read back {actual:02x?}, status {alarm:#04x}"
                        );
                    }
                    Err(error) => outcome.evidence = error.detail,
                }
            }
        }
        outcomes
    }

    fn verify_torque_off(&mut self, id: u8, end: Instant) -> io::Result<()> {
        let readback_bound = self.write_profile.as_ref().unwrap().revoke_readback_bound;
        let ([value], alarm, _) = self
            .registers_scoped::<1>(id, TORQUE_REGISTER, readback_bound, end, true)
            .map_err(control_error)?;
        if value != 0 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("register 40 is {value}, status {alarm:#04x}"),
            ));
        }
        Ok(())
    }

    pub(super) fn shutdown_fleet_bus(&mut self, scope: Scope, end: Instant) -> io::Result<()> {
        if let Some(error) = &self.association_fault {
            return Err(control_error(error.clone()));
        }
        if self.write_profile.is_none() {
            return Err(denied("HD1910 bus has no qualified write profile"));
        }
        let ids: Vec<_> = self
            .selected_indices(scope)
            .map(|index| self.binding.joints()[index].id)
            .collect();
        let mut failures = Vec::new();
        let mut dispatched = Vec::new();
        for group in ids.chunks(sync_write_capacity(1)) {
            let mut transmission = Transmission::NotSent;
            match self.sync_write(
                TORQUE_REGISTER,
                group.iter().map(|&id| (id, [0])),
                &mut transmission,
                end,
            ) {
                Ok(()) => dispatched.extend_from_slice(group),
                Err(error) => failures.push(format!(
                    "torque-off dispatch {transmission:?} for IDs {group:?}: {error}"
                )),
            }
        }
        for id in dispatched {
            if let Err(error) = self.verify_torque_off(id, end) {
                failures.push(format!("ID {id}: torque-off unconfirmed: {error}"));
            }
        }
        if !failures.is_empty() {
            return Err(io::Error::other(failures.join(", ")));
        }
        Ok(())
    }
}
