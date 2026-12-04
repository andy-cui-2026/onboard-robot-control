// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use onboard_hardware_sdk::gimbal::BodySample;
use onboard_robot_control_board_io::{invalid, monotonic};
use std::{io, time::Duration};

/// Measured extrinsic and timing limits for the paired base source and MCU.
#[derive(Clone, Copy, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BodyConfig {
    pub gimbal_to_base_wxyz: [f32; 4],
    pub maximum_age_ms: u32,
    pub maximum_prediction_ms: u32,
    pub maximum_uncertainty_us: u32,
    pub clock_refresh: Duration,
    pub maximum_clock_drift_ppm: u32,
}

fn unit(q: [f32; 4]) -> bool {
    (q.iter().map(|x| x * x).sum::<f32>() - 1.0).abs() <= 0.001
}

impl BodyConfig {
    pub(super) fn validate(self) -> io::Result<()> {
        if !unit(self.gimbal_to_base_wxyz)
            || !(1..=1000).contains(&self.maximum_age_ms)
            || self.maximum_prediction_ms > self.maximum_age_ms
            || !(1..=self.maximum_age_ms * 1000).contains(&self.maximum_uncertainty_us)
            || self.clock_refresh.is_zero()
            || self.clock_refresh > Duration::from_secs(1)
            || !(1..1_000_000).contains(&self.maximum_clock_drift_ppm)
        {
            return Err(invalid(
                "invalid G474 body mounting or timing qualification",
            ));
        }
        Ok(())
    }

    pub(super) fn reference(self, generation: u64) -> Vec<u8> {
        let mut p = 1u32.to_le_bytes().to_vec();
        p.extend(generation.to_le_bytes());
        for value in self.gimbal_to_base_wxyz {
            p.extend(value.to_le_bytes());
        }
        for value in [
            self.maximum_age_ms,
            self.maximum_prediction_ms,
            self.maximum_uncertainty_us,
        ] {
            p.extend(value.to_le_bytes());
        }
        p
    }

    pub(super) fn remaining(self, stamp: u64, error_us: u32, now: u64) -> Option<Duration> {
        if stamp == 0 || error_us > self.maximum_uncertainty_us {
            return None;
        }
        Duration::from_millis(u64::from(self.maximum_age_ms))
            .checked_sub(Duration::from_nanos(now.checked_sub(stamp)?))?
            .checked_sub(Duration::from_micros(u64::from(error_us)))
            .filter(|v| !v.is_zero())
    }
}

pub(super) fn now_ns() -> io::Result<u64> {
    u64::try_from(monotonic()?.as_nanos()).map_err(|_| invalid("G474 host clock out of range"))
}

pub(super) struct Clock {
    at: u64,
    low: i128,
    high: i128,
}

const MS: i128 = 1_000_000;
const WRAP: i128 = (1i128 << 32) * MS;

fn drift(span_ns: u64, ppm: u32) -> i128 {
    (i128::from(span_ns) * i128::from(ppm) + MS - 1) / MS
}

impl Clock {
    pub(super) fn observe(
        previous: Option<&Self>,
        config: BodyConfig,
        sent: u64,
        received: u64,
        rx: u32,
        tx: u32,
    ) -> io::Result<Self> {
        let span = received
            .checked_sub(sent)
            .filter(|s| *s <= 1_000_000_000)
            .ok_or_else(|| invalid("G474 clock exchange expired"))?;
        let tolerance = drift(span, config.maximum_clock_drift_ppm);
        let elapsed = i128::from(tx.wrapping_sub(rx)) * MS;
        let mut low = i128::from(rx) * MS + elapsed - i128::from(received) - tolerance;
        let mut high = (i128::from(rx) + 1) * MS - i128::from(sent) + tolerance;
        if let Some(old) = previous {
            // Select the nearest 32-bit tick epoch, then intersect independent offset bounds.
            let center_delta = (old.low + old.high - low - high) / 2;
            let turns = (center_delta + WRAP / 2).div_euclid(WRAP);
            let growth = drift(received - old.at, config.maximum_clock_drift_ppm);
            low = (low + turns * WRAP).max(old.low - growth);
            high = (high + turns * WRAP).min(old.high + growth);
        }
        if low > high {
            return Err(invalid("inconsistent G474 clock exchange"));
        }
        Ok(Self {
            at: received,
            low,
            high,
        })
    }

    pub(super) fn current(&self, now: u64, config: BodyConfig) -> bool {
        now >= self.at && u128::from(now - self.at) < config.clock_refresh.as_nanos()
    }

    pub(super) fn packet(
        &self,
        config: BodyConfig,
        sample: BodySample,
        now: u64,
    ) -> io::Result<(Vec<u8>, u32, Duration)> {
        if !self.current(now, config)
            || sample.source_generation == 0
            || !unit(sample.orientation_wxyz)
            || !sample
                .angular_velocity_rad_per_s
                .iter()
                .all(|v| v.is_finite())
        {
            return Err(invalid("invalid G474 fusion sample or expired clock map"));
        }
        let center = self.low + (self.high - self.low) / 2;
        let error = self.high - center
            + drift(
                self.at.abs_diff(sample.source_time_ns),
                config.maximum_clock_drift_ppm,
            )
            + i128::from(sample.uncertainty_ns)
            + MS;
        let error_us = u32::try_from((error + 999) / 1000)
            .map_err(|_| invalid("G474 sample uncertainty overflow"))?;
        let remaining = config
            .remaining(sample.source_time_ns, error_us, now)
            .ok_or_else(|| {
                invalid("G474 fusion sample age or uncertainty exceeds qualification")
            })?;
        let tick = (i128::from(sample.source_time_ns) + center).div_euclid(MS) as u32;
        let mut p = 1u32.to_le_bytes().to_vec();
        p.extend(sample.source_generation.to_le_bytes());
        p.extend(sample.source_time_ns.to_le_bytes());
        p.extend(tick.to_le_bytes());
        p.extend(error_us.to_le_bytes());
        for v in sample
            .orientation_wxyz
            .into_iter()
            .chain(sample.angular_velocity_rad_per_s)
        {
            p.extend(v.to_le_bytes());
        }
        Ok((p, tick, remaining))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mapping_survives_tick_wrap_and_rejects_disjoint_or_expired_evidence() {
        let cfg = BodyConfig {
            gimbal_to_base_wxyz: [1.0, 0.0, 0.0, 0.0],
            maximum_age_ms: 80,
            maximum_prediction_ms: 20,
            maximum_uncertainty_us: 5000,
            clock_refresh: Duration::from_millis(40),
            maximum_clock_drift_ppm: 2000,
        };
        let first = Clock::observe(
            None,
            cfg,
            100_000_000,
            101_000_000,
            u32::MAX - 1,
            u32::MAX - 1,
        )
        .unwrap();
        let next = Clock::observe(Some(&first), cfg, 104_000_000, 105_000_000, 2, 2).unwrap();
        let sample = BodySample {
            source_generation: 7,
            source_time_ns: 105_000_000,
            uncertainty_ns: 1200,
            orientation_wxyz: [1.0, 0.0, 0.0, 0.0],
            angular_velocity_rad_per_s: [0.0; 3],
        };
        let (packet, tick, _) = next.packet(cfg, sample, 106_000_000).unwrap();
        assert_eq!(packet.len(), 56);
        let error = u32::from_le_bytes(packet[24..28].try_into().unwrap());
        assert!((2..=4).contains(&tick));
        assert!((1000..=5000).contains(&error));
        assert!(next.packet(cfg, sample, 150_000_000).is_err());
        assert!(
            next.packet(
                cfg,
                BodySample {
                    source_time_ns: 109_000_000,
                    ..sample
                },
                106_000_000
            )
            .is_err()
        );
        assert!(Clock::observe(Some(&next), cfg, 108_000_000, 109_000_000, 200, 200).is_err());
    }
}
