// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use crate::{FleetStopTime, invalid};
use serde::{Deserialize, Serialize};
use std::{
    io,
    time::{Duration, Instant},
};

/// Required coverage of qualified torque-off Fleet samples.
#[derive(Clone, Copy, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct FleetStopConfirmation {
    pub minimum_duration: Duration,
    pub max_sample_gap: Duration,
    /// Absolute window measured once at acceptance of an explicit Cancel retry.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cancel_settlement_max_wait: Option<Duration>,
}

impl FleetStopConfirmation {
    pub fn validate(self, protection_budget: Duration, sample_span: Duration) -> io::Result<()> {
        self.validate_window(protection_budget, sample_span)?;
        if self.cancel_settlement_max_wait.is_some_and(|wait| {
            Instant::now().checked_add(wait).is_none()
                || self.validate_window(wait, sample_span).is_err()
        }) {
            return Err(invalid("invalid explicit Cancel settlement window"));
        }
        Ok(())
    }

    fn validate_window(self, budget: Duration, sample_span: Duration) -> io::Result<()> {
        if self.minimum_duration.is_zero()
            || self.minimum_duration >= budget
            || self.max_sample_gap.is_zero()
            || sample_span.is_zero()
        {
            return Err(invalid("invalid Fleet stop confirmation window"));
        }
        let span = sample_span.as_nanos();
        let gap = self.max_sample_gap.as_nanos();
        let required_intervals = self.minimum_duration.as_nanos().div_ceil(gap);
        // Reads start at least one sample span apart. Each follow-up must
        // leave strictly more than one sample span before the deadline.
        let max_samples = (budget.as_nanos() - 1) / span;
        let mut max_intervals = max_samples.saturating_sub(1);
        // The first sample precedes the second read. Across k intervals,
        // the elapsed host time is at least (k - 1) * span and at most k * gap.
        if span > gap {
            max_intervals = max_intervals.min(span / (span - gap));
        }
        if required_intervals > max_intervals {
            return Err(invalid("invalid Fleet stop confirmation window"));
        }
        Ok(())
    }
}

#[derive(Clone, Copy)]
pub(super) struct StopSample {
    pub earliest: Instant,
    pub latest: Instant,
    pub time: FleetStopTime,
}

impl StopSample {
    fn separation(self, prior: Self) -> io::Result<(Duration, Duration)> {
        if self.earliest <= prior.latest {
            return Err(invalid("Fleet stop feedback did not advance"));
        }
        let elapsed = self.earliest - prior.latest;
        let host_gap = self.latest - prior.earliest;
        match (self.time, prior.time) {
            (FleetStopTime::HostObservations, FleetStopTime::HostObservations) => {
                Ok((elapsed, host_gap))
            }
            (FleetStopTime::Physical(current), FleetStopTime::Physical(previous))
                if current > previous =>
            {
                let elapsed = current - previous;
                Ok((elapsed, host_gap.max(elapsed)))
            }
            _ => Err(invalid("Fleet stop source time did not advance")),
        }
    }
}

#[derive(Default)]
pub(super) struct StopWindow {
    first: Option<StopSample>,
    last: Option<StopSample>,
}

impl StopWindow {
    pub(super) fn observe(
        &mut self,
        sample: StopSample,
        stopped: bool,
        limits: FleetStopConfirmation,
    ) -> io::Result<bool> {
        let gap = self
            .last
            .map(|prior| sample.separation(prior).map(|(_, gap)| gap))
            .transpose()?;
        self.last = Some(sample);
        if !stopped {
            self.first = None;
            return Ok(false);
        }
        if gap.is_some_and(|gap| gap > limits.max_sample_gap) {
            self.first = None;
        }
        if let Some(first) = self.first {
            let (elapsed, _) = sample.separation(first)?;
            return Ok(elapsed >= limits.minimum_duration);
        }
        self.first = Some(sample);
        Ok(false)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(origin: Instant, host_ms: u64, source_ms: u64) -> StopSample {
        let time = origin + Duration::from_millis(host_ms);
        StopSample {
            earliest: time,
            latest: time,
            time: FleetStopTime::Physical(Duration::from_millis(source_ms)),
        }
    }

    fn limits() -> FleetStopConfirmation {
        FleetStopConfirmation {
            minimum_duration: Duration::from_millis(10),
            max_sample_gap: Duration::from_millis(8),
            cancel_settlement_max_wait: None,
        }
    }

    #[test]
    fn cancel_settlement_budget_must_fit_the_same_stop_read_cadence() {
        let mut limits = FleetStopConfirmation {
            minimum_duration: Duration::from_millis(3),
            max_sample_gap: Duration::from_millis(90),
            cancel_settlement_max_wait: Some(Duration::from_millis(4)),
        };
        let protection = Duration::from_millis(200);
        let span = Duration::from_millis(5);
        assert_eq!(
            limits.validate(protection, span).unwrap_err().to_string(),
            "invalid explicit Cancel settlement window"
        );
        limits.cancel_settlement_max_wait = Some(Duration::from_millis(750));
        limits.validate(protection, span).unwrap();
    }

    #[test]
    fn host_time_does_not_replace_source_progress() {
        let origin = Instant::now();
        let mut window = StopWindow::default();
        assert!(
            !window
                .observe(sample(origin, 0, 0), true, limits())
                .unwrap()
        );
        assert!(
            !window
                .observe(sample(origin, 8, 5), true, limits())
                .unwrap()
        );
        assert!(
            window
                .observe(sample(origin, 16, 10), true, limits())
                .unwrap()
        );
        assert!(
            window
                .observe(sample(origin, 20, 10), true, limits())
                .is_err()
        );
    }

    #[test]
    fn moving_and_gaps_require_a_new_full_window() {
        let origin = Instant::now();
        let mut window = StopWindow::default();
        for (wall, physical, stopped) in [
            (0, 0, true),
            (5, 5, false),
            (10, 10, true),
            (20, 15, true),
            (25, 20, true),
        ] {
            assert!(
                !window
                    .observe(sample(origin, wall, physical), stopped, limits())
                    .unwrap()
            );
        }
        assert!(
            window
                .observe(sample(origin, 30, 25), true, limits())
                .unwrap()
        );
    }

    #[test]
    fn host_feedback_uses_conservative_observation_endpoints() {
        let origin = Instant::now();
        let host = |earliest, latest| StopSample {
            earliest: origin + Duration::from_millis(earliest),
            latest: origin + Duration::from_millis(latest),
            time: FleetStopTime::HostObservations,
        };
        let mut window = StopWindow::default();
        assert!(!window.observe(host(0, 2), true, limits()).unwrap());
        assert!(!window.observe(host(6, 7), true, limits()).unwrap());
        assert!(window.observe(host(12, 13), true, limits()).unwrap());
        assert!(window.observe(host(13, 14), true, limits()).is_err());
    }
}
