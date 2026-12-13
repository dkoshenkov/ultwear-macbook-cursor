// experiment/5. Estimate the relative sensor delay, then fuse orientation
// and angular velocity without waiting for future reports.
use super::*;

const LIMIT: f64 = 0.01; // Degrees. Less than half a point on the test screen.
const MAX_GAP: Duration = Duration::from_millis(60);

#[derive(Clone, Copy, Default)]
struct Interval {
    delta: [f64; 2],
    seconds: f64,
}

impl Interval {
    fn residual(self, rate: [f64; 2]) -> [f64; 2] {
        std::array::from_fn(|i| self.seconds * rate[i] - self.delta[i])
    }
}

#[derive(Default)]
struct Scores {
    error: [f64; 3],
    energy: [f64; 3],
    comparisons: u8,
}

fn squared_length([x, y]: [f64; 2]) -> f64 {
    x * x + y * y
}

impl Scores {
    fn step(self, intervals: [Interval; 3], rate: [f64; 2]) -> Self {
        let keep = (-intervals[0].seconds / 0.250).exp();
        let mix = |old: f64, new: f64| keep * old + (1.0 - keep) * new;
        let error = std::array::from_fn(|i| {
            mix(self.error[i], squared_length(intervals[i].residual(rate)))
        });
        let energy = std::array::from_fn(|i| {
            let Interval { delta, seconds } = intervals[i];
            let power = squared_length(delta) + squared_length(rate) * seconds * seconds;
            mix(self.energy[i], power)
        });
        Self {
            error,
            energy,
            comparisons: self.comparisons.saturating_add(1),
        }
    }

    fn delay(&self) -> Option<usize> {
        if self.comparisons < 4 {
            return None;
        }
        let cost: [f64; 3] = std::array::from_fn(|i| self.error[i] / self.energy[i].max(1e-20));
        let mut order = [0, 1, 2];
        order.sort_unstable_by(|&a, &b| cost[a].total_cmp(&cost[b]));
        let [best, second, _] = order;
        // A tie during uniform motion gives no information about the delay.
        (self.energy[best] >= 0.005_f64.powi(2)
            && cost[best] < 0.20
            && cost[best] < 0.8 * cost[second])
            .then_some(best)
    }
}

#[derive(Default)]
struct Fusion {
    previous: Option<[f64; 2]>,
    rate: [f64; 2],
    history: [Interval; 2],
    scores: Scores,
    lag: Option<usize>,
    aligned: [f64; 2],
    correction: [f64; 2],
}

impl Fusion {
    fn step(self, angles: [f64; 2], rate: [f64; 2], step: Duration) -> Self {
        let mut next = Self {
            previous: Some(angles),
            rate,
            ..Self::default()
        };
        let Some(last) = self.previous else {
            return next;
        };
        if step.is_zero() || step > MAX_GAP {
            return next;
        }
        let current = Interval {
            delta: [wrap(angles[0] - last[0]), angles[1] - last[1]],
            seconds: step.as_secs_f64(),
        };
        let [one, two] = self.history;
        next.history = [current, one];
        if two.seconds == 0.0 {
            return next;
        }

        // Match the trapezoidal gyro integral to one of three past angle changes.
        let intervals = [current, one, two];
        let mean = std::array::from_fn(|i| (rate[i] + self.rate[i]) * 0.5);
        next.scores = self.scores.step(intervals, mean);
        next.lag = next.scores.delay();
        let Some(d) = next.lag else { return next };

        // Complementary filter in error coordinates at the matched time.
        // On a lag change the old error belongs to a different interval.
        let prior = if self.lag == next.lag {
            self.aligned
        } else {
            [0.; 2]
        };
        let decay = (-intervals[d].seconds / 0.040).exp();
        let residual = intervals[d].residual(mean);
        next.aligned =
            std::array::from_fn(|i| (decay * (prior[i] + residual[i])).clamp(-LIMIT, LIMIT));

        // Bridge the remaining intervals at the latest rate. Longer projections
        // get less weight. Only the aligned error carries into the next frame.
        let weight = 1.0 / ((d + 1) * (d + 1)) as f64;
        next.correction = std::array::from_fn(|i| {
            let recent: f64 = intervals[..d]
                .iter()
                .map(|r| r.seconds * rate[i] - r.delta[i])
                .sum();
            (weight * (next.aligned[i] + recent)).clamp(-LIMIT, LIMIT)
        });
        next
    }
}

// Counts are local report numbers, not the HID discontinuity byte.
// Approximate consecutive HID intervals by the requested period, even when
// the host sees a batch. Simulated trials have their own sampling clock.
fn sensor_step(elapsed: Duration, counts: Option<(u64, u64)>) -> Duration {
    match counts {
        Some((last, now)) if now.checked_sub(last) != Some(1) || elapsed > MAX_GAP => {
            Duration::ZERO
        }
        Some(_) => Duration::from_secs_f64(0.010 + 0.090 * 5.0 / 63.0),
        None => elapsed,
    }
}

#[derive(Default)]
struct FusionFilter {
    filter: Filter,
    mix: Fusion,
}

impl FusionFilter {
    // Relative angles in degrees, right and down. Same empirical axes as experiment/4.
    fn step(self, angles: [f64; 2], [wx, _, wz]: [i16; 3], dt: Duration, sample: Duration) -> Self {
        let rate = [wx, wz].map(|r| (f64::from(r) * 32.0 / 32767.0).to_degrees());
        let mix = self.mix.step(angles, rate, sample);
        let [x, y]: [f64; 2] = std::array::from_fn(|i| angles[i] + mix.correction[i]);
        let goal = target([0.; 2], [x, -y], RANGE);
        Self {
            filter: self.filter.step(goal, dt),
            mix,
        }
    }
}

#[test]
fn varying_rates_identify_each_delay_on_either_axis() {
    // Piecewise linear speeds make the trapezoidal integral exact.
    let rates = [0., 4., 1., -3., -2., 2., 7., 2., -1., 2., 1.];
    let dt = Duration::from_millis(20);
    for axis in 0..2 {
        for delay in 0..=2 {
            let mut state = Fusion::default();
            let mut pos = [0.; 2];
            for i in 0..rates.len() {
                if i > 0 {
                    pos[axis] += 0.01 * (rates[i] + rates[i - 1]);
                }
                let mut rate = [0.; 2];
                rate[axis] = rates[i.saturating_sub(delay)];
                state = state.step(pos, rate, dt);
                assert!(state.correction.iter().all(|v| v.abs() <= LIMIT));
                if i < 6 {
                    assert_eq!(state.lag, None);
                }
            }
            assert_eq!(state.lag, Some(delay));
            assert!(state.aligned[axis].abs() < 1e-12);
            // The last two displacements are 0.01 and 0.03 degrees.
            // At lags 1 and 2 the latest known rates are 2 and -1 deg/s.
            let expected = [0., (0.04 - 0.03) / 4., (-0.04 - 0.01 - 0.03) / 9.];
            assert!((state.correction[axis] - expected[delay]).abs() < 1e-12);
            assert_eq!(state.correction[1 - axis], 0.);
        }
    }
}

#[test]
fn stationary_or_uniform_motion_cannot_reveal_delay() {
    let dt = Duration::from_millis(20);
    for step in [0., 0.125] {
        let mut base = Filter::default();
        let mut trial = FusionFilter::default();
        let rate = [model_rate(step, dt), 0, 0];
        for i in 0..300 {
            let angles = [6. + step * f64::from(i), 0.];
            base = base.step(target([0.; 2], angles, RANGE), dt);
            trial = trial.step(angles, rate, dt, dt);
            assert_eq!(trial.mix.lag, None);
            assert_eq!(trial.mix.correction, [0.; 2]);
            assert_eq!(trial.filter, base);
        }
    }
}

#[test]
fn aligned_error_decays_and_projection_is_bounded() {
    let mut state = Fusion::default();
    let dt = Duration::from_millis(20);
    // A small positive angle error at rest produces a negative correction.
    let mut angle = 0.;
    let mut last = 0.;
    for rate in [0., 4., 8., 0., -4., -8., 0., 0.] {
        angle += (rate + last) * 0.01;
        state = state.step([angle, 0.], [rate, 0.], dt);
        last = rate;
    }
    assert_eq!(state.lag, Some(0));
    state = state.step([angle + 0.008, 0.], [0.; 2], dt);
    assert!((state.correction[0] + 0.008 * (-0.5_f64).exp()).abs() < 1e-12);
    state = state.step([angle + 0.008, 0.], [0.; 2], dt);
    assert!((state.correction[0] + 0.008 * (-1.0_f64).exp()).abs() < 1e-12);
    state = state.step([angle + 0.038, 0.], [0.; 2], dt);
    assert_eq!(state.correction[0], -LIMIT);
    // If neither sensor agrees with the other, discard even a saturated error.
    state = state.step([angle + 12., 0.], [0., 500.], dt);
    assert_eq!(state.lag, None);
    assert_eq!(state.correction, [0.; 2]);
    assert_eq!(state.aligned, [0.; 2]);
}

#[test]
fn report_gaps_reset_the_estimate_and_wrapping_preserves_small_turns() {
    let dt = Duration::from_millis(17);
    let sample = sensor_step(Duration::ZERO, Some((5, 6)));
    assert_eq!(sample.as_micros(), 17142);
    assert_eq!(sensor_step(dt, None), dt);
    let initial = || {
        Fusion::default()
            .step([179.9, 0.], [0.; 2], dt)
            .step([-179.9, 0.], [0.; 2], dt)
    };
    assert!((initial().history[0].delta[0] - 0.2).abs() < 1e-10);
    for step in [
        sensor_step(dt, Some((4, 6))),
        sensor_step(dt, Some((4, 4))),
        sensor_step(Duration::from_millis(61), Some((4, 5))),
        Duration::from_millis(61),
    ] {
        let mut old = initial();
        old.scores.comparisons = 8;
        old.lag = Some(1);
        old.aligned = [LIMIT; 2];
        let next = old.step([0.; 2], [0.; 2], step);
        assert_eq!(next.lag, None);
        assert_eq!(next.scores.comparisons, 0);
        assert_eq!(next.history[0].seconds, 0.);
        assert_eq!(next.aligned, [0.; 2]);
    }
}

fn model_rate(change: f64, dt: Duration) -> i16 {
    (change.to_radians() / dt.as_secs_f64() * 32767. / 32.).round() as i16
}

#[test]
fn compare_fusion_on_ninety_tones() {
    let scores = sine_sweep(|f: FusionFilter, g, dt| {
        // The entire horizontal test lies outside the central dead zone.
        let yaw = g[0] * (RANGE[0] - DEAD_ZONE) + DEAD_ZONE;
        let change = f.mix.previous.map_or(0., |prev| yaw - prev[0]);
        let next = f.step([yaw, 0.], [model_rate(change, dt), 0, 0], dt, dt);
        let held = next.filter.held;
        (next, held)
    });
    println!("(stationary, travel, reached, median ms) experiment/5 {scores:?}");
    assert_eq!(scores, (42, 2349, 90, 69.));
}

#[test]
fn vertical_sway_can_move_one_point_past_the_target_radius() {
    // The target stays at (1128, 740). Synthesize a 3.5 point oscillation
    // starting at 60 degrees of phase, then measure every report after 2 s.
    let dt = Duration::from_millis(17);
    let mut base = Filter::default();
    let mut trial = FusionFilter::default();
    let mut misses = Vec::new();
    for ms in (0..7000).step_by(17) {
        let dy = if ms < 2000 {
            0.
        } else {
            let cycles = 1. / 6. + 0.5 * f64::from(ms - 2000) / 1000.;
            3.5 * (std::f64::consts::TAU * cycles).sin()
        };
        let yaw = (1128. / 854.5 - 1.) * (RANGE[0] - DEAD_ZONE) + DEAD_ZONE;
        let down = ((740. + dy) / 555.5 - 1.) * (RANGE[1] - DEAD_ZONE) + DEAD_ZONE;
        if ms == 0 {
            trial.mix.previous = Some([yaw, down]);
            continue;
        }
        let wz = model_rate(down - trial.mix.previous.unwrap()[1], dt);
        base = base.step(target([0.; 2], [yaw, -down], RANGE), dt);
        trial = trial.step([yaw, down], [0, 0, wz], dt, dt);
        if ms >= 2000 {
            assert!((screen_point(bounds(), base.held).y - 740.).abs() <= 2.);
            if (screen_point(bounds(), trial.filter.held).y - 740.).abs() > 2. {
                misses.push(ms);
            }
        }
    }
    assert_eq!(misses, (6188..6800).step_by(17).collect::<Vec<_>>());
}

#[path = "weighted.rs"]
mod weighted;
