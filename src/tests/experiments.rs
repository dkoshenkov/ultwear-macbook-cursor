// Test-only alternatives. No CLI switch or change to the production filter.
use super::*;

const STANDARD: f64 = 0.0045;
const ADAPTIVE: [f64; 2] = [0.003, 0.0055];

#[derive(Default)]
struct Adaptive {
    filter: Filter,
    noise: [f64; 2],
}

impl Adaptive {
    fn step(self, goal: [f64; 2], dt: Duration, [quiet, ceiling]: [f64; 2]) -> Self {
        let weight = 1.0 - (-dt.as_secs_f64() / 0.200).exp();
        let noise = std::array::from_fn(|i| {
            let change = (goal[i] - self.filter.previous_goal[i]).abs();
            if change > 0.020 || dt > Duration::from_millis(60) {
                return STANDARD / 2.5;
            }
            self.noise[i] + weight * (change.min(0.012) - self.noise[i])
        });

        let mut filter = self.filter.step(goal, dt);
        // Replay only the hold decision with a different threshold.
        filter.held = std::array::from_fn(|i| {
            let limit = if noise[i] <= 0.00025 {
                quiet
            } else {
                (2.5 * noise[i]).clamp(STANDARD, ceiling)
            };
            let z = compensate(
                filter.filtered[i],
                filter.slow[i],
                self.filter.previous_goal[i],
                goal[i],
            );
            let p = self.filter.held[i];
            let taper = 0.5 * z.abs().min(1.0 - z.abs());
            let confirmed = between(z, p, goal[i]);
            if (confirmed - p).abs() <= limit.min(taper) {
                return p;
            }
            let band = 0.012_f64.min(taper).min(0.5 * (goal[i] - z).abs());
            p.clamp(confirmed - band, confirmed + band)
        });
        Self { filter, noise }
    }
}

#[test]
fn fixed_limits_reproduce_the_shipping_filter_on_both_axes() {
    let mut baseline = Filter::default();
    let mut trial = Adaptive::default();
    for i in 0..2000 {
        let t = f64::from(i) * 0.017;
        let goal = [(2.0 * t).sin(), (0.7 * t).cos()];
        let dt = Duration::from_millis([0, 17, 20, 61][i as usize % 4]);
        baseline = baseline.step(goal, dt);
        trial = trial.step(goal, dt, [STANDARD; 2]);
        assert_eq!(trial.filter, baseline);
    }
}

#[test]
fn lowering_the_quiet_threshold_allows_a_small_adjustment() {
    let moved_after = |limits| {
        let mut trial = Adaptive::default();
        for i in 1..190 {
            let yaw = if i < 100 { 6.0 } else { 6.06 };
            let goal = target([0.; 2], [yaw, 0.], RANGE);
            let before = trial.filter.held;
            trial = trial.step(goal, Duration::from_millis(17), limits);
            if i >= 100
                && screen_point(bounds(), before) != screen_point(bounds(), trial.filter.held)
            {
                return Some((i - 99) * 17);
            }
        }
        None
    };
    assert_eq!(moved_after([STANDARD; 2]), None);
    assert_eq!(moved_after([STANDARD, ADAPTIVE[1]]), None);
    assert_eq!(moved_after([ADAPTIVE[0], STANDARD]), Some(408));
    assert_eq!(moved_after(ADAPTIVE), Some(408));
}

// Return stationary trials, total travel, trials reaching half a small step,
// and median response time (ms) among those trials. No hardware is involved.
fn sine_sweep<S: Default>(
    step: impl Fn(S, [f64; 2], Duration) -> (S, [f64; 2]),
) -> (usize, u32, usize, f64) {
    const HZ: f64 = 57.2;
    const N: usize = 114;
    let ms = |i: usize| (i as f64 * 1000.0 / HZ).round() as u64;
    let x = |p| screen_point(bounds(), p).x as i32;
    let goal = |yaw| target([0.; 2], [yaw, 0.], RANGE);
    let mut stationary = 0;
    let mut total = 0;
    let mut delays = Vec::new();
    for yaw in [1., 3., 6., 9., 12., 17.] {
        for amplitude in [0.14, 0.20, 0.28] {
            for hz in [4., 6., 8., 10., 12.] {
                // Three intervals: settle, add a tone, then optionally add a step.
                let play = |adjustment| {
                    let mut state = S::default();
                    let mut positions = [0; 3 * N];
                    for (i, p) in positions.iter_mut().enumerate().skip(1) {
                        let phase = std::f64::consts::TAU * hz * i.saturating_sub(N) as f64 / HZ;
                        let offset = if i >= 2 * N { adjustment } else { 0. };
                        let input = goal(yaw + amplitude * phase.sin() + offset);
                        let dt = Duration::from_millis(ms(i) - ms(i - 1));
                        let (next, held) = step(state, input, dt);
                        state = next;
                        *p = x(held);
                    }
                    positions
                };
                let fixed = play(0.);
                let travel: u32 = fixed[N - 1..2 * N]
                    .windows(2)
                    .map(|p| p[0].abs_diff(p[1]))
                    .sum();
                stationary += usize::from(travel == 0);
                total += travel;

                // Compare paired runs so the tone alone cannot register as a response.
                let shifted = play(0.1);
                let distance = x(goal(yaw + 0.1)) - x(goal(yaw));
                let halfway = |i: usize| 2 * (shifted[i] - fixed[i]) >= distance;
                if let Some(i) = (2 * N..3 * N - 2).find(|&i| (i..i + 3).all(halfway)) {
                    delays.push(ms(i) - ms(2 * N - 1));
                }
            }
        }
    }
    delays.sort_unstable();
    let n = delays.len();
    assert!(n > 0);
    let median = (delays[(n - 1) / 2] + delays[n / 2]) as f64 / 2.0;
    (stationary, total, n, median)
}

#[test]
fn compare_adaptive_hold_on_ninety_tones() {
    let baseline = sine_sweep(|f: Filter, goal, dt| {
        let next = f.step(goal, dt);
        (next, next.held)
    });
    let adaptive = sine_sweep(|f: Adaptive, goal, dt| {
        let next = f.step(goal, dt, ADAPTIVE);
        let held = next.filter.held;
        (next, held)
    });
    println!(
        "(stationary, travel, reached, median ms) 0.3.0 {baseline:?}, experiment/1 {adaptive:?}"
    );
    assert_eq!(baseline, (42, 2345, 90, 69.));
    assert_eq!(adaptive, (49, 1394, 85, 87.));
}

#[path = "spectral.rs"]
mod spectral;

#[path = "fine_aim.rs"]
mod fine_aim;

#[path = "angular_rate.rs"]
mod angular_rate;

#[path = "complementary.rs"]
mod complementary;

#[path = "residual.rs"]
mod residual;
