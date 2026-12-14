// Adaptive fine correction after the 0.3.0 hold. All distances are macOS
// points on the same 1710 × 1112 screen as the other replay tests.
use super::*;

const HALF: [f64; 2] = [854.5, 555.5];
const FAST: f64 = 0.180;
const SLOW: f64 = 2.400;

fn points(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    std::array::from_fn(|i| (a[i] - b[i]) * HALF[i])
}

fn dot(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

#[derive(Default)]
struct Residual {
    filter: Filter,
    last: [f64; 2],
    speed_sq: f64,
    mean: [f64; 2],
}

impl Residual {
    fn reset(filter: Filter) -> Self {
        Self {
            filter,
            ..Self::default()
        }
    }

    fn step(self, goal: [f64; 2], dt: Duration) -> Self {
        self.step_with(goal, dt, |lag| dot(lag, lag) / 0.035_f64.powi(2))
    }

    fn step_with(
        self,
        goal: [f64; 2],
        dt: Duration,
        lag_cost: impl FnOnce([f64; 2]) -> f64,
    ) -> Self {
        let held = self.filter.held;
        let filter = self.filter.step(goal, dt);
        let error = points(goal, held);
        if filter.held != held
            || dt > Duration::from_millis(60)
            || dot(error, error) > 8.0_f64.powi(2)
        {
            return Self::reset(filter);
        }
        if dt.is_zero() {
            return Self { filter, ..self };
        }

        // A flat input becomes trustworthy quickly. With jitter, wait for
        // the two existing smooth estimates to agree instead.
        let seconds = dt.as_secs_f64();
        let speed = std::array::from_fn(|i| (error[i] - self.last[i]) / seconds);
        let gain = 1.0 - (-seconds / 0.025).exp();
        let speed_sq = self.speed_sq + gain * (dot(speed, speed) - self.speed_sq);
        let lag = points(filter.filtered, filter.slow);
        let motion = (speed_sq / 0.4_f64.powi(2)).min(lag_cost(lag));
        let weight = (1.0 - motion).max(0.0);

        let reversed = dot(self.mean, error) < 0.0;
        let tau = if reversed {
            SLOW
        } else {
            SLOW + (FAST - SLOW) * weight
        };
        let alpha = 1.0 - (-seconds / tau).exp();
        let prev = if reversed { [0.0; 2] } else { self.mean };
        let mean = std::array::from_fn(|i| prev[i] + alpha * (weight * error[i] - prev[i]));

        if dot(mean, mean) > 2.0_f64.powi(2) && dot(mean, error) > 0.0 {
            let held =
                std::array::from_fn(|i| between(held[i] + mean[i] / HALF[i], held[i], goal[i]));
            return Self::reset(Filter { held, ..filter });
        }
        Self {
            filter,
            last: error,
            speed_sq,
            mean,
        }
    }
}

fn settled(p: [f64; 2]) -> Filter {
    Filter {
        filtered: p,
        slow: p,
        previous_goal: p,
        held: p,
    }
}

const AT: [f64; 2] = [0.3; 2];
const FRAME: Duration = Duration::from_millis(17);

fn offset_by(dx: f64, dy: f64) -> [f64; 2] {
    [AT[0] + dx / HALF[0], AT[1] + dy / HALF[1]]
}

#[test]
fn a_sustained_small_offset_can_cross_the_vector_threshold() {
    for (goal, delay) in [
        (offset_by(3., 0.), 578),
        (offset_by(-3., 0.), 578),
        (offset_by(2., 2.), 595),
    ] {
        let mut trial = Residual::reset(settled(AT));
        let mut base = trial.filter;
        for ms in (17..=delay).step_by(17) {
            base = base.step(goal, FRAME);
            trial = trial.step(goal, FRAME);
            assert_eq!(base.held, AT);
            assert_eq!(trial.filter.held == AT, ms < delay);
        }
        let remaining = points(goal, trial.filter.held);
        assert!(dot(remaining, remaining) < 1.);
        assert_eq!(trial.mean, [0.; 2]);
        assert_eq!(trial.speed_sq, 0.);
        assert_eq!(
            trial.filter,
            Filter {
                held: trial.filter.held,
                ..base
            }
        );
    }
}

#[test]
fn the_demo_reaches_the_small_button_on_frame_34() {
    let mut trial = Residual::default();
    let mut base = Filter::default();
    for i in 1..190 {
        let u = (f64::from(i - 99) / 5.).clamp(0., 1.);
        let yaw = 6. + 0.03 * (1. - (std::f64::consts::PI * u).cos());
        let goal = target([0.; 2], [yaw, 0.], RANGE);
        base = base.step(goal, FRAME);
        trial = trial.step(goal, FRAME);
        if i >= 100 {
            assert_eq!(screen_point(bounds(), base.held).x, 1128.);
            let x = if i < 133 { 1128. } else { 1130. };
            assert_eq!(
                screen_point(bounds(), trial.filter.held),
                CGPoint::new(x, 556.)
            );
        }
    }
}

#[test]
fn duplicate_timestamps_and_gaps_are_not_evidence() {
    let goal = offset_by(3., 0.);
    let mut trial = Residual::reset(settled(AT));
    for _ in 0..32 {
        trial = trial.step(goal, FRAME);
    }
    let pending = trial.mean;
    assert!(pending[0] > 1.);
    trial = trial.step(goal, Duration::ZERO);
    assert_eq!(trial.mean, pending);
    trial = trial.step(goal, Duration::from_millis(61));
    assert_eq!(trial.mean, [0.; 2]);
    assert_eq!(trial.last, [0.; 2]);
    assert_eq!(trial.step(goal, FRAME).filter.held, AT);
}

#[test]
fn movement_on_either_axis_discards_the_whole_pending_correction() {
    let mut trial = Residual::reset(settled(AT));
    for _ in 0..32 {
        trial = trial.step(offset_by(3., 0.), FRAME);
    }
    assert!(trial.mean[0] > 1.);
    let goal = offset_by(3., 80.);
    let base = trial.filter.step(goal, FRAME);
    assert_ne!(base.held[1], AT[1]);
    trial = trial.step(goal, FRAME);
    assert_eq!(trial.filter, base);
    assert_eq!(trial.mean, [0.; 2]);
    assert_eq!(trial.speed_sq, 0.);
}

#[test]
fn a_reversal_discards_the_old_direction_and_restarts_slowly() {
    let goal = offset_by(-3., 0.);
    let trial = Residual {
        filter: Filter {
            held: AT,
            ..settled(goal)
        },
        last: points(goal, AT),
        mean: [1.95, 0.],
        speed_sq: 0.,
    }
    .step(goal, FRAME);
    assert_eq!(trial.filter.held, AT);
    let expected = -3. * (1. - (-FRAME.as_secs_f64() / SLOW).exp());
    assert!((trial.mean[0] - expected).abs() < 1e-12);
}

#[test]
fn a_diagonal_correction_cannot_pass_the_goal_on_the_short_axis() {
    let goal = offset_by(3.4, 0.2);
    let trial = Residual {
        filter: Filter {
            held: AT,
            ..settled(goal)
        },
        last: points(goal, AT),
        mean: [1.8, 0.78],
        speed_sq: 0.,
    }
    .step(goal, Duration::from_millis(60));
    let [x, y] = trial.filter.held;
    assert!(AT[0] < x && x < goal[0]);
    assert_eq!(y, goal[1]);
}

fn sway_goals(quantize: bool) -> impl Iterator<Item = [f64; 2]> {
    // At 0.2 Hz the head keeps moving while consecutive angle codes repeat.
    let angle = std::f64::consts::FRAC_PI_8;
    (1..=129).map(move |i| {
        let t = f64::from(i) * FRAME.as_secs_f64();
        let shift = 3. * (std::f64::consts::TAU * 0.2 * t).sin();
        let mut goal = offset_by(shift * angle.cos(), shift * angle.sin());
        if quantize {
            let unit = 180. / 32767.;
            for (p, limit) in goal.iter_mut().zip(RANGE) {
                let degrees = *p * (limit - DEAD_ZONE) + DEAD_ZONE;
                *p = axis((degrees / unit).round() * unit, limit);
            }
        }
        goal
    })
}

#[test]
fn quantization_can_turn_the_crest_of_a_sway_into_a_false_stop() {
    let first_exit = |quantize: bool| {
        let mut trial = Residual::reset(settled(AT));
        let mut base = trial.filter;
        let mut exit = None;
        let center = screen_point(bounds(), AT);
        let outside = |p| {
            let pt = screen_point(bounds(), p);
            (pt.x - center.x).hypot(pt.y - center.y) > 2.
        };
        for (i, goal) in (1..).zip(sway_goals(quantize)) {
            base = base.step(goal, FRAME);
            trial = trial.step(goal, FRAME);
            assert!(!outside(base.held));
            if outside(trial.filter.held) {
                exit.get_or_insert(i * 17);
            }
        }
        exit
    };
    assert_eq!(first_exit(false), None);
    assert_eq!(first_exit(true), Some(1445));
}

#[test]
fn compare_residual_on_ninety_tones() {
    let scores = |same_start| {
        sine_sweep(|(i, trial): (usize, Residual), goal, dt| {
            // sine_sweep skips frame zero, leaving 113 warm-up updates.
            let next = if same_start && i < 113 {
                Residual::reset(trial.filter.step(goal, dt))
            } else {
                trial.step(goal, dt)
            };
            let held = next.filter.held;
            ((i + 1, next), held)
        })
    };
    let continuous = scores(false);
    let matched = scores(true);
    println!("experiment/8: {continuous:?}, common start: {matched:?}");
    assert_eq!(continuous, (55, 2284, 90, 69.));
    assert_eq!(matched, (42, 2345, 90, 69.));
}

#[path = "quantized.rs"]
mod quantized;
