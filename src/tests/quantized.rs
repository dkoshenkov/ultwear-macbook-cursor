// A run of identical angle codes is ambiguous near the crest of a sway.
// Require a recent approach before allowing the experiment/8 correction.
use super::*;

const SHORT: f64 = 0.035;
const SPAN: f64 = 0.090;
const WINDOW: Duration = Duration::from_millis(650);

// One nominal rotation code in screen points, away from center and edges.
// The full rotation vector does not give a uniform yaw/pitch grid.
const fn quantum(i: usize) -> f64 {
    HALF[i] * 180.0 / 32767.0 / (RANGE[i] - DEAD_ZONE)
}

fn lag_cost(lag: [f64; 2]) -> f64 {
    let scaled = std::array::from_fn(|i| lag[i] / (0.4 * quantum(i)));
    dot(scaled, scaled)
}

#[derive(Default)]
struct Approach {
    short: [f64; 2],
    long: [f64; 2],
    velocity: [f64; 2],
    age: Duration,
}

impl Approach {
    fn step(self, delta: [f64; 2], dt: Duration) -> Self {
        self.advance(delta, dt, [quantum(0), quantum(1)], 3.)
    }

    fn advance(self, delta: [f64; 2], dt: Duration, width: [f64; 2], threshold: f64) -> Self {
        // Store the distance from the input to each exponential average.
        let update = |lag: [f64; 2], tau: f64| {
            let decay = (-dt.as_secs_f64() / tau).exp();
            std::array::from_fn(|i| (lag[i] + delta[i]) * decay)
        };
        let short = update(self.short, SHORT);
        let long = update(self.long, SHORT + SPAN);
        let speed = std::array::from_fn(|i| {
            let change = long[i] - short[i];
            change.signum() * (change.abs() - width[i]).max(0.0) / SPAN
        });
        let (velocity, age) = if dot(speed, speed) > threshold.powi(2) {
            (speed, Duration::ZERO)
        } else {
            (self.velocity, self.age.saturating_add(dt))
        };
        Self {
            short,
            long,
            velocity,
            age,
        }
    }

    fn supports(&self, error: [f64; 2]) -> bool {
        let v = self.velocity;
        self.age <= WINDOW && dot(v, error) > 0.5 * (dot(error, error) * dot(v, v)).sqrt()
    }
}

#[derive(Default)]
struct Quantized {
    pending: Residual,
    approach: Approach,
}

impl Quantized {
    fn reset(filter: Filter) -> Self {
        Self {
            pending: Residual::reset(filter),
            ..Self::default()
        }
    }

    fn step(self, goal: [f64; 2], dt: Duration) -> Self {
        let filter = self.pending.filter;
        if dt > Duration::from_millis(60) {
            return Self::reset(filter.step(goal, dt));
        }
        let approach = if dt.is_zero() {
            self.approach
        } else {
            self.approach.step(points(goal, filter.previous_goal), dt)
        };
        let pending = if dt.is_zero() || approach.supports(points(goal, filter.held)) {
            self.pending.step_with(goal, dt, lag_cost)
        } else {
            Residual::reset(filter.step(goal, dt))
        };
        if pending.filter.held != filter.held {
            return Self::reset(pending.filter);
        }
        Self { pending, approach }
    }
}

#[test]
fn one_code_cannot_arm_a_correction_on_either_axis() {
    for sign in [-1., 1.] {
        let delta = [sign * quantum(0), sign * quantum(1)];
        let mut approach = Approach::default();
        for i in 0..60 {
            approach = approach.step(if i == 0 { delta } else { [0.; 2] }, FRAME);
            assert_eq!(approach.velocity, [0.; 2]);
            assert!(!approach.supports(delta));
        }
    }
}

#[test]
fn a_static_residual_without_an_approach_stays_held() {
    let goal = offset_by(3., 0.);
    let filter = Filter {
        held: AT,
        ..settled(goal)
    };
    let mut trial = Quantized::reset(filter);
    let mut old = Residual::reset(filter);
    for _ in 0..120 {
        trial = trial.step(goal, FRAME);
        old = old.step(goal, FRAME);
    }
    assert_eq!(trial.pending.filter.held, AT);
    assert_ne!(old.filter.held, AT);
}

#[test]
fn the_approach_must_still_be_recent_and_in_the_right_direction() {
    let last = Approach {
        age: WINDOW,
        velocity: [0., -5.],
        ..Approach::default()
    };
    assert!(last.supports([1., -1.]));
    assert!(!last.supports([0., 1.]));
    assert!(!last.supports([2., -1.]));
    assert!(!last.supports([0., 0.]));
    assert!(
        !last
            .step([0.; 2], Duration::from_millis(1))
            .supports([0., -1.])
    );
}

#[test]
fn time_gaps_and_normal_motion_clear_the_approach_on_both_axes() {
    let goal = offset_by(-3., 0.);
    for (next, dt) in [
        (goal, Duration::from_millis(61)),
        (offset_by(-3., 80.), FRAME),
    ] {
        let mut t = Quantized::reset(settled(AT));
        for _ in 0..32 {
            t = t.step(goal, FRAME);
        }
        assert!(t.pending.mean[0] < -1.);
        let before = (t.approach.age, t.pending.mean);
        t = t.step(goal, Duration::ZERO);
        assert_eq!((t.approach.age, t.pending.mean), before);
        let base = t.pending.filter.step(next, dt);
        t = t.step(next, dt);
        assert_eq!(t.pending.filter, base);
        assert_eq!(t.pending.mean, [0.; 2]);
        assert_eq!(t.approach.velocity, [0.; 2]);
        assert_eq!(t.approach.short, [0.; 2]);
        assert_eq!(t.approach.long, [0.; 2]);
    }
}

#[test]
fn the_demo_corrects_once_on_frame_35_and_clears_the_approach() {
    let mut trial = Quantized::default();
    for i in 1..190 {
        let u = (f64::from(i - 99) / 5.).clamp(0., 1.);
        let yaw = 6. + 0.03 * (1. - (std::f64::consts::PI * u).cos());
        trial = trial.step(target([0.; 2], [yaw, 0.], RANGE), FRAME);
        if i >= 100 {
            let x = if i < 134 { 1128. } else { 1130. };
            assert_eq!(
                screen_point(bounds(), trial.pending.filter.held),
                CGPoint::new(x, 556.)
            );
        }
        if i == 134 {
            assert_eq!(trial.pending.mean, [0.; 2]);
            assert_eq!(trial.approach.velocity, [0.; 2]);
        }
    }
}

// q = rotation about -Z followed in local coordinates by roll about Y.
// Quantize the rotation vector before recovering yaw and pitch via direction().
fn rotation_sample(yaw: f64, roll: f64) -> [i16; 6] {
    let (a, b) = (yaw.to_radians() / 2.).sin_cos();
    let (s, c) = (roll.to_radians() / 2.).sin_cos();
    let xyz = [a * s, b * s, -a * c];
    let norm = xyz[0].hypot(xyz[1]).hypot(xyz[2]);
    let angle = 2. * norm.atan2(b * c);
    let [x, y, z] = xyz.map(|v| (v * angle.to_degrees() / norm * 32767. / 180.).round() as i16);
    [x, y, z, 0, 0, 0]
}

fn roll_scene(amplitude: f64) -> impl Iterator<Item = (i32, [i16; 6])> {
    use std::f64::consts::{PI, TAU};
    (1..190).map(move |i| {
        let ms = (i - 99_i32).max(0) * 17;
        let yaw = 6. + 0.03 * (1. - (PI * (f64::from(ms) / 85.).min(1.)).cos());
        let roll = 5. + amplitude * (TAU * 0.38 * f64::from(ms) / 1000.).sin();
        (ms, rotation_sample(yaw, roll))
    })
}

#[test]
fn changing_roll_alone_can_prevent_the_same_small_correction() {
    for (amplitude, first_hit) in [(0., Some(646)), (2.4, None)] {
        let mut trial = Quantized::default();
        let mut base = Filter::default();
        let mut hit = None;
        let mut peak = 0_f64;
        for (ms, raw) in roll_scene(amplitude) {
            let goal = target([0.; 2], direction(raw), RANGE);
            trial = trial.step(goal, FRAME);
            base = base.step(goal, FRAME);
            if ms > 0 {
                assert_eq!(screen_point(bounds(), base.held).x, 1128.);
                peak = peak.max(dot(trial.pending.mean, trial.pending.mean).sqrt());
                let p = screen_point(bounds(), trial.pending.filter.held);
                if (p.x - 1131.).hypot(p.y - 556.) <= 2. {
                    hit.get_or_insert(ms);
                }
            }
        }
        assert_eq!(hit, first_hit);
        if first_hit.is_none() {
            assert!((peak - 1.35256).abs() < 1e-5);
        }
    }
}

#[test]
fn rounding_does_not_turn_the_sway_crest_into_a_correction() {
    for rounded in [false, true] {
        let mut trial = Quantized::reset(settled(AT));
        for goal in sway_goals(rounded) {
            trial = trial.step(goal, FRAME);
            assert_eq!(trial.pending.filter.held, AT);
        }
    }
}

#[test]
fn changing_direction_cannot_spend_the_previous_residual() {
    let mut trial = Quantized::reset(settled(AT));
    for _ in 0..32 {
        trial = trial.step(offset_by(3., 0.), FRAME);
    }
    assert!(trial.pending.mean[0] > 1.);
    trial = trial.step(offset_by(-3., 0.), FRAME);
    assert_eq!(trial.pending.filter.held, AT);
    assert!(trial.pending.mean[0] <= 0.);
}

#[test]
fn compare_quantized_on_ninety_tones() {
    for same_start in [false, true] {
        let scores = sine_sweep(|(i, trial): (usize, Quantized), goal, dt| {
            let next = if same_start && i < 113 {
                Quantized::reset(trial.pending.filter.step(goal, dt))
            } else {
                trial.step(goal, dt)
            };
            let held = next.pending.filter.held;
            ((i + 1, next), held)
        });
        println!("experiment/9, common start {same_start}: {scores:?}");
        assert_eq!(scores, (42, 2345, 90, 69.));
    }
}

#[path = "jacobian.rs"]
mod jacobian;
