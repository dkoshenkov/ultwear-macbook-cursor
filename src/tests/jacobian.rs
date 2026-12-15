// Quantization of a 3D rotation vector projected onto the two screen axes.
// Like experiment/9 this runs only on replayed signals, after the 0.3.0 hold.
use super::*;

const DWELL: Duration = Duration::from_millis(440);
const PAUSE: Duration = Duration::from_millis(125);

// Screen points per code. Bound each projected axis by the sum of absolute
// column contributions. Use the maximum slope even near saturation.
fn jacobian(raw: [i16; 6]) -> Option<[[f64; 3]; 2]> {
    let mut jac = [[0.; 3]; 2];
    for j in 0..3 {
        let (mut lo, mut hi) = (raw, raw);
        lo[j] = lo[j].checked_sub(1)?;
        hi[j] = hi[j].checked_add(1)?;
        let d = offset(direction(lo), direction(hi));
        for i in 0..2 {
            jac[i][j] = 0.5 * d[i] * HALF[i] / (RANGE[i] - DEAD_ZONE);
        }
    }
    Some(jac)
}

fn projected_step(raw: [i16; 6]) -> Option<[f64; 2]> {
    width_from(jacobian(raw)?)
}

fn width_from(j: [[f64; 3]; 2]) -> Option<[f64; 2]> {
    let width = j.map(|row| row.into_iter().map(f64::abs).sum::<f64>());
    width
        .iter()
        .all(|w| w.is_finite() && *w > 0. && *w < 2.)
        .then_some(width)
}

// Intersect the rectangles of possible positions. Comparing only the last
// two reports would also accept a slow drift across many codes.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Region {
    low: [f64; 2],
    high: [f64; 2],
    age: Duration,
}

impl Region {
    fn new(goal: [f64; 2], width: [f64; 2]) -> Self {
        let edge = |sign: f64| std::array::from_fn(|i| goal[i] + sign * width[i] / (2. * HALF[i]));
        Self {
            low: edge(-1.),
            high: edge(1.),
            age: Duration::ZERO,
        }
    }

    fn include(self, next: Self, dt: Duration) -> Self {
        let low = std::array::from_fn(|i| self.low[i].max(next.low[i]));
        let high = std::array::from_fn(|i| self.high[i].min(next.high[i]));
        if low[0] > high[0] || low[1] > high[1] {
            next
        } else {
            Self {
                low,
                high,
                age: self.age + dt,
            }
        }
    }
}

#[derive(Default)]
struct Jacobian {
    pending: Residual,
    approach: Approach,
    region: Option<Region>,
    pause: Duration,
}

impl Jacobian {
    fn reset(filter: Filter) -> Self {
        Self {
            pending: Residual::reset(filter),
            ..Self::default()
        }
    }

    fn step(self, goal: [f64; 2], dt: Duration, width: Option<[f64; 2]>) -> Self {
        let filter = self.pending.filter;
        let Some(width) = width.filter(|_| dt <= Duration::from_millis(60)) else {
            return Self::reset(filter.step(goal, dt));
        };
        let pause = self.pause.saturating_sub(dt);
        let (approach, region) = if !self.pause.is_zero() {
            (Approach::default(), None)
        } else if dt.is_zero() {
            (self.approach, self.region)
        } else {
            let delta = points(goal, filter.previous_goal);
            let approach = self.approach.advance(delta, dt, width, 7.);
            let region = approach.supports(points(goal, filter.held)).then(|| {
                let now = Region::new(goal, width);
                self.region.map_or(now, |r| r.include(now, dt))
            });
            (approach, region)
        };

        // Agreement over the whole interval replaces the per-frame lag
        // penalty. A duplicate timestamp cannot add time or evidence.
        let pending = if dt.is_zero() || region.is_some_and(|r| r.age >= DWELL) {
            self.pending.step_with(goal, dt, |_| 0.)
        } else {
            Residual::reset(filter.step(goal, dt))
        };
        if pending.filter.held != filter.held {
            return Self {
                pause: PAUSE,
                ..Self::reset(pending.filter)
            };
        }
        Self {
            pending,
            approach,
            region,
            pause,
        }
    }
}

#[test]
fn forward_pose_recovers_the_nominal_step_and_screen_signs() {
    let j = jacobian([0; 6]).unwrap();
    let expected = [[0., 0., -quantum(0)], [-quantum(1), 0., 0.]];
    for (a, b) in j.into_iter().flatten().zip(expected.into_iter().flatten()) {
        assert!((a - b).abs() < 1e-10);
    }
    let raw = rotation_sample(6., 25.);
    let step = projected_step(raw).unwrap();
    assert!(step[0] > quantum(0) && step[1] > quantum(1));
    let [x, y, z, ..] = raw;
    assert_eq!(projected_step([x, y, z, i16::MIN, 5, 6]), Some(step));
}

#[test]
fn linearization_predicts_the_eight_neighboring_diagonals() {
    let raw = [850, -4117, 1900, 0, 0, 0];
    let jac = jacobian(raw).unwrap();
    let width = projected_step(raw).unwrap();
    for bits in 0..8 {
        let mut next = raw;
        let delta: [f64; 3] = std::array::from_fn(|j| {
            let sign = if bits & (1 << j) == 0 { -1 } else { 1 };
            next[j] += sign;
            f64::from(sign)
        });
        let diff = offset(direction(raw), direction(next));
        for i in 0..2 {
            let linear: f64 = jac[i].iter().zip(delta).map(|(a, b)| a * b).sum();
            let measured = diff[i] * HALF[i] / (RANGE[i] - DEAD_ZONE);
            assert!((measured - linear).abs() < 0.00005);
            assert!(measured.abs() <= width[i] + 0.00005);
        }
    }
}

#[test]
fn yaw_wrap_is_local_but_a_pole_or_overflow_disables_correction() {
    let wrap = projected_step([0, 0, -32767, 0, 0, 0]).unwrap();
    assert!((wrap[0] - quantum(0)).abs() < 1e-9);
    for code in [i16::MIN, i16::MAX, 16384] {
        assert_eq!(projected_step([code, 0, 0, 0, 0, 0]), None);
    }
}

#[test]
fn pairwise_overlap_is_not_enough_to_call_a_drift_stationary() {
    let region = |x, y| Region::new(offset_by(x, y), [0.30; 2]);
    for (x, y) in [(0.2, 0.), (0., -0.2)] {
        let first = region(0., 0.);
        let mid = region(x, y);
        let last = region(2. * x, 2. * y);
        assert_eq!(mid.include(last, FRAME).age, FRAME);
        let common = first.include(mid, FRAME);
        assert_eq!(common.age, FRAME);
        assert_eq!(common.include(last, FRAME), last);
    }
}

#[test]
fn a_duplicate_adds_no_evidence_and_unreliable_input_clears_the_region() {
    let goal = offset_by(3., 0.);
    let width = projected_step([0; 6]);
    for (dt, step) in [(Duration::from_millis(61), width), (FRAME, None)] {
        let mut state = Jacobian::reset(settled(AT));
        for _ in 0..32 {
            state = state.step(goal, FRAME, width);
        }
        let before = (state.region, state.pending.mean, state.approach.age);
        assert!(before.0.unwrap().age >= DWELL && before.1[0] > 0.);
        state = state.step(goal, Duration::ZERO, width);
        assert_eq!(
            (state.region, state.pending.mean, state.approach.age),
            before
        );
        let base = state.pending.filter.step(goal, dt);
        state = state.step(goal, dt, step);
        assert_eq!(state.pending.filter, base);
        assert_eq!(state.pending.mean, [0.; 2]);
        assert_eq!(state.approach.velocity, [0.; 2]);
        assert_eq!(state.region, None);
    }
}

#[test]
fn the_two_roll_scenes_reach_the_button_and_then_pause() {
    for (amplitude, arrival) in [(0., 765), (2.4, 731)] {
        let mut trial = Jacobian::default();
        let mut prior = Quantized::default();
        let mut base = Filter::default();
        for (ms, raw) in roll_scene(amplitude) {
            let goal = target([0.; 2], direction(raw), RANGE);
            trial = trial.step(goal, FRAME, projected_step(raw));
            prior = prior.step(goal, FRAME);
            base = base.step(goal, FRAME);
            if ms > 0 {
                let x = if ms < arrival { 1128. } else { 1130. };
                assert_eq!(
                    screen_point(bounds(), trial.pending.filter.held),
                    CGPoint::new(x, 556.)
                );
                assert_eq!(screen_point(bounds(), base.held).x, 1128.);
                if amplitude > 0. {
                    assert_eq!(screen_point(bounds(), prior.pending.filter.held).x, 1128.);
                }
            }
            if ms == arrival {
                assert_eq!(trial.pause, PAUSE);
                assert_eq!(trial.region, None);
                assert_eq!(trial.pending.mean, [0.; 2]);
            }
        }
    }
}

#[test]
fn a_three_point_round_trip_can_leave_the_cursor_outside_the_starting_circle() {
    // At 60 Hz, move diagonally in five frames, wait 59 frames and retrace
    // the same rotation codes. Both buttons have a radius of two points.
    let codes = [
        (-770, -1091),
        (-771, -1092),
        (-772, -1095),
        (-773, -1098),
        (-774, -1100),
        (-775, -1101),
    ];
    let mut trial = Jacobian::default();
    let mut base = Filter::default();
    let mut peak = 0_f64;
    let ms = |i: u64| (i * 1000 + 30) / 60;
    for i in 1_u64..310 {
        let index = i.saturating_sub(150).min(5).min(219_u64.saturating_sub(i));
        let (x, z) = codes[index as usize];
        let raw = [x, 0, z, 0, 0, 0];
        let dt = Duration::from_millis(ms(i) - ms(i - 1));
        let goal = target([0.; 2], direction(raw), RANGE);
        base = base.step(goal, dt);
        trial = trial.step(goal, dt, projected_step(raw));
        if i >= 150 {
            assert_eq!(screen_point(bounds(), base.held), CGPoint::new(1128., 740.));
            let p = screen_point(bounds(), trial.pending.filter.held);
            assert_eq!(
                p,
                if i < 193 {
                    CGPoint::new(1128., 740.)
                } else {
                    CGPoint::new(1130., 741.)
                }
            );
        }
        if i >= 214 {
            peak = peak.max(dot(trial.pending.mean, trial.pending.mean).sqrt());
        }
    }
    assert!((peak - 1.6515).abs() < 0.0001);
}

#[test]
fn slow_sway_with_or_without_rounding_stays_held() {
    for rounded in [false, true] {
        let mut state = Jacobian::reset(settled(AT));
        for goal in sway_goals(rounded) {
            state = state.step(goal, FRAME, projected_step([0; 6]));
            assert_eq!(state.pending.filter.held, AT);
        }
    }
}

#[test]
fn ninety_tones_with_angular_inputs_retain_the_baseline_scores() {
    let width = Some([quantum(0), quantum(1)]);
    for same_start in [false, true] {
        let scores = sine_sweep(|(i, trial): (usize, Jacobian), goal, dt| {
            let next = if same_start && i < 113 {
                Jacobian::reset(trial.pending.filter.step(goal, dt))
            } else {
                trial.step(goal, dt, width)
            };
            let held = next.pending.filter.held;
            ((i + 1, next), held)
        });
        println!("experiment/10, common start {same_start}: {scores:?}");
        assert_eq!(scores, (42, 2345, 90, 69.));
    }
}

#[path = "mahalanobis.rs"]
mod mahalanobis;
