// experiment/4. The measured angular velocity confirms a turn. Position
// still comes from orientation, so no velocity integration can drift.
use super::*;

const START: u16 = 10;
const STOP: u16 = 7;
const ANGLE_STEP: f64 = 180.0 / 32767.0;

#[derive(Clone, Copy, Default)]
struct Pulse {
    positive: bool,
    age: Duration,
    quiet: Duration,
}

#[derive(Default)]
struct RateAim {
    filter: Filter,
    rate: [i16; 2],
    delta: [f64; 2],
    last_dt: Duration,
    pending: [Option<Pulse>; 2],
}

impl RateAim {
    fn step(self, goal: [f64; 2], [wx, _, wz]: [i16; 3], dt: Duration) -> Self {
        let mut filter = self.filter.step(goal, dt);
        // Empirical mapping on these ULT WEAR recordings. One count is
        // 32 / 32767 rad/s. The horizontal and vertical signs both match.
        let mut rate = [wx, wz];
        let delta = std::array::from_fn(|i| {
            (goal[i] - self.filter.previous_goal[i]) * (RANGE[i] - DEAD_ZONE)
        });
        let mut pending = self.pending;
        for (i, slot) in pending.iter_mut().enumerate() {
            let previous = self.filter.held[i];
            if dt.is_zero() || dt > Duration::from_millis(60) || filter.held[i] != previous {
                rate[i] = 0;
                *slot = None;
                continue;
            }

            // Require two consecutive rates AND independent displacement
            // in the same direction, above 0.5 degrees/s plus three counts.
            let speed = rate[i].unsigned_abs();
            let sign = rate[i].signum();
            let travel = f64::from(sign) * (self.delta[i] + delta[i]);
            if speed >= START
                && self.rate[i].unsigned_abs() >= START
                && self.rate[i].signum() == sign
                && travel >= 0.5 * (self.last_dt + dt).as_secs_f64() + 3.0 * ANGLE_STEP
            {
                *slot = Some(Pulse {
                    positive: sign > 0,
                    ..Pulse::default()
                });
                continue;
            }

            let Some(pulse) = slot else { continue };
            let error = goal[i] - previous;
            pulse.age += dt;
            if pulse.age > Duration::from_millis(300)
                || (speed >= START && (sign > 0) != pulse.positive)
                || (error > 0.0) != pulse.positive
                || error.abs() > STANDARD
            {
                *slot = None;
                continue;
            }
            if speed <= STOP && error.abs() > STANDARD / 2.0 {
                pulse.quiet += dt;
            } else {
                pulse.quiet = Duration::ZERO;
            }
            if pulse.quiet >= Duration::from_millis(100) {
                filter.held[i] = goal[i];
                *slot = None;
            }
        }
        Self {
            filter,
            rate,
            delta,
            last_dt: dt,
            pending,
        }
    }
}

#[test]
fn two_aligned_reports_then_a_stop_allow_one_correction() {
    // At rest on both axes, away from the screen center and edges.
    let p = [0.30; 2];
    let mut trial = RateAim {
        filter: Filter {
            previous_goal: p,
            filtered: p,
            slow: p,
            held: p,
        },
        ..RateAim::default()
    };
    let dt = Duration::from_millis(20);
    let goal = [0.303, 0.296];
    for input in [[0.3015, 0.298], goal] {
        trial = trial.step(input, [10, i16::MIN, -10], dt);
    }
    assert!(trial.pending.iter().all(Option::is_some));
    for _ in 0..4 {
        trial = trial.step(goal, [7, 0, -7], dt);
    }
    assert_eq!(trial.filter.held, p);
    // X has stopped, Y has not. A reversal cancels the other axis.
    trial = trial.step(goal, [7, 0, -8], dt);
    assert_eq!(trial.filter.held, [goal[0], p[1]]);
    assert!(trial.pending[0].is_none());
    assert_eq!(trial.pending[1].unwrap().quiet, Duration::ZERO);
    trial = trial.step(goal, [0, 0, 10], dt);
    assert!(trial.pending[1].is_none());
}

#[test]
fn rotation_alone_or_speed_alone_cannot_confirm_a_turn() {
    let dt = Duration::from_millis(17);
    for rates in [[0, 0, 0], [-17, 0, 0], [9, 0, 0], [0, 300, 30]] {
        let trial = at_rest(6.0)
            .step(goal(6.03), rates, dt)
            .step(goal(6.06), rates, dt);
        assert!(trial.pending[0].is_none());
    }
    let trial = at_rest(6.0)
        .step(goal(6.0), [25, 0, 0], dt)
        .step(goal(6.0), [25, 0, 0], dt);
    assert!(trial.pending[0].is_none());
}

fn goal(yaw: f64) -> [f64; 2] {
    target([0.; 2], [yaw, 0.], RANGE)
}

fn at_rest(yaw: f64) -> RateAim {
    (1..100).fold(RateAim::default(), |f, _| {
        f.step(goal(yaw), [0; 3], Duration::from_millis(17))
    })
}

#[test]
fn duplicated_delayed_or_stale_reports_cancel_confirmation() {
    let dt = Duration::from_millis(17);
    let armed = || {
        at_rest(6.0)
            .step(goal(6.03), [30, 0, 0], dt)
            .step(goal(6.06), [30, 0, 0], dt)
    };
    for ms in [0, 61] {
        let trial = armed().step(goal(6.06), [0; 3], Duration::from_millis(ms));
        assert!(trial.pending[0].is_none());
    }
    let mut trial = armed();
    for _ in 0..5 {
        trial = trial.step(goal(6.06), [8, 0, 0], Duration::from_millis(60));
    }
    assert!(trial.pending[0].is_some());
    trial = trial.step(goal(6.06), [0; 3], dt);
    assert!(trial.pending[0].is_none());
}

// Only the synthetic tests below model the gyro from angle increments.
// Recorded runs use the distinct HID angular velocity field.
fn simulated_rate(degrees: f64, dt: Duration) -> i16 {
    (degrees.to_radians() / dt.as_secs_f64() * 32767.0 / 32.0).round() as i16
}

#[test]
fn a_step_or_quantized_ramp_can_miss_the_same_three_point_target() {
    let dt = Duration::from_millis(17);
    // Hold the simulated gyro fixed while varying orientation resolution.
    let run = |duration: i32, orientation: fn(f64) -> f64| {
        let mut trial = at_rest(orientation(6.0));
        let mut previous = 6.0;
        for i in 1_i32..=90 {
            let phase = std::f64::consts::PI * f64::from(i.min(duration)) / f64::from(duration);
            let yaw = 6.0 + 0.03 * (1.0 - phase.cos());
            let rate = simulated_rate(yaw - previous, dt);
            previous = yaw;
            trial = trial.step(goal(orientation(yaw)), [rate, 0, 0], dt);
            if screen_point(bounds(), trial.filter.held).x == 1131.0 {
                return Some(i * 17);
            }
        }
        None
    };
    assert_eq!(run(1, |x| x), None);
    assert_eq!(run(5, |x| x), Some(170));
    assert_eq!(run(5, |x| (x / ANGLE_STEP).round() * ANGLE_STEP), None);
}

#[test]
fn slow_half_hertz_sway_does_not_move_the_cursor() {
    let mut trial = at_rest(6.0);
    for i in 0..471 {
        let phase = std::f64::consts::PI * f64::from(i) * 0.017;
        let rate = 0.06 * std::f64::consts::PI * phase.cos();
        let raw = (rate.to_radians() * 32767.0 / 32.0).round() as i16;
        trial = trial.step(
            goal(6.0 + 0.06 * phase.sin()),
            [raw, 0, 0],
            Duration::from_millis(17),
        );
        assert_eq!(screen_point(bounds(), trial.filter.held).x, 1128.);
    }
}

#[test]
fn compare_angular_rate_on_ninety_tones() {
    let scores = sine_sweep(|f: RateAim, g, dt| {
        let change = (g[0] - f.filter.previous_goal[0]) * (RANGE[0] - DEAD_ZONE);
        let next = f.step(g, [simulated_rate(change, dt), 0, 0], dt);
        let held = next.filter.held;
        (next, held)
    });
    println!("(stationary, travel, reached, median ms) experiment/4 {scores:?}");
    assert_eq!(scores, (42, 2345, 90, 69.));
}

// Short counterexample from the noisy 0.94 Hz sway trial. Both filters
// start on the same stationary target. The rate channel lags by one sample.
#[test]
fn noisy_sway_can_still_trigger_an_unwanted_correction() {
    // Time (ms), quantized yaw, quantized angular velocity.
    let samples = [
        (3916, 1089, 13),
        (3936, 1093, 13),
        (3947, 1095, 11),
        (3976, 1097, 6),
        (3998, 1097, 8),
        (4012, 1098, 6),
        (4032, 1099, 1),
        (4043, 1099, 5),
        (4072, 1102, 4),
        (4094, 1101, 2),
        (4108, 1101, 0),
        (4128, 1103, 1),
        (4139, 1105, 4),
        (4168, 1104, 3),
    ];
    let mut trial = at_rest(6.0);
    let mut base = trial.filter;
    let mut last = 3896;
    for (ms, angle, rate) in samples {
        let dt = Duration::from_millis(ms - last);
        let g = goal(f64::from(angle) * ANGLE_STEP);
        trial = trial.step(g, [rate, 0, 0], dt);
        base = base.step(g, dt);
        assert_eq!(screen_point(bounds(), base.held).x, 1128.);
        let expected = if ms == 4168 { 1131. } else { 1128. };
        assert_eq!(screen_point(bounds(), trial.filter.held).x, expected);
        last = ms;
    }
}
