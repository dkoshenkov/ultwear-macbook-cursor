use super::*;

// Three adjacent time windows, newest first. Only the current and past
// angles enter this estimate. Times are measured in seconds.
use std::collections::VecDeque;
const BAND: Duration = Duration::from_millis(140);
const LIMIT: f64 = 0.12;

#[derive(Default)]
struct Motion {
    now: Duration,
    samples: VecDeque<(Duration, [f64; 2])>,
}

impl Motion {
    fn push(&mut self, angles: [f64; 2], dt: Duration) {
        if dt.is_zero() {
            return;
        }
        if dt > Duration::from_millis(60) {
            self.samples.clear();
        }
        self.now += dt;
        self.samples.push_back((self.now, angles));
        while self
            .samples
            .front()
            .is_some_and(|(t, _)| self.now - *t >= 3 * BAND)
        {
            self.samples.pop_front();
        }
    }

    fn acceleration(&self) -> Option<[f64; 2]> {
        let (_, origin) = self.samples.back()?;
        let mut bins = [[0.; 4]; 3];
        for &(t, angles) in &self.samples {
            let age = self.now - t;
            let bin = &mut bins[(age.as_millis() / BAND.as_millis()) as usize];
            bin[0] -= age.as_secs_f64();
            bin[1] += wrap(angles[0] - origin[0]);
            bin[2] += angles[1] - origin[1];
            bin[3] += 1.;
        }
        if bins.iter().any(|b| b[3] < 2.) {
            return None;
        }
        let [c, b, a] = bins.map(|r| [r[0] / r[3], r[1] / r[3], r[2] / r[3]]);
        Some(std::array::from_fn(|i| {
            let early = (b[i + 1] - a[i + 1]) / (b[0] - a[0]);
            let late = (c[i + 1] - b[i + 1]) / (c[0] - b[0]);
            2. * (late - early) / (c[0] - a[0])
        }))
    }

    fn quiet(&self) -> bool {
        self.acceleration()
            .is_some_and(|a| dot(a, a) <= LIMIT * LIMIT)
    }
}

#[test]
fn irregular_sampling_preserves_constant_speed_across_the_yaw_boundary() {
    let mut m = Motion::default();
    for dt in [16, 9, 29, 17, 13, 22].into_iter().cycle().take(32) {
        let dt = Duration::from_millis(dt);
        let t = (m.now + dt).as_secs_f64();
        m.push([wrap(179. + 4. * t), -2. * t], dt);
    }
    let a = m.acceleration().unwrap();
    assert!(a[0].hypot(a[1]) < 1e-9);
    m.push([0., 0.], Duration::ZERO);
    assert_eq!(m.acceleration(), Some(a));
    m.push([0., 0.], Duration::from_millis(61));
    assert!(!m.quiet());
}

#[test]
fn constant_acceleration_is_measured_in_degrees_per_second_squared() {
    let mut m = Motion::default();
    for i in 1..=42 {
        let t = f64::from(i) * 0.01;
        m.push([0.1 * t * t, -0.05 * t * t], Duration::from_millis(10));
    }
    let [x, y] = m.acceleration().unwrap();
    assert!((x - 0.2).abs() < 1e-9 && (y + 0.1).abs() < 1e-9);
    assert!(!m.quiet());
}

#[test]
fn the_gate_blocks_both_the_false_move_and_a_useful_correction() {
    for (input, x, y) in [
        (include_str!("crest.txt"), 452., 861.),
        (include_str!("correction.txt"), 454., 862.),
    ] {
        let mut motion = Motion::default();
        let change = replay(input, CGPoint::new(x, y), |angles, dt| {
            motion.push(angles, dt);
            motion.quiet()
        });
        assert_eq!(change, (None, None));
    }
}

#[test]
fn the_same_pause_can_precede_a_stop_or_a_return() {
    use std::f64::consts::PI;
    // The first 47 frames after onset are identical. In one trial the
    // target moves three points. In the other it stays at the start.
    for returns in [false, true] {
        let mut motion = Motion::default();
        let mut trial = Soft::default();
        let mut base = Filter::default();
        for i in 1_i32..230 {
            let frame = (i - 99).max(0);
            let forward = (1. - (PI * f64::from(frame.min(5)) / 5.).cos()) / 2.;
            let back = if returns {
                (1. + (PI * f64::from((frame - 47).clamp(0, 70)) / 70.).cos()) / 2.
            } else {
                1.
            };
            let raw = rotation_sample(6.01 + 0.06 * forward * back, 10.);
            let angles = direction(raw);
            let j = jacobian(raw).unwrap();
            let goal = target([0.; 2], angles, RANGE);
            motion.push(angles, FRAME);
            trial = trial.checked(
                goal,
                FRAME,
                width_from(j),
                Cov::from_jacobian(j),
                0.,
                || motion.quiet(),
            );
            base = base.step(goal, FRAME);
            if frame > 0 {
                assert_eq!(screen_point(bounds(), base.held).x, 1128.);
                assert_eq!(
                    screen_point(bounds(), trial.pending.filter.held).x,
                    if frame < 42 { 1128. } else { 1131. }
                );
            }
        }
    }
}

#[test]
fn acceleration_preserves_the_ninety_tone_scores() {
    let j = jacobian([0; 6]).unwrap();
    let scores = sine_sweep(|(mut motion, trial): (Motion, Soft), goal, dt| {
        let angles = std::array::from_fn(|i| {
            goal[i] * (RANGE[i] - DEAD_ZONE) + goal[i].signum() * DEAD_ZONE
        });
        motion.push(angles, dt);
        let next = trial.checked(goal, dt, width_from(j), Cov::from_jacobian(j), 0., || {
            motion.quiet()
        });
        let held = next.pending.filter.held;
        ((motion, next), held)
    });
    assert_eq!(scores, (42, 2345, 90, 69.));
}
