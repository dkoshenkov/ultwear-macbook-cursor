// experiment/7. Estimate angle, rate and gyro bias per axis before 0.3.0.
use super::*;
use std::collections::VecDeque;

#[derive(Clone, Copy, Default)]
struct Axis {
    x: [f64; 3],      // degrees, degrees/s, degrees/s
    p: [[f64; 3]; 3], // covariance in the same order
}

impl Axis {
    fn new(angle: f64) -> Self {
        Self {
            x: [angle, 0., 0.],
            p: [
                [0.01_f64.powi(2), 0., 0.],
                [0., 25., 0.],
                [0., 0., 0.25_f64.powi(2)],
            ],
        }
    }

    // One scalar measurement. The column is P H^T, variance is H P H^T + R.
    fn observe(self, residual: f64, column: [f64; 3], variance: f64) -> Self {
        let gain = column.map(|value| value / variance);
        let x = std::array::from_fn(|i| self.x[i] + gain[i] * residual);
        let p =
            std::array::from_fn(|i| std::array::from_fn(|j| self.p[i][j] - gain[i] * column[j]));
        Self { x, p }
    }

    fn angle(self, measurement: f64, t: f64, variance: f64) -> Self {
        let [angle, rate, bias] = self.x;
        let x = [angle + t * rate, rate, bias];
        let error = wrap(measurement - x[0]);
        let [[a, b, c], [_, d, e], [_, _, f]] = self.p;
        let predicted = a + t * (2. * b + t * d);
        // If the angle misses the constant-rate prediction by more than
        // three standard deviations, allow a maneuver during this interval.
        let mut q = t * 12.0_f64.powi(2);
        if error * error > 9. * (predicted + q * t * t / 3. + variance) {
            q += 3. * (error / t).powi(2);
        }
        let p00 = predicted + q * t * t / 3.;
        let p01 = b + t * (d + q / 2.);
        let p02 = c + t * e;
        let p = [
            [p00, p01, p02],
            [p01, d + q, e],
            [p02, e, f + t * 0.01_f64.powi(2)],
        ];
        Self { x, p }.observe(error, p[0], p00 + variance)
    }

    fn gyro(self, rate: f64, variance: f64) -> Self {
        let column = self.p.map(|row| row[1] + row[2]);
        self.observe(
            rate - self.x[1] - self.x[2],
            column,
            column[1] + column[2] + variance,
        )
    }
}

#[derive(Clone, Copy)]
struct Observation {
    t: f64,
    angles: [f64; 2],
    variance: [f64; 2],
}

impl Observation {
    fn apply(&self, prior: [Axis; 2]) -> [Axis; 2] {
        std::array::from_fn(|i| prior[i].angle(self.angles[i], self.t, self.variance[i]))
    }
}

#[derive(Default)]
struct Kalman {
    state: [Axis; 2],
    pending: VecDeque<Observation>,
    current: [Axis; 2],
    correction: [f64; 2],
    used: bool,
    filter: Filter,
}

impl Kalman {
    // Keep at most two recent angles available for a late gyro measurement.
    // Once a timestamp is committed, a later lag change cannot apply it twice.
    fn advance(
        &mut self,
        angle: Observation,
        lag: Option<usize>,
        rate: [f64; 2],
        variance: [f64; 2],
    ) {
        self.used = false;
        if angle.t == 0. {
            self.pending.clear();
            self.state = angle.angles.map(Axis::new);
        } else {
            self.pending.push_back(angle);
            let keep = lag.unwrap_or(2);
            while self.pending.len() > keep {
                self.state = self.pending.pop_front().unwrap().apply(self.state);
                if self.pending.len() == keep && lag.is_some() {
                    self.used = true;
                    self.state = std::array::from_fn(|i| self.state[i].gyro(rate[i], variance[i]));
                }
            }
        }
        // Preview the current frame without waiting for any future reports.
        self.current = self.pending.iter().fold(self.state, |s, z| z.apply(s));
    }

    fn apply(
        mut self,
        angle: Observation,
        lag: Option<usize>,
        rate: [f64; 2],
        variance: [f64; 2],
        dt: Duration,
    ) -> Self {
        self.advance(angle, lag, rate, variance);
        let [vx, vy] = self.current.map(|axis| axis.x[1]);
        self.correction = if vx.hypot(vy) <= 1. {
            std::array::from_fn(|i| {
                wrap(self.current[i].x[0] - angle.angles[i]).clamp(-0.005, 0.005)
            })
        } else {
            [0.; 2]
        };
        let [x, y]: [f64; 2] = std::array::from_fn(|i| angle.angles[i] + self.correction[i]);
        self.filter = self.filter.step(target([0.; 2], [x, -y], RANGE), dt);
        self
    }

    fn step(self, angles: [f64; 2], mix: &Fusion, noise: &Noise, dt: Duration) -> Self {
        let t = mix.history[0].seconds;
        let angle = Observation {
            t,
            angles,
            variance: noise.angle.map(|v| v.max(0.002_f64.powi(2))),
        };
        let variance = if t == 0. {
            [0.; 2]
        } else {
            noise.gyro.map(|v| (v / t.powi(2)).max(0.05_f64.powi(2)))
        };
        self.apply(angle, mix.lag, mix.rate, variance, dt)
    }
}

#[test]
fn known_rate_offset_is_separated_from_stationary_angles() {
    // Isolate the observer by supplying a known, aligned gyro measurement.
    let mut axis = Axis::new(6.);
    for _ in 0..400 {
        axis = axis
            .angle(6., 0.017, 0.005_f64.powi(2))
            .gyro(0.3, 0.05_f64.powi(2));
    }
    let [angle, rate, bias] = axis.x;
    assert!((angle - 6.).abs() < 0.001);
    assert!(rate.abs() < 0.01);
    assert!((bias - 0.3).abs() < 0.01);
}

#[test]
fn noisier_observations_move_the_estimate_less() {
    let a = Axis::new(0.);
    let precise = a.angle(0.01, 0.017, 0.002_f64.powi(2));
    let noisy = a.angle(0.01, 0.017, 0.040_f64.powi(2));
    assert!(0. < noisy.x[0] && noisy.x[0] < precise.x[0]);
    assert!(precise.p[0][0] < noisy.p[0][0]);
    assert!(precise.gyro(2., 0.01).x[1] > precise.gyro(2., 1.).x[1]);
}

#[test]
fn delayed_rate_matches_chronological_replay_without_waiting() {
    let initial = [Axis::new(0.); 2];
    let mut k = Kalman {
        state: initial,
        ..Kalman::default()
    };
    let angles = [0.01, 0.03, 0.04, 0.07, 0.09];
    // Reports 3 and 4 both refer to time 2. Only the first one can update it.
    let delays = [None, None, Some(1), Some(2), Some(0)];
    let rates = [0., 0., 1.2, 100., 1.8];
    let obs = |a| Observation {
        t: 0.017,
        angles: [a, -a],
        variance: [0.0001; 2],
    };
    for (i, &a) in angles.iter().enumerate() {
        let v = rates[i];
        k.advance(obs(a), delays[i], [v, -v], [0.04; 2]);
        assert_eq!(k.used, i == 2 || i == 4);
        assert!(k.pending.len() <= 2);
        // Recompute each preview using only measurements received so far.
        let mut expected = initial;
        for (j, &angle) in angles[..=i].iter().enumerate() {
            expected = obs(angle).apply(expected);
            if (j == 1 && i >= 2) || j == 4 {
                let rate = if j == 1 { 1.2 } else { 1.8 };
                expected = [expected[0].gyro(rate, 0.04), expected[1].gyro(-rate, 0.04)];
            }
        }
        for (actual, reference) in k.current.iter().zip(expected) {
            assert_eq!(actual.x, reference.x);
            assert_eq!(actual.p, reference.p);
        }
    }
}

#[test]
fn report_gap_discards_queued_angles_and_bias() {
    let dt = Duration::from_millis(17);
    let mut k = Kalman::default();
    let mut sensors = WeightedFilter::default();
    for _ in 0..8 {
        sensors = sensors.step([6., 0.], [0; 3], dt, dt);
        k = k.step([6., 0.], &sensors.reference.mix, &sensors.noise, dt);
    }
    assert_eq!(k.pending.len(), 2);
    k.state[0].x[2] = 0.3;
    let angles = [-3., 1.];
    sensors = sensors.step(angles, [0; 3], dt, sensor_step(dt, Some((4, 6))));
    k = k.step(angles, &sensors.reference.mix, &sensors.noise, dt);
    assert!(k.pending.is_empty() && !k.used);
    assert_eq!(k.correction, [0.; 2]);
    for (x, a) in k.current.into_iter().zip(angles) {
        assert_eq!(x.x, [a, 0., 0.]);
        assert_eq!(x.p, Axis::new(a).p);
    }
}

#[test]
fn fast_diagonal_motion_bypasses_both_corrections() {
    let mut k = Kalman {
        state: [Axis::new(0.); 2],
        ..Kalman::default()
    };
    for axis in &mut k.state {
        axis.x[1] = 0.8;
    }
    let dt = Duration::from_millis(17);
    let z = Observation {
        t: 0.017,
        angles: [0.014; 2],
        variance: [0.0001; 2],
    };
    k = k.apply(z, None, [0.; 2], [0.01; 2], dt);
    assert!(
        k.current
            .iter()
            .all(|axis| axis.x[1] > 0.75 && axis.x[1] < 1.)
    );
    assert_eq!(k.correction, [0.; 2]);
}

#[test]
fn uneven_samples_preserve_covariance_across_the_angle_wrap() {
    let mut a = Axis::new(179.99);
    for i in 0..2000 {
        let t = [0.009, 0.025, 0.017][i % 3];
        let angle = if i % 2 == 0 { -179.99 } else { 179.99 };
        a = a.angle(angle, t, 0.0001).gyro(0., 0.04);
        assert!((a.x[0] - 180.).abs() < 0.05);
        let [[p, b, c], [_, q, e], [_, _, r]] = a.p;
        for (j, row) in a.p.iter().enumerate() {
            for (k, v) in row.iter().enumerate() {
                assert!((*v - a.p[k][j]).abs() < 1e-12);
            }
        }
        assert!(
            p > 0.
                && p * q > b * b
                && p * (q * r - e * e) - b * (b * r - c * e) + c * (b * e - c * q) > 0.
        );
    }
}

#[test]
fn compare_kalman_on_ninety_tones() {
    let scores = sine_sweep(|(previous, k): (WeightedFilter, Kalman), g, dt| {
        let yaw = g[0] * (RANGE[0] - DEAD_ZONE) + DEAD_ZONE;
        let change = previous
            .reference
            .mix
            .previous
            .map_or(0., |prev| yaw - prev[0]);
        let angles = [yaw, 0.];
        let sensors = previous.step(angles, [model_rate(change, dt), 0, 0], dt, dt);
        let next = k.step(angles, &sensors.reference.mix, &sensors.noise, dt);
        let held = next.filter.held;
        ((sensors, next), held)
    });
    println!("(stationary, travel, reached, median ms) experiment/7 {scores:?}");
    assert_eq!(scores, (42, 2374, 90, 69.));
}

#[test]
fn moving_one_report_earlier_can_leave_the_cursor_outside_the_button() {
    // A five-point correction in 204 ms. The measured angle has a periodic
    // disturbance. The gyro follows the clean trajectory, with no delay.
    let mut base = Filter::default();
    let mut sensors = WeightedFilter::default();
    let mut k = Kalman::default();
    let dt = Duration::from_millis(17);
    let unit = (RANGE[0] - DEAD_ZONE) / 854.5;
    let x = |f: Filter| screen_point(bounds(), f.held).x;
    for i in -120..220 {
        let s = (f64::from(i) / 12.).clamp(0., 1.);
        let travel = 5. * s.powi(3) * (10. + s * (-15. + 6. * s));
        let noise = 0.035 * (std::f64::consts::TAU * f64::from(i.max(0)) / 7.).sin();
        let yaw = DEAD_ZONE + unit * (1128. - 854.5 + travel) + noise;
        let rate = unit * 5. * 30. * s.powi(2) * (1. - s).powi(2) / 0.204;
        let wx = (rate.to_radians() * 32767. / 32.).round() as i16;
        let angles = [yaw, 0.];
        if i == -120 {
            sensors.reference.mix.previous = Some(angles);
            k.state = angles.map(Axis::new);
            continue;
        }
        base = base.step(target([0.; 2], angles, RANGE), dt);
        sensors = sensors.step(angles, [wx, 0, 0], dt, dt);
        k = k.step(angles, &sensors.reference.mix, &sensors.noise, dt);
        assert!(!k.used);
        assert!(k.correction[0].abs() <= 0.005);
        if i == 16 {
            assert_eq!((x(base), x(k.filter)), (1128., 1130.));
        }
        if i >= 17 {
            assert_eq!((x(base), x(k.filter)), (1131., 1130.));
        }
    }
}

#[test]
fn one_aligned_sample_matches_the_worked_example() {
    let a = Axis::new(6.).angle(6.01, 0.020, 0.01_f64.powi(2));
    assert!((a.x[0] - 6.009905518).abs() < 1e-9);
    assert!((a.x[1] - 0.499622071).abs() < 1e-9);
    let [angle, rate, bias] = a.gyro(0.55, 0.2_f64.powi(2)).x;
    assert!((angle - 6.010066607).abs() < 1e-9);
    assert!((rate - 0.546695116).abs() < 1e-9);
    assert!((bias - 0.002015199).abs() < 1e-9);
}
