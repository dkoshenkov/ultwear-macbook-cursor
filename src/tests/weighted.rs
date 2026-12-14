// experiment/6. Scale the correction from experiment/5 separately on X and Y.
use super::*;

#[derive(Default)]
struct Noise {
    rate_delta: [f64; 2],
    angle: [f64; 2],
    gyro: [f64; 2],
}

impl Noise {
    fn step(self, mix: &Fusion, previous_rate: [f64; 2]) -> Self {
        let [now, last] = mix.history;
        if now.seconds == 0.0 {
            return Self::default();
        }
        let rate_delta = std::array::from_fn(|i| mix.rate[i] - previous_rate[i]);
        if last.seconds == 0.0 {
            return Self {
                rate_delta,
                ..Self::default()
            };
        }

        // Interpolate the middle sample in time. A constant slope cancels
        // even at uneven intervals. Normalize by the squared coefficients.
        let h = now.seconds / (now.seconds + last.seconds);
        let norm = 1.0 + h * h + (1.0 - h) * (1.0 - h);
        let alpha = 1.0 - (-now.seconds / 0.200).exp();
        let update = |old: f64, change: f64, prior: f64| {
            let error = (1.0 - h) * change - h * prior;
            let power = (error * error / norm).min(0.040_f64.powi(2));
            old + alpha * (power - old)
        };
        let angle = std::array::from_fn(|i| update(self.angle[i], now.delta[i], last.delta[i]));
        // Convert the rate error to degrees over this sample before averaging.
        let gyro = std::array::from_fn(|i| {
            update(
                self.gyro[i],
                rate_delta[i] * now.seconds,
                self.rate_delta[i] * now.seconds,
            )
        });
        Self {
            rate_delta,
            angle,
            gyro,
        }
    }

    fn weights(&self) -> [f64; 2] {
        let low = 0.008_f64.powi(2);
        let high = 0.018_f64.powi(2);
        std::array::from_fn(|i| {
            let angle = self.angle[i];
            let demand = ((angle - low) / (high - low)).clamp(0.0, 1.0);
            demand * angle / (angle + self.gyro[i]).max(1e-20)
        })
    }
}

#[derive(Default)]
struct WeightedFilter {
    reference: FusionFilter,
    noise: Noise,
    filter: Filter,
}

impl WeightedFilter {
    fn step(self, angles: [f64; 2], raw: [i16; 3], dt: Duration, sample: Duration) -> Self {
        let previous_rate = self.reference.mix.rate;
        let reference = self.reference.step(angles, raw, dt, sample);
        let noise = self.noise.step(&reference.mix, previous_rate);
        let weight = noise.weights();
        // The reference already returns zero correction on ambiguous delays.
        let [x, y]: [f64; 2] =
            std::array::from_fn(|i| angles[i] + weight[i] * reference.mix.correction[i]);
        let goal = target([0.; 2], [x, -y], RANGE);
        Self {
            reference,
            noise,
            filter: self.filter.step(goal, dt),
        }
    }
}

#[test]
fn weight_rises_with_angle_noise_and_falls_with_rate_noise() {
    assert_eq!(Noise::default().weights(), [0.; 2]);
    let low = 0.008_f64.powi(2);
    let high = 0.018_f64.powi(2);
    let mut noise = Noise {
        angle: [low, high],
        ..Noise::default()
    };
    assert_eq!(noise.weights(), [0., 1.]);
    noise.angle[0] = (low + high) / 2.0;
    noise.gyro[1] = high;
    for w in noise.weights() {
        assert!((w - 0.5).abs() < 1e-12);
    }
    noise.gyro[1] *= 3.;
    assert!((noise.weights()[1] - 0.25).abs() < 1e-12);
}

#[test]
fn irregular_sampling_does_not_turn_uniform_motion_into_noise() {
    let mut mix = Fusion::default();
    let mut noise = Noise::default();
    let mut t = 0.;
    for ms in [14, 26, 11, 20, 19, 9, 21, 15]
        .into_iter()
        .cycle()
        .take(200)
    {
        let dt = Duration::from_millis(ms);
        t += dt.as_secs_f64();
        let rate = mix.rate;
        mix = mix.step([177. + 2. * t, 3. - t], [2., -1.], dt);
        noise = noise.step(&mix, rate);
        assert!(noise.angle.iter().all(|v| *v < 1e-22));
        assert_eq!(noise.weights(), [0.; 2]);
    }
}

#[test]
fn alternating_noise_is_normalized_per_axis_and_resets_after_a_gap() {
    let mut mix = Fusion::default();
    let mut noise = Noise::default();
    let dt = Duration::from_millis(20);
    for i in 0..300 {
        let sign = if i % 2 == 0 { 1. } else { -1. };
        let rate = mix.rate;
        mix = mix.step([0.012 * sign; 2], [0., 0.6 * sign], dt);
        noise = noise.step(&mix, rate);
    }
    // A middle sample between two opposite values has error 2A.
    // On Y the rate contributes the same power: 0.6 deg/s * 20 ms = 0.012 deg.
    assert!((noise.angle[0] - 0.024_f64.powi(2) / 1.5).abs() < 1e-12);
    let [x, y] = noise.weights();
    assert_eq!(x, 1.);
    assert!((y - 0.5).abs() < 1e-12);

    let rate = mix.rate;
    mix = mix.step([0.; 2], [0.; 2], sensor_step(dt, Some((8, 10))));
    noise = noise.step(&mix, rate);
    assert_eq!(noise.angle, [0.; 2]);
    assert_eq!(noise.gyro, [0.; 2]);
    assert_eq!(noise.rate_delta, [0.; 2]);
}

#[test]
fn with_no_delay_estimate_noisy_angles_follow_the_baseline() {
    let mut base = Filter::default();
    let mut trial = WeightedFilter::default();
    let dt = Duration::from_millis(17);
    for i in 0..240 {
        let yaw = if i % 2 == 0 { 6.02 } else { 5.98 };
        let angles = [yaw, 0.];
        base = base.step(target([0.; 2], angles, RANGE), dt);
        trial = trial.step(angles, [0; 3], dt, dt);
        assert_eq!(trial.reference.mix.lag, None);
        assert_eq!(trial.filter, base);
    }
    assert_eq!(trial.noise.weights(), [1., 0.]);
}

#[test]
fn compare_weighting_on_ninety_tones() {
    let scores = sine_sweep(|f: WeightedFilter, g, dt| {
        let yaw = g[0] * (RANGE[0] - DEAD_ZONE) + DEAD_ZONE;
        let change = f.reference.mix.previous.map_or(0., |prev| yaw - prev[0]);
        let next = f.step([yaw, 0.], [model_rate(change, dt), 0, 0], dt, dt);
        let held = next.filter.held;
        (next, held)
    });
    println!("(stationary, travel, reached, median ms) experiment/6 {scores:?}");
    assert_eq!(scores, (42, 2345, 90, 69.));
}

#[test]
fn one_correction_can_leave_a_sixty_point_turn_outside_the_target() {
    // Smooth move from X = 1128 to 1188 over 230 ms. Only the angle
    // has alternating noise. The gyro follows the clean derivative.
    let mut base = Filter::default();
    let mut trial = WeightedFilter::default();
    let mut corrections = Vec::new();
    let unit = (RANGE[0] - DEAD_ZONE) / 854.5;
    let dt = Duration::from_millis(17);
    for (i, ms) in (0..5000).step_by(17).enumerate() {
        let phase = std::f64::consts::PI * ((f64::from(ms) - 2800.) / 230.).clamp(0., 1.);
        let clean = (1128. - 854.5) * unit + DEAD_ZONE + 30. * unit * (1. - phase.cos());
        let yaw = clean + if i % 2 == 0 { 0.02 } else { -0.02 };
        let speed = 30. * unit * (std::f64::consts::PI / 0.230) * phase.sin();
        let wx = (speed.to_radians() * 32767. / 32.).round() as i16;
        if i == 0 {
            trial.reference.mix.previous = Some([yaw, 0.]);
            continue;
        }
        base = base.step(target([0.; 2], [yaw, 0.], RANGE), dt);
        trial = trial.step([yaw, 0.], [wx, 0, 0], dt, dt);
        let correction = trial.noise.weights()[0] * trial.reference.mix.correction[0];
        if correction != 0. {
            corrections.push(ms);
            assert!((correction + 0.00992859677).abs() < 1e-9);
        }
        if ms >= 3043 {
            assert_eq!(screen_point(bounds(), base.held).x, 1186.);
            assert_eq!(screen_point(bounds(), trial.filter.held).x, 1185.);
        }
    }
    assert_eq!(corrections, [2924]);
}

#[path = "kalman.rs"]
mod kalman;
