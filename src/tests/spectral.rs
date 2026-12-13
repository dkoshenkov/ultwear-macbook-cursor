// Experiment 2 starts from 0.3.0, independently of the adaptive threshold.
use super::*;
use std::collections::VecDeque;
use std::f64::consts::TAU;

#[derive(Default)]
struct Window(VecDeque<(Duration, f64)>);

impl Window {
    // Return the strongest matching frequency and the mean of this axis.
    fn observe(&mut self, now: Duration, value: f64) -> Option<(u8, f64)> {
        let q = &mut self.0;
        if q.back()
            .is_some_and(|&(t, x)| now - t > Duration::from_millis(60) || (value - x).abs() > 0.04)
        {
            q.clear();
        }
        q.push_back((now, value));
        while q.len() > 64 || now - q[0].0 > Duration::from_millis(500) {
            q.pop_front();
        }
        if q.len() < 16 || now - q[0].0 < Duration::from_millis(450) {
            return None;
        }
        let (lo, hi) = q
            .iter()
            .fold((value, value), |(lo, hi), &(_, x)| (lo.min(x), hi.max(x)));
        let n = q.len() as f64;
        let mean = q.iter().map(|&(_, x)| x).sum::<f64>() / n;
        let energy: f64 = q.iter().map(|&(_, x)| (x - mean).powi(2)).sum();
        if hi - lo > 0.04 || energy <= n * 0.001_f64.powi(2) {
            return None;
        }

        // Squared correlation with a complex tone at actual sample times.
        let score = |hz: u8| {
            let (re, im) = q.iter().fold((0., 0.), |(re, im), &(t, x)| {
                let phase = TAU * f64::from(hz) * (now - t).as_secs_f64();
                let (sin, cos) = phase.sin_cos();
                (re + (x - mean) * cos, im + (x - mean) * sin)
            });
            (re * re + im * im) / (n * energy)
        };
        let (hz, peak) = (4..=12)
            .map(|hz| (hz, score(hz)))
            .max_by(|a, b| a.1.total_cmp(&b.1))?;
        (peak >= 0.40).then_some((hz, mean))
    }
}

#[derive(Default)]
struct Spectral {
    now: Duration,
    axes: [Window; 2],
    filter: Filter,
}

impl Spectral {
    fn step(mut self, goal: [f64; 2], dt: Duration) -> Self {
        self.now += dt;
        let input = std::array::from_fn(|i| {
            self.axes[i]
                .observe(self.now, goal[i])
                .map_or(goal[i], |(_, mean)| mean)
        });
        self.filter = self.filter.step(input, dt);
        self
    }
}

#[test]
fn detect_a_tone_at_irregular_times_and_forget_it_after_a_gap_or_turn() {
    for hz in [4, 6, 8, 10, 12] {
        let mut window = Window::default();
        for i in 0..=25 {
            let now = Duration::from_millis(i * 20 + i % 3);
            let value = 0.2 + 0.012 * (TAU * f64::from(hz) * now.as_secs_f64()).sin();
            let peak = window.observe(now, value);
            if i < 22 {
                assert_eq!(peak, None);
            } else if i == 25 {
                let (found, mean) = peak.unwrap();
                assert_eq!(found, hz);
                assert!((mean - 0.2).abs() < 0.001);
            }
        }
        let (ms, x) = if hz == 6 { (590, 0.2) } else { (520, 0.4) };
        assert_eq!(window.observe(Duration::from_millis(ms), x), None);
        assert_eq!(window.0.len(), 1);
    }
}

#[test]
fn constant_input_and_slow_ramps_do_not_trigger_suppression() {
    let mut baseline = Filter::default();
    let mut spectral = Spectral::default();
    for i in 0..200 {
        let dt = Duration::from_millis(17);
        let goal = [0.2, f64::from(i) * 0.0003];
        baseline = baseline.step(goal, dt);
        spectral = spectral.step(goal, dt);
        assert_eq!(spectral.filter, baseline);
    }
}

#[test]
fn compare_spectral_suppression_on_ninety_tones() {
    let result = sine_sweep(|f: Spectral, goal, dt| {
        let next = f.step(goal, dt);
        let held = next.filter.held;
        (next, held)
    });
    println!("(stationary, travel, reached, median ms) experiment/2 {result:?}");
    assert_eq!(result, (42, 556, 76, 576.));
}

#[test]
fn repeated_times_stay_bounded_and_a_turn_on_y_does_not_clear_x() {
    let mut same_time = Window::default();
    for _ in 0..100 {
        assert_eq!(same_time.observe(Duration::ZERO, 0.1), None);
    }
    assert_eq!(same_time.0.len(), 64);

    let mut trial = Spectral::default();
    for i in 0..=25 {
        let x = 0.2 + 0.012 * (TAU * 6. * f64::from(i) * 0.020).cos();
        let y = if i == 25 { 0.4 } else { 0. };
        trial = trial.step([x, y], Duration::from_millis(20));
    }
    let [x, y] = trial.filter.previous_goal;
    assert!((x - 0.2).abs() < 0.001);
    assert_eq!(y, 0.4);
}
