// experiment/3. Accept a small, sustained offset that the normal hold would ignore.
use super::*;

#[derive(Default)]
struct FineAim {
    filter: Filter,
    pending: [Option<(bool, Duration)>; 2],
}

impl FineAim {
    fn step(self, goal: [f64; 2], dt: Duration) -> Self {
        let mut filter = self.filter.step(goal, dt);
        let mut pending = self.pending;
        for (i, timer) in pending.iter_mut().enumerate() {
            let previous = self.filter.held[i];
            let error = goal[i] - previous;
            if filter.held[i] != previous || error.abs() <= STANDARD / 2.0 || error.abs() > STANDARD
            {
                *timer = None;
                continue;
            }

            // The first eligible sample starts the clock at zero, even after a gap.
            let positive = error > 0.0;
            let elapsed = match *timer {
                Some((sign, age)) if positive == sign && dt <= Duration::from_millis(60) => {
                    age + dt
                }
                _ => Duration::ZERO,
            };
            if elapsed >= Duration::from_millis(220) {
                filter.held[i] = goal[i];
                *timer = None;
            } else {
                *timer = Some((positive, elapsed));
            }
        }
        Self { filter, pending }
    }
}

#[test]
fn confirmation_is_continuous_and_independent_per_axis() {
    // Stay clear of the taper near the screen center and edges.
    let p = [0.3; 2];
    let mut trial = FineAim {
        filter: Filter {
            filtered: p,
            slow: p,
            previous_goal: p,
            held: p,
        },
        ..FineAim::default()
    };
    let goal = [0.303; 2];
    for _ in 0..11 {
        trial = trial.step(goal, Duration::from_millis(20));
    }
    assert_eq!(trial.filter.held, p);
    trial = trial.step([0.297, goal[1]], Duration::from_millis(20));
    assert_eq!(trial.filter.held, [p[0], goal[1]]);
    assert_eq!(trial.pending, [Some((false, Duration::ZERO)), None]);
    trial = trial.step(goal, Duration::from_millis(17));
    trial = trial.step(goal, Duration::from_millis(60));
    assert_eq!(trial.pending[0], Some((true, Duration::from_millis(60))));
    trial = trial.step(goal, Duration::from_millis(61));
    assert_eq!(trial.pending[0], Some((true, Duration::ZERO)));
    trial = trial.step(p, Duration::from_millis(17));
    assert_eq!(trial.pending, [None, Some((false, Duration::ZERO))]);
}

#[test]
fn lower_bound_is_excluded_and_duplicate_timestamps_do_not_advance_the_timer() {
    let goal = [STANDARD / 2.0, STANDARD];
    let mut trial = FineAim::default();
    for _ in 0..20 {
        trial = trial.step(goal, Duration::ZERO);
    }
    assert_eq!(trial.pending, [None, Some((true, Duration::ZERO))]);
    assert_eq!(trial.filter.held, [0.0; 2]);
    assert_eq!(
        trial.step([2.0 * STANDARD; 2], Duration::ZERO).pending,
        [None; 2]
    );
}

// Include the last stationary frame so we can count the first move and its delay.
fn positions(angles: impl Iterator<Item = f64>) -> [Vec<i32>; 2] {
    let mut baseline = Filter::default();
    let mut trial = FineAim::default();
    let mut tracks = [Vec::new(), Vec::new()];
    let dt = Duration::from_millis(17);
    // Frame zero is calibration. Both filters start with the next report.
    for (i, yaw) in std::iter::repeat_n(6.0, 99).chain(angles).enumerate() {
        let goal = target([0.; 2], [yaw, 0.], RANGE);
        baseline = baseline.step(goal, dt);
        trial = trial.step(goal, dt);
        if i >= 98 {
            for (track, held) in tracks.iter_mut().zip([baseline.held, trial.filter.held]) {
                track.push(screen_point(bounds(), held).x as i32);
            }
        }
    }
    tracks
}

#[test]
fn three_point_adjustment_takes_fourteen_reports() {
    let [base, trial] = positions(std::iter::repeat_n(6.06, 90));
    assert_eq!(base, [1128; 91]);
    assert_eq!(trial[..14], [1128; 14]);
    assert_eq!(trial[14..], [1131; 77]);
}

#[test]
fn slow_sway_can_move_the_cursor_off_a_stationary_target() {
    let angles =
        (0..471).map(|i| 6.0 + 0.06 * (std::f64::consts::TAU * 0.5 * f64::from(i) * 0.017).sin());
    let scores = positions(angles).map(|track| {
        let travel: u32 = track.windows(2).map(|p| p[0].abs_diff(p[1])).sum();
        let hits = track[1..].iter().filter(|x| x.abs_diff(1128) <= 2).count();
        (travel, hits)
    });
    assert_eq!(scores, [(0, 471), (45, 132)]);
}

#[test]
fn compare_fine_aim_on_ninety_tones() {
    let scores = sine_sweep(|f: FineAim, goal, dt| {
        let next = f.step(goal, dt);
        let held = next.filter.held;
        (next, held)
    });
    println!("(stationary, travel, reached, median ms) experiment/3 {scores:?}");
    assert_eq!(scores, (60, 2256, 90, 69.));
}

// A five-second sway follows two seconds at rest. Every sample must stay
// within two screen points of the intended target, including the first one.
fn holds_target(
    center: [f64; 2],
    direction: [f64; 2],
    hz: f64,
    phase: f64,
    amplitude: f64,
    schedule: &[u64],
) -> [bool; 2] {
    let mut baseline = Filter::default();
    let mut trial = FineAim::default();
    let mut success = [true; 2];
    let mut ms = 0;
    for &step in schedule.iter().cycle() {
        ms += step;
        if ms >= 7000 {
            break;
        }
        let offset = if ms < 2000 {
            0.0
        } else {
            let cycles = phase + hz * (ms - 2000) as f64 / 1000.0;
            amplitude * (std::f64::consts::TAU * cycles).sin()
        };
        let goal =
            std::array::from_fn(|i| (center[i] + offset * direction[i]) / [854.5, 555.5][i] - 1.0);
        let dt = Duration::from_millis(step);
        baseline = baseline.step(goal, dt);
        trial = trial.step(goal, dt);
        if ms >= 2000 {
            for (hit, held) in success.iter_mut().zip([baseline.held, trial.filter.held]) {
                let p = screen_point(bounds(), held);
                *hit &= (p.x - center[0]).hypot(p.y - center[1]) <= 2.0;
            }
        }
    }
    success
}

#[test]
fn compare_fine_aim_during_slow_sway() {
    let centers = [
        [1128., 740.],
        [630., 362.],
        [411., 790.],
        [1290., 308.],
        [1532., 127.],
        [178., 985.],
    ];
    let d = std::f64::consts::FRAC_1_SQRT_2;
    let schedules: [&[u64]; 2] = [&[17], &[8, 18, 21, 32, 14, 9, 23, 10, 19, 17]];
    let directions = [[1., 0.], [d, d], [0., 1.], [-d, d]];
    let paths = centers
        .into_iter()
        .flat_map(|p| directions.map(|dir| (p, dir)));
    let waves = [0.2, 0.35, 0.5, 0.75, 1.]
        .into_iter()
        .flat_map(|hz| [0., 1. / 6., 7. / 12.].map(|phase| (hz, phase)));
    let inputs = [2.5, 3.5]
        .into_iter()
        .flat_map(|amplitude| schedules.map(|steps| (amplitude, steps)));

    let mut hits = [0; 2];
    let mut lost = 0;
    for (center, direction) in paths {
        for (hz, phase) in waves.clone() {
            for (amplitude, schedule) in inputs.clone() {
                let ok = holds_target(center, direction, hz, phase, amplitude, schedule);
                lost += u32::from(ok == [true, false]);
                for (total, hit) in hits.iter_mut().zip(ok) {
                    *total += u32::from(hit);
                }
            }
        }
    }
    println!("Slow sway, holds out of 1440 (0.3.0, experiment/3) {hits:?}, lost {lost}");
    assert_eq!(hits, [1256, 817]);
    assert_eq!(lost, 514);
}
