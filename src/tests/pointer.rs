use super::*;

const RANGE: [f64; 2] = [18., 12.];

#[test]
fn right_and_up_map_to_the_top_right_corner() {
    assert_eq!(direction([0, 9000, 0, 0, 0, 0]), [0., 0.]);
    let angles = direction([5000, 0, -6000, 0, 0, 0]);
    let pos = target([0., 0.], angles, RANGE);
    assert_eq!(pos, [1., -1.]);
    let bounds = CGRect::new(
        CGPoint::new(-100., 30.),
        objc2_core_foundation::CGSize::new(1710., 1112.),
    );
    assert_eq!(screen_point(bounds, pos), CGPoint::new(1609., 30.));
    assert_eq!(screen_point(bounds, [-1., 1.]), CGPoint::new(-100., 1141.));
}

fn bounds() -> CGRect {
    CGRect::new(
        CGPoint::default(),
        objc2_core_foundation::CGSize::new(1710., 1112.),
    )
}

fn sample(ms: u64) -> Frame {
    Frame {
        now: Duration::from_millis(ms),
        count: ms as usize + 1,
        raw: Some([0; 6]),
        ..Frame::default()
    }
}

#[test]
fn calibration_handles_wrap_and_restarts_after_a_gap() {
    let aim = (0..=25).fold(Aim::Waiting, |aim, i| {
        let yaw = if i % 2 == 0 { 179.9 } else { -179.9 };
        aim.step(
            Duration::from_millis(20 * i),
            Duration::from_millis(20),
            [yaw, 0.],
            RANGE,
        )
    });
    let Aim::Tracking { center, filter } = aim else {
        panic!("expected calibrated aim")
    };
    assert_eq!(filter, Filter::default());
    assert_eq!(target(center, [179.9, 0.2], RANGE), [0.; 2]);
    let state = State {
        aim,
        last: Some(Duration::from_millis(500)),
        ..State::default()
    };
    let (next, action) = state.step(sample(851), bounds(), RANGE);
    assert_eq!(action, Action::Recenter);
    assert_eq!(next.aim, Aim::Waiting);
}

#[test]
fn compensation_stays_within_both_targets_and_stops_on_reversal() {
    for sign in [-1., 1.] {
        let lead = |previous, goal| compensate(0., -sign, sign * previous, sign * goal);
        assert_eq!(lead(0.9, 0.8), sign * 0.04);
        assert_eq!(lead(0.01, 0.8), sign * 0.01);
        assert_eq!(lead(0.8, 0.02), sign * 0.02);
        assert_eq!(lead(-0.2, 0.3), 0.);
        assert_eq!(lead(0.2, -0.3), 0.);
        assert_eq!(lead(-0.2, -0.3), 0.);
    }
}

#[test]
fn lead_requires_a_second_sample_and_never_feeds_back_into_smoothing() {
    let goal = target([0.; 2], [6., 0.], RANGE);
    let dt = Duration::from_millis(20);
    let first = Filter::default().step(goal, dt);
    let second = first.step(goal, dt);
    assert_eq!(first.held[0], stabilize(0., first.filtered[0], goal[0]));
    assert_eq!(screen_point(bounds(), first.held).x, 912.);
    assert_eq!(screen_point(bounds(), second.held).x, 997.);
    assert_eq!(second.filtered, smooth(first.filtered, goal, 0.020));
    assert_eq!(second.held[1], 0.);
    assert_eq!(
        first.step(goal, Duration::from_millis(30)),
        first.step(goal, Duration::from_millis(200))
    );
}

#[test]
fn tremor_is_held_off_center_but_deliberate_motion_reaches_the_edge() {
    let mut aim = Aim::Tracking {
        center: [0.; 2],
        filter: Filter::default(),
    };
    let mut reference = 0.;
    let dt = Duration::from_millis(20);
    for i in 0..220 {
        let yaw = match i {
            0..100 => 6.,
            100..120 => {
                if i % 2 == 0 {
                    5.94
                } else {
                    6.06
                }
            }
            _ => 22.,
        };
        aim = aim.step(dt * i, dt, [yaw, 0.], RANGE);
        let Aim::Tracking { filter, .. } = aim else {
            panic!()
        };
        let held = filter.held;
        if i == 99 {
            reference = held[0];
            assert!(reference > 0.3);
        }
        if (100..120).contains(&i) {
            assert!((held[0] - reference).abs() < 0.001);
        }
        if i == 219 {
            assert!(held[0] > 0.9999);
        }
    }
}

#[test]
fn brief_deflection_is_rejected_but_a_sustained_fine_adjustment_lands() {
    let dt = Duration::from_millis(17);
    let start = target([0.; 2], [6., 4.], RANGE);
    let mut aim = Aim::Tracking {
        center: [0.; 2],
        filter: Filter {
            filtered: start,
            slow: start,
            previous_goal: start,
            held: start,
        },
    };
    for i in 1..=90 {
        let angles = match i {
            1 => [6.8, 4.5], // One noisy frame.
            2..=30 => [6., 4.],
            _ => [6.2, 4.15], // A smaller but persistent correction.
        };
        aim = aim.step(dt * i, dt, angles, RANGE);
        let Aim::Tracking { filter, .. } = aim else {
            panic!("lost tracking");
        };
        let held = filter.held;
        if i <= 30 {
            assert_eq!(held, start);
        }
        if i == 90 {
            let goal = target([0.; 2], angles, RANGE);
            for axis in 0..2 {
                assert!((held[axis] - goal[axis]).abs() < 0.005);
            }
        }
    }
}

#[test]
fn stale_filter_direction_cannot_push_the_cursor_away_from_the_new_target() {
    assert_eq!(stabilize(0.30, 0.34, 0.28), 0.30);
    assert!((0.30..=0.32).contains(&stabilize(0.30, 0.36, 0.32)));
    assert_eq!(stabilize(0.002, 0., 0.), 0.);
    assert_eq!(stabilize(-0.997, -1., -1.), -1.);
}

#[test]
fn clicks_require_steady_aim_fresh_data_and_no_modifiers() {
    let point = CGPoint::new(50., 70.);
    let state = State {
        anchor: Some((point, Duration::ZERO)),
        last_point: Some(point),
        last: Some(Duration::from_millis(200)),
        ..State::default()
    };
    let tap = Frame {
        tap: Some(point),
        ..sample(220)
    };
    assert_eq!(state.click_target(tap), Some(point));
    for ms in [219, 300] {
        assert_eq!(
            state.click_target(Frame {
                now: Duration::from_millis(ms),
                ..tap
            }),
            None
        );
    }
    for flags in [SHIFT, CONTROL, OPTION, COMMAND] {
        assert_eq!(state.click_target(Frame { flags, ..tap }), None);
    }
    assert_eq!(
        state.click_target(Frame {
            buttons: true,
            ..tap
        }),
        None
    );
    assert_eq!(
        state.click_target(Frame {
            tap: Some(CGPoint::new(53., 70.)),
            ..tap
        }),
        None
    );
    assert_eq!(
        State {
            anchor: None,
            ..state
        }
        .click_target(tap),
        None
    );
}

#[test]
fn tap_before_the_last_report_is_ignored() {
    let point = CGPoint::new(50., 70.);
    let state = State {
        anchor: Some((point, Duration::ZERO)),
        last_point: Some(point),
        last: Some(Duration::from_millis(250)),
        ..State::default()
    };
    let tap = Frame {
        tap: Some(point),
        ..sample(240)
    };
    assert_eq!(state.step(tap, bounds(), RANGE).1, Action::Hold);
}

#[test]
fn replay_calibration_tap_freeze_and_stop_without_macos() {
    let state = (0..=110).fold(State::initial(), |s, i| {
        s.step(sample(i * 20), bounds(), RANGE).0
    });
    let point = state.last_point.unwrap();
    assert_eq!(state.moves, 11);
    let tap = Frame {
        tap: Some(point),
        ..sample(2220)
    };
    let run = |input| state.step(input, bounds(), RANGE);
    let (next, action) = run(tap);
    assert_eq!(action, Action::Click(point));
    assert_eq!(next.step(sample(2469), bounds(), RANGE).1, Action::Hold);
    assert_eq!(
        next.step(sample(2470), bounds(), RANGE).1,
        Action::Move(point)
    );
    assert_eq!(
        run(Frame {
            flags: CONTROL | OPTION,
            ..tap
        })
        .1,
        Action::Stop
    );
    for reset in [
        Frame {
            flags: SHIFT | OPTION,
            ..tap
        },
        Frame { resets: 1, ..tap },
    ] {
        let (cleared, action) = run(reset);
        assert_eq!(action, Action::Recenter);
        assert!(cleared.anchor.is_none() && cleared.last_point.is_none());
    }
    assert_eq!(
        run(Frame {
            buttons: true,
            ..tap
        })
        .1,
        Action::Hold
    );
    assert_eq!(run(Frame { tap: None, ..tap }).1, Action::Move(point));
    assert_eq!(run(tap), (next, action));
}

#[path = "experiments.rs"]
mod experiments;
