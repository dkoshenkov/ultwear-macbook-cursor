use super::*;

// Screen covariance in points². A uniform rounding error has variance
// 1/12 in code units. Use the complete rows of the local projection.
#[derive(Clone, Copy, Debug)]
struct Cov {
    xx: f64,
    xy: f64,
    yy: f64,
}
impl Cov {
    fn from_jacobian([x, y]: [[f64; 3]; 2]) -> Self {
        let product =
            |a: [f64; 3], b: [f64; 3]| a.into_iter().zip(b).map(|(i, j)| i * j).sum::<f64>() / 12.;
        Self {
            xx: product(x, x),
            xy: product(x, y),
            yy: product(y, y),
        }
    }
    fn distance_sq(self, other: Self, [x, y]: [f64; 2], sigma: f64) -> Option<f64> {
        let a = self.xx + other.xx + 2. * sigma * sigma;
        let b = self.xy + other.xy;
        let c = self.yy + other.yy + 2. * sigma * sigma;
        let det = a * c - b * b;
        if !(det.is_finite() && det > 1e-14 && a > 0. && c > 0.) {
            return None;
        }
        let d = (c * x * x - 2. * b * x * y + a * y * y) / det;
        d.is_finite().then_some(d.max(0.))
    }
}
#[derive(Clone, Copy)]
struct Anchor {
    point: [f64; 2],
    cov: Cov,
    credit: f64,
}
impl Anchor {
    fn observe(self, point: [f64; 2], cov: Cov, dt: Duration, sigma: f64) -> Self {
        let next = Self {
            point,
            cov,
            credit: 0.,
        };
        let Some(d2) = self.cov.distance_sq(cov, points(point, self.point), sigma) else {
            return next;
        };
        // Keep the anchor fixed so a string of small changes cannot hide drift.
        // One outlier costs at most two sampling intervals.
        let rate = (2. - d2 / 6.).clamp(-2., 1.);
        let credit = self.credit + dt.as_secs_f64() * rate;
        if credit <= 0. {
            next
        } else {
            Self { credit, ..self }
        }
    }
}
#[derive(Default)]
struct Soft {
    pending: Residual,
    approach: Approach,
    anchor: Option<Anchor>,
    pause: Duration,
}
impl Soft {
    fn reset(filter: Filter) -> Self {
        Self {
            pending: Residual::reset(filter),
            ..Self::default()
        }
    }
    fn step(
        self,
        goal: [f64; 2],
        dt: Duration,
        width: Option<[f64; 2]>,
        cov: Cov,
        sigma: f64,
    ) -> Self {
        self.checked(goal, dt, width, cov, sigma, || true)
    }

    fn checked(
        self,
        goal: [f64; 2],
        dt: Duration,
        width: Option<[f64; 2]>,
        cov: Cov,
        sigma: f64,
        allow: impl FnOnce() -> bool,
    ) -> Self {
        let filter = self.pending.filter;
        let Some(width) = width.filter(|_| dt <= Duration::from_millis(60)) else {
            return Self::reset(filter.step(goal, dt));
        };
        let pause = self.pause.saturating_sub(dt);
        let (approach, anchor) = if !self.pause.is_zero() {
            (Approach::default(), None)
        } else if dt.is_zero() {
            (self.approach, self.anchor)
        } else {
            let delta = points(goal, filter.previous_goal);
            let approach = self.approach.advance(delta, dt, width, 7.);
            let anchor = approach.supports(points(goal, filter.held)).then(|| {
                self.anchor.map_or(
                    Anchor {
                        point: goal,
                        cov,
                        credit: 0.,
                    },
                    |a| a.observe(goal, cov, dt, sigma),
                )
            });
            (approach, anchor)
        };
        let pending = if dt.is_zero()
            || (anchor.is_some_and(|a| a.credit >= DWELL.as_secs_f64()) && allow())
        {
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
            anchor,
            pause,
        }
    }
}

fn reference() -> Anchor {
    Anchor {
        point: [0.; 2],
        cov: Cov::from_jacobian([[1., 0., 0.], [0., 1., 0.]]),
        credit: 0.2,
    }
}

#[test]
fn one_code_step_is_six_squared_units_between_two_samples() {
    let a = reference().cov;
    assert_eq!(a.xx, 1. / 12.);
    assert_eq!(a.xy, 0.);
    assert_eq!(a.distance_sq(a, [1., 0.], 0.), Some(6.));
}

#[test]
fn correlation_changes_the_cost_of_a_diagonal() {
    let a = Cov::from_jacobian([[1., 1., 0.], [0., 1., 1.]]);
    assert!((a.distance_sq(a, [1., 1.], 0.).unwrap() - 4.).abs() < 1e-10);
    assert!((a.distance_sq(a, [1., -1.], 0.).unwrap() - 12.).abs() < 1e-10);
}

#[test]
fn singular_covariance_restarts_the_window() {
    let a = Cov::from_jacobian([[1., 0., 0.]; 2]);
    let old = Anchor {
        cov: a,
        ..reference()
    };
    assert_eq!(
        old.observe([0.; 2], a, Duration::from_millis(17), 0.)
            .credit,
        0.
    );
}

#[test]
fn an_outlier_costs_two_intervals_and_keeps_the_anchor() {
    let a = reference();
    let b = a.observe([0.1, 0.1], a.cov, Duration::from_millis(20), 0.);
    assert_eq!(b.point, a.point);
    assert!((b.credit - 0.16).abs() < 1e-10);
}

#[test]
fn duplicate_time_cannot_add_credit_and_gap_resets_it() {
    let a = reference();
    let s = Soft {
        anchor: Some(a),
        ..Soft::default()
    };
    let step = |s: Soft, dt| s.step(a.point, dt, Some([1.; 2]), a.cov, 0.);
    let s = step(s, Duration::ZERO);
    assert_eq!(s.anchor.unwrap().credit, a.credit);
    assert!(step(s, Duration::from_millis(61)).anchor.is_none());
}

fn replay(
    input: &str,
    center: CGPoint,
    mut allow: impl FnMut([f64; 2], Duration) -> bool,
) -> (Option<u64>, Option<u64>) {
    let mut base = Filter::default();
    let mut fine = Jacobian::default();
    let mut soft = Soft::default();
    let mut previous = 0;
    let mut entered = None;
    let mut exited = None;
    for line in input.lines().skip(1) {
        let mut values = line.split_whitespace().map(|n| n.parse::<i32>().unwrap());
        let time = values.next().unwrap() as u64;
        let mut raw = [0; 6];
        for v in &mut raw[..3] {
            *v = i16::try_from(values.next().unwrap()).unwrap();
        }
        let dt = Duration::from_millis(time - previous);
        previous = time;
        let goal = target([0.; 2], direction(raw), RANGE);
        let j = jacobian(raw).unwrap();
        let width = width_from(j);
        base = base.step(goal, dt);
        fine = fine.step(goal, dt, width);
        let ok = allow(direction(raw), dt);
        soft = soft.checked(goal, dt, width, Cov::from_jacobian(j), 0., || ok);
        if time >= 2600 {
            let position = |f: Filter| screen_point(bounds(), f.held);
            assert_eq!(position(base), position(fine.pending.filter));
            let inside = |p: CGPoint| (p.x - center.x).hypot(p.y - center.y) <= 2.;
            let after = inside(position(soft.pending.filter));
            if inside(position(base)) != after {
                if after {
                    entered.get_or_insert(time - 2600);
                } else {
                    exited.get_or_insert(time - 2600);
                }
            }
        }
    }
    (entered, exited)
}

#[test]
fn the_same_rule_can_recover_a_small_move_and_lose_a_hold() {
    assert_eq!(
        replay(
            include_str!("correction.txt"),
            CGPoint::new(454., 862.),
            |_, _| true
        ),
        (Some(809), None)
    );
    assert_eq!(
        replay(
            include_str!("crest.txt"),
            CGPoint::new(452., 861.),
            |_, _| true
        ),
        (None, Some(762))
    );
}
#[test]
fn ninety_tones_with_angular_inputs_retain_the_baseline_scores() {
    let width = Some([quantum(0), quantum(1)]);
    let reference_cov = Cov::from_jacobian(jacobian([0; 6]).unwrap());
    for same_start in [false, true] {
        let scores = sine_sweep(|(i, trial): (usize, Soft), goal, dt| {
            let next = if same_start && i < 113 {
                Soft::reset(trial.pending.filter.step(goal, dt))
            } else {
                trial.step(goal, dt, width, reference_cov, 0.)
            };
            let held = next.pending.filter.held;
            ((i + 1, next), held)
        });
        println!("experiment/11, common start {same_start}: {scores:?}");
        assert_eq!(scores, (42, 2345, 90, 69.));
    }
}

#[path = "acceleration.rs"]
mod acceleration;
