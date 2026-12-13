//! Pure cursor transitions. Only the macOS adapter reads input or sends events.
#![forbid(unsafe_code)]

mod live;
mod macos;
mod report;
pub use macos::Pointer;
use objc2_core_foundation::{CGPoint, CGRect};
use objc2_core_graphics::CGEventFlags;
pub use report::Report;
use std::time::Duration;

const SHIFT: u64 = CGEventFlags::MaskShift.bits();
const CONTROL: u64 = CGEventFlags::MaskControl.bits();
const OPTION: u64 = CGEventFlags::MaskAlternate.bits();
const COMMAND: u64 = CGEventFlags::MaskCommand.bits();
const DEAD_ZONE: f64 = 0.35;
const GAP: Duration = Duration::from_millis(350);

const fn stopping(flags: u64) -> bool {
    flags & (CONTROL | OPTION) == (CONTROL | OPTION)
}

fn wrap(angle: f64) -> f64 {
    (angle + 180.0).rem_euclid(360.0) - 180.0
}

// Apply the axis-angle rotation to the forward vector (0,1,0) using
// Rodrigues' formula. Azimuth grows rightward, elevation grows upward.
fn direction(raw: [i16; 6]) -> [f64; 2] {
    let [x, y, z, ..] = raw.map(|v| f64::from(v) * std::f64::consts::PI / 32767.0);
    let angle = x.hypot(y).hypot(z);
    if angle == 0.0 {
        return [0.0; 2];
    }
    let sin_scale = angle.sin() / angle;
    let cos_scale = (1.0 - angle.cos()) / angle.powi(2);
    let fx = x * y * cos_scale - z * sin_scale;
    let fy = 1.0 - (x * x + z * z) * cos_scale;
    let fz = z * y * cos_scale + x * sin_scale;
    [
        fx.atan2(fy).to_degrees(),
        fz.atan2(fx.hypot(fy)).to_degrees(),
    ]
}

fn axis(offset: f64, limit: f64) -> f64 {
    offset.signum() * ((offset.abs() - DEAD_ZONE) / (limit - DEAD_ZONE)).clamp(0.0, 1.0)
}

fn offset(center: [f64; 2], current: [f64; 2]) -> [f64; 2] {
    [wrap(current[0] - center[0]), center[1] - current[1]]
}

fn target(center: [f64; 2], current: [f64; 2], range: [f64; 2]) -> [f64; 2] {
    let [x, y] = offset(center, current);
    [axis(x, range[0]), axis(y, range[1])]
}

// Share the time constant between the axes to preserve diagonals.
fn smooth(previous: [f64; 2], goal: [f64; 2], seconds: f64) -> [f64; 2] {
    let distance = (goal[0] - previous[0]).hypot(goal[1] - previous[1]);
    // Reserve the strongest smoothing for the last few points around a target.
    let tau = 0.070 + 0.170 / (1.0 + (distance / 0.008).powi(2));
    let alpha = 1.0 - (-seconds / tau).exp();
    std::array::from_fn(|i| previous[i] + (goal[i] - previous[i]) * alpha)
}

fn between(value: f64, a: f64, b: f64) -> f64 {
    value.clamp(a.min(b), a.max(b))
}

fn compensate(filtered: f64, slow: f64, previous_goal: f64, goal: f64) -> f64 {
    // Both targets must support the correction, even on the first frame of a turn.
    let lead = (0.8 * (filtered - slow)).clamp(-0.04, 0.04);
    let confirmed = between(filtered + lead, filtered, previous_goal);
    between(confirmed, filtered, goal)
}

fn stabilize(previous: f64, filtered: f64, goal: f64) -> f64 {
    // Taper both thresholds so the center and screen edges stay reachable.
    let offset = filtered.abs();
    let taper = 0.5 * offset.min(1.0 - offset);
    let hold = 0.0045_f64.min(taper);
    // Both signals must agree on direction. Don't overshoot a reversing target.
    let confirmed = between(filtered, previous, goal);
    if (confirmed - previous).abs() <= hold {
        return previous;
    }
    // Let the moving band shrink as the filter catches up to a steady target.
    let band = 0.012_f64.min(taper).min(0.5 * (goal - filtered).abs());
    previous.clamp(confirmed - band, confirmed + band)
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Filter {
    filtered: [f64; 2],
    slow: [f64; 2],
    previous_goal: [f64; 2],
    held: [f64; 2],
}

impl Filter {
    fn step(self, goal: [f64; 2], dt: Duration) -> Self {
        // Use the same bounded time step for both paths after a delayed HID report.
        let seconds = dt.as_secs_f64().min(0.030);
        let filtered = smooth(self.filtered, goal, seconds);
        let decay = (-seconds / 0.080).exp();
        let slow = std::array::from_fn(|i| decay * self.slow[i] + (1.0 - decay) * filtered[i]);
        let held = std::array::from_fn(|i| {
            let corrected = compensate(filtered[i], slow[i], self.previous_goal[i], goal[i]);
            stabilize(self.held[i], corrected, goal[i])
        });
        // Keep the correction out of the smoothing feedback loop.
        Self {
            filtered,
            slow,
            previous_goal: goal,
            held,
        }
    }
}

fn screen_point(bounds: CGRect, pos: [f64; 2]) -> CGPoint {
    let coord = |start: f64, size: f64, p: f64| start + ((size - 1.0) * (p + 1.0) * 0.5).round();
    CGPoint::new(
        coord(bounds.origin.x, bounds.size.width, pos[0]),
        coord(bounds.origin.y, bounds.size.height, pos[1]),
    )
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
enum Aim {
    #[default]
    Waiting,
    Calibrating {
        mean: [f64; 2],
        since: Duration,
        n: u32,
    },
    Tracking {
        center: [f64; 2],
        filter: Filter,
    },
}

impl Aim {
    const fn start_calibration(mean: [f64; 2], since: Duration) -> Self {
        Self::Calibrating { mean, since, n: 1 }
    }

    fn step(self, now: Duration, dt: Duration, angles: [f64; 2], range: [f64; 2]) -> Self {
        match self {
            Self::Waiting => Self::start_calibration(angles, now),
            Self::Calibrating { mean, since, n } => {
                // Average across the -180°/180° boundary without jumping to zero.
                let delta = [wrap(angles[0] - mean[0]), angles[1] - mean[1]];
                if delta[0].hypot(delta[1]) > 1.3 {
                    return Self::start_calibration(angles, now);
                }
                let n = n + 1;
                let mean = std::array::from_fn(|i| mean[i] + delta[i] / f64::from(n));
                if n >= 12 && now.saturating_sub(since) >= Duration::from_millis(500) {
                    Self::Tracking {
                        center: mean,
                        filter: Filter::default(),
                    }
                } else {
                    Self::Calibrating { mean, since, n }
                }
            }
            Self::Tracking { center, filter } => Self::Tracking {
                center,
                filter: filter.step(target(center, angles, range), dt),
            },
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct State {
    aim: Aim,
    last: Option<Duration>,
    ready_after: Duration,
    last_count: usize,
    resets: usize,
    centering: bool,
    moves: usize,
    last_point: Option<CGPoint>,
    anchor: Option<(CGPoint, Duration)>,
    freeze_until: Duration,
}

#[derive(Clone, Copy, Default)]
struct Frame {
    now: Duration,
    count: usize,
    resets: usize,
    raw: Option<[i16; 6]>,
    flags: u64,
    buttons: bool,
    // Snapshot of the system cursor only when a media command arrived.
    tap: Option<CGPoint>,
}

#[derive(Debug, PartialEq)]
enum Action {
    Stop,
    Recenter,
    Hold,
    Move(CGPoint),
    Click(CGPoint),
}

impl State {
    fn initial() -> Self {
        Self {
            ready_after: Duration::from_millis(1500),
            ..Self::default()
        }
    }

    fn click_target(&self, frame: Frame) -> Option<CGPoint> {
        const MODIFIERS: u64 = CONTROL | OPTION | SHIFT | COMMAND;
        let actual = frame.tap?;
        let point = self.last_point?;
        let (_, since) = self.anchor?;
        (frame.flags & MODIFIERS == 0
            && !frame.buttons
            && frame.now.checked_sub(since)? >= Duration::from_millis(220)
            && frame.now.checked_sub(self.last?)? < Duration::from_millis(100)
            && (actual.x - point.x).hypot(actual.y - point.y) <= 2.0)
            .then_some(point)
    }

    fn step(self, frame: Frame, bounds: CGRect, range: [f64; 2]) -> (Self, Action) {
        if stopping(frame.flags) {
            return (self, Action::Stop);
        }
        let recenter = frame.flags & (SHIFT | OPTION) == (SHIFT | OPTION);
        let dt = frame.now.saturating_sub(self.last.unwrap_or(frame.now));
        if recenter || frame.resets != self.resets || dt > GAP {
            let reset = Self {
                centering: recenter,
                resets: frame.resets,
                ready_after: frame.now + Duration::from_millis(500),
                moves: self.moves,
                last_count: self.last_count,
                freeze_until: self.freeze_until,
                ..Self::default()
            };
            return (reset, Action::Recenter);
        }

        // Click the last displayed point, but keep filtering even during the freeze.
        let click = self.click_target(frame);
        let state = Self {
            centering: false,
            anchor: self.anchor.filter(|_| !frame.buttons),
            last_point: self.last_point.filter(|_| !frame.buttons),
            freeze_until: click.map_or(self.freeze_until, |_| {
                frame.now + Duration::from_millis(250)
            }),
            ..self
        };
        let (next, position) = state.follow(frame, dt, range);
        match (click, position) {
            (Some(point), _) => (next, Action::Click(point)),
            (None, Some(pos)) if !frame.buttons && frame.now >= next.freeze_until => {
                next.move_to(screen_point(bounds, pos), frame.now)
            }
            _ => (next, Action::Hold),
        }
    }

    fn follow(self, frame: Frame, dt: Duration, range: [f64; 2]) -> (Self, Option<[f64; 2]>) {
        if frame.now < self.ready_after || frame.count == self.last_count {
            return (self, None);
        }
        let next = Self {
            last_count: frame.count,
            ..self
        };
        let Some(raw) = frame.raw else {
            return (next, None);
        };
        let aim = self.aim.step(frame.now, dt, direction(raw), range);
        let next = Self {
            aim,
            last: Some(frame.now),
            ..next
        };
        let position = match aim {
            Aim::Tracking { filter, .. } => Some(filter.held),
            _ => None,
        };
        (next, position)
    }

    fn move_to(self, point: CGPoint, now: Duration) -> (Self, Action) {
        let anchor = self
            .anchor
            .filter(|(a, _)| (a.x - point.x).hypot(a.y - point.y) <= 16.0)
            .unwrap_or((point, now));
        let next = Self {
            anchor: Some(anchor),
            last_point: Some(point),
            moves: self.moves + 1,
            ..self
        };
        (next, Action::Move(point))
    }
}

#[cfg(test)]
#[path = "tests/pointer.rs"]
mod tests;
