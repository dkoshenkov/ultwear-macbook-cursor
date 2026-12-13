//! Pure cursor transitions. Only the macOS adapter reads input or sends events.
#![forbid(unsafe_code)]

mod macos;
pub use macos::Pointer;
use objc2_core_foundation::{CGPoint, CGRect};
use objc2_core_graphics::CGEventFlags;
use std::time::Duration;

const SHIFT: u64 = CGEventFlags::MaskShift.bits();
const CONTROL: u64 = CGEventFlags::MaskControl.bits();
const OPTION: u64 = CGEventFlags::MaskAlternate.bits();
const COMMAND: u64 = CGEventFlags::MaskCommand.bits();
const DEAD_ZONE: f64 = 0.35;
const GAP: Duration = Duration::from_millis(350);

fn stopping(flags: u64) -> bool {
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
    let s = angle.sin() / angle;
    let c = (1.0 - angle.cos()) / angle.powi(2);
    let fx = x * y * c - z * s;
    let fy = 1.0 - (x * x + z * z) * c;
    let fz = z * y * c + x * s;
    [
        fx.atan2(fy).to_degrees(),
        fz.atan2(fx.hypot(fy)).to_degrees(),
    ]
}

fn axis(offset: f64, limit: f64) -> f64 {
    offset.signum() * ((offset.abs() - DEAD_ZONE) / (limit - DEAD_ZONE)).clamp(0.0, 1.0)
}

fn target(center: [f64; 2], current: [f64; 2], range: [f64; 2]) -> [f64; 2] {
    [
        axis(wrap(current[0] - center[0]), range[0]),
        axis(center[1] - current[1], range[1]),
    ]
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
        n: usize,
    },
    Tracking {
        center: [f64; 2],
        filtered: [f64; 2],
        held: [f64; 2],
    },
}

impl Aim {
    fn step(self, now: Duration, dt: Duration, angles: [f64; 2], range: [f64; 2]) -> Self {
        match self {
            Self::Waiting => Self::Calibrating {
                mean: angles,
                since: now,
                n: 1,
            },
            Self::Calibrating { mean, since, n } => {
                // Average across the -180°/180° boundary without jumping to zero.
                let delta = [wrap(angles[0] - mean[0]), angles[1] - mean[1]];
                if delta[0].hypot(delta[1]) > 1.3 {
                    return Self::Calibrating {
                        mean: angles,
                        since: now,
                        n: 1,
                    };
                }
                let n = n + 1;
                let mean = std::array::from_fn(|i| mean[i] + delta[i] / n as f64);
                if n >= 12 && now - since >= Duration::from_millis(500) {
                    Self::Tracking {
                        center: mean,
                        filtered: [0.; 2],
                        held: [0.; 2],
                    }
                } else {
                    Self::Calibrating { mean, since, n }
                }
            }
            Self::Tracking {
                center,
                filtered,
                held,
            } => {
                let goal = target(center, angles, range);
                // Both axes share one time constant to preserve diagonals.
                let distance = (goal[0] - filtered[0]).hypot(goal[1] - filtered[1]);
                let tau = 0.055 + 0.125 / (1.0 + (distance / 0.11).powi(2));
                let alpha = 1. - (-dt.as_secs_f64().min(0.05) / tau).exp();
                let filtered =
                    std::array::from_fn(|i| filtered[i] + (goal[i] - filtered[i]) * alpha);
                let held = std::array::from_fn(|i| {
                    let p = filtered[i];
                    let band = 0.009_f64.min(0.5 * p.abs().min(1.0 - p.abs()));
                    held[i].clamp(p - band, p + band)
                });
                Self::Tracking {
                    center,
                    filtered,
                    held,
                }
            }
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
            && frame.now - since >= Duration::from_millis(220)
            && frame.now - self.last? < Duration::from_millis(100)
            && (actual.x - point.x).hypot(actual.y - point.y) <= 2.0)
            .then_some(point)
    }

    fn step(self, frame: Frame, bounds: CGRect, range: [f64; 2]) -> (Self, Action) {
        let Frame {
            now,
            count,
            resets,
            raw,
            flags,
            buttons,
            ..
        } = frame;
        if stopping(flags) {
            return (self, Action::Stop);
        }
        let recenter = flags & (SHIFT | OPTION) == (SHIFT | OPTION);
        let dt = now - self.last.unwrap_or(now);
        if recenter || resets != self.resets || dt > GAP {
            return (
                Self {
                    centering: recenter,
                    resets,
                    ready_after: now + Duration::from_millis(500),
                    moves: self.moves,
                    last_count: self.last_count,
                    freeze_until: self.freeze_until,
                    ..Self::default()
                },
                Action::Recenter,
            );
        }

        // A tap targets the last displayed position, before this frame's motion.
        let click = self.click_target(frame);
        let action = click.map_or(Action::Hold, Action::Click);
        let state = Self {
            centering: false,
            anchor: self.anchor.filter(|_| !buttons),
            last_point: self.last_point.filter(|_| !buttons),
            freeze_until: click.map_or(self.freeze_until, |_| now + Duration::from_millis(250)),
            ..self
        };
        if now < state.ready_after || count == state.last_count {
            return (state, action);
        }
        let state = Self {
            last_count: count,
            ..state
        };
        let Some(raw) = raw else {
            return (state, action);
        };
        let aim = state.aim.step(now, dt, direction(raw), range);
        let state = Self {
            aim,
            last: Some(now),
            ..state
        };
        let Aim::Tracking { held, .. } = aim else {
            return (state, action);
        };
        if buttons || now < state.freeze_until {
            return (state, action);
        }

        let point = screen_point(bounds, held);
        let anchor = state
            .anchor
            .filter(|(a, _)| (a.x - point.x).hypot(a.y - point.y) <= 16.0)
            .unwrap_or((point, now));
        (
            Self {
                anchor: Some(anchor),
                last_point: Some(point),
                moves: state.moves + 1,
                ..state
            },
            Action::Move(point),
        )
    }
}

#[cfg(test)]
#[path = "tests/pointer.rs"]
mod tests;
